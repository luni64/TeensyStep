// Backend for STM32F4 boards with the Arduino core of ST ("STM32duino"): one compare channel of a timer per
// channel of the library, one event per interrupt.
//
// The timers. The library uses the timers that have four compare channels and a compare interrupt of their
// own: TIM5, TIM4, TIM3, TIM2, TIM1 and TIM8, as far as the processor has them, taken in this order. A timer
// is taken whole when a move needs it and given back when its last move has ended: its clock is switched on,
// its counter runs free, and each of its four compare channels times one channel of the library, without a
// pin. A timer whose clock is switched on already belongs to something else (PWM, tone(), Servo, a
// HardwareTimer of the sketch) and is left alone, and so are the timers the sketch has excluded
// (advanced::excludeTimers()).
//
// The interrupts. The core defines the interrupt handlers of all timers itself, and its handlers cost about
// 2 us per call. The backend therefore copies the vector table of the processor to RAM once (512 bytes) and
// puts its own handler into the entry of a timer while it holds the timer; the entry of the core comes back
// when the timer is given back. Everything else goes through the copy to the handlers of the core as before.
//
// How the events are timed. All counters are run with 16 bits, at the highest rate at which one round still
// takes longer than the longest delay of an event (42 MHz for a timer clock of 84 MHz). Every step has a due
// time, a value of the counter, and the due time of the next step is the due time of this one plus the delay
// of the next event. The compare register of the channel is set to the due time, and the compare interrupt
// makes the step:
//
//     due time of a step:            set the step pins, tell the library if a target was reached, fetch the
//                                    next event, set the compare register to the end of the pulse
//     due time + pulse width:        step pins back to idle, DIR pins for the next event, compare register
//                                    to the due time of the next step
//
// Because every due time is counted from the previous due time and not from the moment the interrupt was
// served, a late interrupt delays one edge but nothing after it: the steps do not drift. If an interrupt comes
// so late that the next due time has passed already (or is only a few counts away), the next action is made
// in the same call.
//
// The width of the pulse. An interrupt that is served late makes its step late. The end of the pulse is
// counted from the moment the step pins were really set, so that the pulse keeps its width; the due time of
// the next step stays where it was. The interrupt for the end of the pulse is asked for a little early (by
// about the time the processor needs to get there) and waits for the exact moment. A pulse is never shorter
// than set. It is longer where the calculation of the next event takes longer than the pulse (in ramps and
// at very low speeds on the slower processors): the pulse then ends when the calculation is done.
//
// The setup time of DIR. Where the DIR pin of a motor changes, its step is made no earlier than the setup
// time after the pin was written: the due time of the step is moved back if it is closer, and with it all
// steps that follow.

#if defined(ARDUINO_ARCH_STM32) && defined(STM32F4xx)

#include "Stm32Backend.h"
#include "../Backend.h"
#include "../../core/Hot.h"
#include "Arduino.h"
#include <cstring>

namespace TeensyStep
{
    namespace backend
    {
        namespace
        {
            constexpr float longestDelay  = 0.001f;   // seconds; longest delay of one event
            constexpr float highestRate   = 54.0e6f;  // counts per second; one round of 65536 counts then takes 1.2 ms
            constexpr float pauseTime     = 0.8e-6f;  // seconds; shortest time between the end of a pulse and the next step
            constexpr int32_t guard       = 8;        // counts; a compare value this close ahead of the counter may be missed
            constexpr float shortPulse    = 2.0e-6f;  // seconds; a pulse up to this width is ended in the interrupt that started it
            constexpr float leadTime      = 1.2e-6f;  // seconds; the interrupt for the end of a pulse is asked for this much early
            constexpr float edgeTime      = 0.3e-6f;  // seconds; from reading the counter to the edge on the pin, for both edges of a pulse (measured: 0.43 us at 84 MHz)
            constexpr int32_t maxCounts   = 57344;    // longest delay of one event, in counts (7/8 of a round)
            constexpr unsigned vectorCount = 128;     // entries of the vector table (16 of the processor and up to 112 interrupts)

            // Priority of the timer interrupts, see defaultInterruptPriority and setInterruptPriority().
            uint8_t interruptPriority = defaultInterruptPriority;

            // Timers the sketch has excluded, see excludeTimers(): bit n is TIMn.
            uint32_t excludedTimers = 0;

            // The timers, in the order in which they are taken.
            struct Timer
            {
                TIM_TypeDef* tim;
                IRQn_Type irq;                 // its compare interrupt
                volatile uint32_t* clockEnable; // the register with its clock switch
                uint32_t clockBit;
                bool apb2;                     // it is clocked from the second peripheral bus
                uint8_t number;                // the n of TIMn
            };
            const Timer timers[] = {
#if defined(TIM5)
                {TIM5, TIM5_IRQn, &RCC->APB1ENR, RCC_APB1ENR_TIM5EN, false, 5},
#endif
#if defined(TIM4)
                {TIM4, TIM4_IRQn, &RCC->APB1ENR, RCC_APB1ENR_TIM4EN, false, 4},
#endif
#if defined(TIM3)
                {TIM3, TIM3_IRQn, &RCC->APB1ENR, RCC_APB1ENR_TIM3EN, false, 3},
#endif
#if defined(TIM2)
                {TIM2, TIM2_IRQn, &RCC->APB1ENR, RCC_APB1ENR_TIM2EN, false, 2},
#endif
#if defined(TIM1)
                {TIM1, TIM1_CC_IRQn, &RCC->APB2ENR, RCC_APB2ENR_TIM1EN, true, 1},
#endif
#if defined(TIM8)
                {TIM8, TIM8_CC_IRQn, &RCC->APB2ENR, RCC_APB2ENR_TIM8EN, true, 8},
#endif
            };
            constexpr unsigned timerCount = sizeof(timers) / sizeof(timers[0]);
            constexpr unsigned perTimer   = 4; // compare channels of a timer

            struct Motor // the pins of a motor as registers and values, for the interrupt
            {
                volatile uint32_t* stepPort; // the register that sets and resets pins of the port (BSRR)
                uint32_t stepActive;         // written to it: the step pin goes to its active level
                uint32_t stepIdle;
                volatile uint32_t* dirPort; // nullptr: no DIR pin
                uint32_t dirUp;             // written to it: DIR goes to "count up"
                uint32_t dirDown;
            };

            enum class Phase : uint8_t {
                closed,
                beforeStep, // waiting for the due time of the current event
                inPulse,    // the steps of the current event are made, their pulse is running
            };

            struct Chan
            {
                Phase phase            = Phase::closed;
                TIM_TypeDef* tim       = nullptr;
                volatile uint32_t* ccr = nullptr; // compare register of the timer channel
                uint32_t bit           = 0;       // its bit in the status and interrupt enable registers
                int8_t timer           = -1;      // index into timers[]
                int8_t compare         = -1;      // compare channel of the timer, 0..3
                uint8_t count          = 0;
                int32_t minCounts      = 42;      // shortest pause between a pulse and the next step
                int32_t pulseCounts    = 210;
                int32_t leadCounts     = 50;      // the interrupt for the end of a pulse comes this much before the end
                int32_t edgeCounts     = 12;      // the pulse is waited for this much shorter: the time the code around the edges takes
                int32_t width          = 210;     // of the running pulse, counted from the due time of its step
                int32_t dirCounts      = 210;     // setup time of DIR
                int32_t late           = 0;       // counts by which the steps of the current event were made after their due time
                float countsPerSecond  = 42e6f;
                uint32_t delayBits     = 0xFFFFFFFF; // the delay converted last, as its bit pattern
                uint32_t delayQ16      = 0;          // and its counts, with 16 fractional bits
                uint32_t restQ16       = 0;          // fraction of a count left over from the last event
                bool waitPulse         = false;      // the pulse is short: it is waited for, without a compare event
                bool armed             = false;      // the compare interrupt of the timer channel is on
                uint16_t dirs          = 0;          // bit i: DIR of motor i is at "count up"
                uint16_t dirsKnown     = 0;          // bit i: `dirs` holds the level of the DIR pin of motor i
                uint16_t due           = 0;     // counter value at which the current event is due
                int32_t nextTotal      = 0;     // counts from the current event to the next one
                bool started           = false;
                bool hasNext           = false; // `next` holds a fetched event
                bool last              = false; // fetch() has returned false: the current event is the last one
                Event cur, next;
                Motor motors[maxMotors];
            };

            Chan chans[maxChannels];
            int8_t channelOfTimer[timerCount][perTimer]; // channel of the library on a compare channel, -1: none
            uint8_t takenOfTimer[timerCount];            // bit k: compare channel k is taken by a channel of the library
            uint32_t armedOfTimer[timerCount];           // the status bits of the compare channels whose interrupt is on
            uint32_t coreVector[timerCount];             // the handler of the core, while the library holds the timer
            bool tablesReady   = false;
            bool madeLateEvent = false; // an interrupt has made an event that was due already
            uint32_t lockDepth    = 0;
            uint32_t savedPrimask = 0;
            volatile uint32_t callsWithoutWork = 0;

            uint32_t ramVectors[vectorCount] __attribute__((aligned(512)));
            uint32_t* vectors = nullptr; // the vector table in use, once it is in RAM

            void isrTimer0();
            void isrTimer1();
            void isrTimer2();
            void isrTimer3();
            void isrTimer4();
            void isrTimer5();
            void (*const timerIsr[6])() = {isrTimer0, isrTimer1, isrTimer2, isrTimer3, isrTimer4, isrTimer5};

            void prepareTables()
            {
                if (tablesReady) return;
                for (auto& t : channelOfTimer)
                    for (int8_t& o : t) o = -1;
                for (uint8_t& o : takenOfTimer) o = 0;
                for (uint32_t& o : armedOfTimer) o = 0;

                // The vector table goes to RAM, unless the program has put it there already.
                uint32_t* table = (uint32_t*)SCB->VTOR;
                if ((uint32_t)table < 0x20000000u)
                {
                    for (unsigned i = 0; i < vectorCount; i++) ramVectors[i] = table[i];
                    uint32_t primask = __get_PRIMASK();
                    __disable_irq();
                    SCB->VTOR = (uint32_t)ramVectors;
                    __DSB();
                    if ((primask & 1) == 0) __enable_irq();
                    table = ramVectors;
                }
                vectors     = table;
                tablesReady = true;
            }

            // The clock of a timer. It is twice the clock of its bus if the bus clock is divided.
            float timerClock(const Timer& t)
            {
                uint32_t bus     = t.apb2 ? HAL_RCC_GetPCLK2Freq() : HAL_RCC_GetPCLK1Freq();
                uint32_t divided = RCC->CFGR & (t.apb2 ? RCC_CFGR_PPRE2 : RCC_CFGR_PPRE1);
                return (float)(divided ? 2 * bus : bus);
            }

            // Counts since the counter had the value `since` (less than one round).
            inline int32_t elapsed(const Chan& c, uint16_t since)
            {
                return (int32_t)(uint16_t)((uint16_t)c.tim->CNT - since);
            }

            // Has the time `counts` after `since` come? Also true a few counts before it: a compare value
            // that close to the counter may not be taken over in time, so the caller waits these counts.
            inline bool reached(const Chan& c, uint16_t since, int32_t counts)
            {
                return elapsed(c, since) + guard >= counts;
            }

            inline void waitFor(const Chan& c, uint16_t since, int32_t counts)
            {
                while (elapsed(c, since) < counts) {} // at most `guard` counts
            }

            inline void clearFlag(const Chan& c) // a flag is cleared by writing 0 to it; writing 1 changes nothing
            {
                c.tim->SR = ~c.bit;
            }

            // Delay of an event in timer counts. The fraction is carried over, so that the steps do not drift. A
            // step needs at least the time of the pulse before it and a short pause.
            // At constant speed all events have the same delay; it is converted once.
            inline int32_t toCounts(Chan& c, const Event& e, bool afterPulse)
            {
                uint32_t bits;
                memcpy(&bits, &e.delay, sizeof(bits));
                if (bits != c.delayBits)
                {
                    c.delayBits  = bits;
                    float counts = e.delay * c.countsPerSecond;
                    c.delayQ16   = counts < 65000.0f ? (uint32_t)(counts * 65536.0f) : 65000u << 16;
                }
                uint32_t sum  = c.delayQ16 + c.restQ16;
                c.restQ16     = sum & 0xFFFF;
                int32_t n     = (int32_t)(sum >> 16);
                int32_t least = afterPulse ? c.pulseCounts + c.minCounts : c.minCounts;
                if (n < least) n = least;
                if (n > maxCounts) n = maxCounts;
                return n;
            }

            // Sets the DIR pins of the motors that step in the event. Only pins that have to change are written.
            // @return true if a pin was written: the step has to wait for the setup time
            inline bool setDirs(Chan& c, const Event& e)
            {
                uint32_t change = (uint32_t)(((e.dirMask ^ c.dirs) | ~c.dirsKnown) & e.stepMask);
                if (change == 0) return false;
                c.dirs       = (uint16_t)((c.dirs & ~change) | (e.dirMask & change));
                c.dirsKnown  = (uint16_t)(c.dirsKnown | change);
                bool written = false;
                for (uint32_t m = change; m != 0; m &= m - 1)
                {
                    unsigned i     = (unsigned)__builtin_ctz(m);
                    const Motor& k = c.motors[i];
                    if (!k.dirPort) continue;
                    *k.dirPort = ((e.dirMask >> i) & 1) ? k.dirUp : k.dirDown;
                    written    = true;
                }
                return written;
            }

            // Gives the compare channel back, and the timer with it if this was its last one. To be called
            // with the interrupts of the timer kept out (in its interrupt, or locked).
            void releaseTimer(unsigned ch)
            {
                Chan& c = chans[ch];
                if (c.timer >= 0)
                {
                    const Timer& timer = timers[c.timer];
                    c.tim->DIER &= ~c.bit;
                    c.tim->SR = ~c.bit;
                    armedOfTimer[c.timer] &= ~c.bit;
                    takenOfTimer[c.timer] &= (uint8_t) ~(1u << c.compare);
                    channelOfTimer[c.timer][c.compare] = -1;
                    if (takenOfTimer[c.timer] == 0) // the timer goes back as it comes out of a reset
                    {
                        NVIC_DisableIRQ(timer.irq);
                        c.tim->CR1  = 0;
                        c.tim->DIER = 0;
                        c.tim->SR   = 0;
                        NVIC_ClearPendingIRQ(timer.irq);
                        vectors[16 + timer.irq] = coreVector[c.timer];
                        *timer.clockEnable &= ~timer.clockBit;
                    }
                }
                c.armed   = false;
                c.tim     = nullptr;
                c.ccr     = nullptr;
                c.timer   = -1;
                c.compare = -1;
                c.phase   = Phase::closed;
            }

            // The edge that is due on the step pins of a channel: the steps of the current event, or the end of
            // their pulse.
            inline void makeEdge(const Chan& c)
            {
                bool step = c.phase == Phase::beforeStep;
                for (uint32_t m = c.cur.stepMask; m != 0; m &= m - 1)
                {
                    const Motor& k = c.motors[__builtin_ctz(m)];
                    *k.stepPort    = step ? k.stepActive : k.stepIdle;
                }
            }

            // One compare interrupt of a channel; its flag is cleared already. `edgeDone`: the edge that is due
            // was made already.
            __attribute__((always_inline)) inline void service(unsigned ch, bool edgeDone)
            {
                Chan& c = chans[ch];
                for (;;)
                {
                    if (c.phase == Phase::beforeStep) // the current event is due: make its steps
                    {
                        bool pulse = c.cur.stepMask != 0; // false: a wait, nothing to end
                        if (!edgeDone)
                        {
                            makeEdge(c);
                            c.late = pulse ? elapsed(c, c.due) : 0;
                        }
                        edgeDone      = false;
                        c.phase       = Phase::inPulse;
                        int32_t width = c.late + c.pulseCounts; // of the pulse, counted from the due time
                        if (width > maxCounts) width = maxCounts;
                        width -= c.edgeCounts;
                        c.width = width;
                        if (pulse && !c.waitPulse) *c.ccr = (uint16_t)(c.due + width - c.leadCounts); // shortly before the end of the pulse

                        if (c.cur.arrived)
                        {
                            arrived(ch); // the sketch may give a command, also an emergency stop
                            if (c.phase != Phase::inPulse) return;
                        }
                        c.hasNext = fetch(ch, c.next);
                        c.last    = !c.hasNext;
                        if (c.hasNext) c.nextTotal = toCounts(c, c.next, c.cur.stepMask != 0);

                        if (pulse)
                        {
                            if (c.waitPulse)
                            {
                                waitFor(c, c.due, width); // a short pulse: no second interrupt for its end
                            }
                            else
                            {
                                if (!reached(c, c.due, width - c.leadCounts)) return; // wait for the end of the pulse
                                clearFlag(c);                                         // it has passed already, or nearly
                                madeLateEvent = true;
                            }
                        }
                    }

                    // the end of the pulse (of a wait: nothing)
                    if (!edgeDone)
                    {
                        if (c.cur.stepMask != 0) waitFor(c, c.due, c.width);
                        makeEdge(c);
                    }
                    edgeDone = false;
                    if (c.last)
                    {
                        releaseTimer(ch);
                        finished(ch);
                        return;
                    }
                    uint16_t previous = c.due;
                    if (c.late != 0) // the pulse ended later: the pause after it is kept
                    {
                        int32_t least = c.late + c.pulseCounts + c.minCounts;
                        if (least > maxCounts) least = maxCounts;
                        if (c.cur.stepMask != 0 && least > c.nextTotal) c.nextTotal = least;
                        c.late = 0;
                    }
                    c.due     = (uint16_t)(previous + c.nextTotal);
                    c.cur     = c.next;
                    c.hasNext = false;
                    c.phase   = Phase::beforeStep;
                    if (setDirs(c, c.cur)) // the step no earlier than the setup time from now
                    {
                        int32_t least = elapsed(c, previous) + c.dirCounts;
                        if (least > maxCounts) least = maxCounts;
                        if (least > c.nextTotal)
                        {
                            c.nextTotal = least;
                            c.due       = (uint16_t)(previous + least);
                        }
                    }
                    *c.ccr = c.due;
                    if (!reached(c, previous, c.nextTotal)) return; // the next event is still ahead
                    waitFor(c, previous, c.nextTotal);              // it is due already (the interrupt was served late): make it now
                    clearFlag(c);
                    madeLateEvent = true;
                }
            }

            // The compare interrupt of a timer, shared by its four channels. Only the channels that the library
            // has started are looked at.
            //
            // When several channels are due at the same time, first the edges of all of them are made and only
            // then the rest of the work (fetching the next events) is done. Otherwise the edge of one motor
            // would wait for the calculations of another one.
            __attribute__((always_inline)) inline void serviceTimer(unsigned t)
            {
                TIM_TypeDef* tim = timers[t].tim;
                uint32_t flags   = tim->SR & armedOfTimer[t];
                unsigned n       = 0;
                if (flags != 0)
                {
                    tim->SR = ~flags;
                    if ((flags & (flags - 1)) == 0) // one channel, the usual case
                    {
                        n = 1;
                        service((unsigned)channelOfTimer[t][__builtin_ctz(flags) - 1], false); // the flag of compare channel 1 is bit 1
                    }
                    else
                    {
                        uint8_t due[perTimer];
                        for (uint32_t m = flags; m != 0; m &= m - 1)
                        {
                            int8_t ch = channelOfTimer[t][__builtin_ctz(m) - 1];
                            Chan& c   = chans[ch];
                            if (c.phase == Phase::inPulse && c.cur.stepMask != 0) waitFor(c, c.due, c.width);
                            makeEdge(c);
                            if (c.phase == Phase::beforeStep) c.late = c.cur.stepMask != 0 ? elapsed(c, c.due) : 0;
                            due[n++] = (uint8_t)ch;
                        }
                        for (unsigned i = 0; i < n; i++)
                            if (chans[due[i]].armed) service(due[i], true);
                    }
                }

                // When an event became due while this call was running, service() has made it at once. The
                // processor has noted the request of that event nevertheless and would call the interrupt
                // again, for nothing. The request is taken back here; it stays if a channel still has
                // something due (its flag holds the interrupt line active). A call that finds no flag is
                // counted (see Stm32Backend.h).
                if (madeLateEvent || n != 1)
                {
                    madeLateEvent = false;
                    if (takenOfTimer[t] != 0) NVIC_ClearPendingIRQ(timers[t].irq);
                    if (n == 0) callsWithoutWork = callsWithoutWork + 1;
                }
            }

            TEENSYSTEP_HOT void isrTimer0() { serviceTimer(0); }
            TEENSYSTEP_HOT void isrTimer1() { serviceTimer(timerCount > 1 ? 1 : 0); }
            TEENSYSTEP_HOT void isrTimer2() { serviceTimer(timerCount > 2 ? 2 : 0); }
            TEENSYSTEP_HOT void isrTimer3() { serviceTimer(timerCount > 3 ? 3 : 0); }
            TEENSYSTEP_HOT void isrTimer4() { serviceTimer(timerCount > 4 ? 4 : 0); }
            TEENSYSTEP_HOT void isrTimer5() { serviceTimer(timerCount > 5 ? 5 : 0); }

            // Takes the timer: clock on, the counter free running with 16 bits, the compare channels without
            // pins, its interrupt to the handler of the library.
            void takeTimer(unsigned t)
            {
                const Timer& timer = timers[t];
                *timer.clockEnable |= timer.clockBit;
                (void)*timer.clockEnable; // the clock is there after this access

                TIM_TypeDef* tim = timer.tim;
                float clock      = timerClock(timer);
                uint32_t divider = (uint32_t)(clock / highestRate) + 1;
                tim->CR1         = 0;
                tim->CR2         = 0;
                tim->SMCR        = 0;
                tim->DIER        = 0;
                tim->CCMR1       = 0; // compare, no preload: a new compare value counts at once
                tim->CCMR2       = 0;
                tim->CCER        = 0; // no pins
                tim->PSC         = divider - 1;
                tim->ARR         = 0xFFFF;
                tim->EGR         = TIM_EGR_UG; // takes the divider over
                tim->SR          = 0;
                tim->CR1         = TIM_CR1_CEN;

                coreVector[t]           = vectors[16 + timer.irq];
                vectors[16 + timer.irq] = (uint32_t)timerIsr[t];
                NVIC_ClearPendingIRQ(timer.irq);
                NVIC_SetPriority(timer.irq, interruptPriority >> 4);
                NVIC_EnableIRQ(timer.irq);
            }

            uint32_t nowhere; // written instead of a port, for a pin number the board does not have

            volatile uint32_t* portRegister(PinName name) // the register that sets and resets the pins of its port
            {
                GPIO_TypeDef* port = name == NC ? nullptr : get_GPIO_Port(STM_PORT(name));
                return port ? &port->BSRR : &nowhere;
            }

            // Sets the level of a pin and makes it an output, in this order (no pulse on a pin that was an input).
            void outputAt(uint8_t pin, bool high)
            {
                PinName name = digitalPinToPinName(pin);
                if (name == NC) return;
                set_GPIO_Port_Clock(STM_PORT(name));
                uint32_t mask       = 1u << STM_PIN(name);
                *portRegister(name) = high ? mask : mask << 16;
                pinMode(pin, OUTPUT);
            }
        }

        //----------------------------------------------------------------------------------------------------
        // the backend interface

        float maxDelay()
        {
            return longestDelay;
        }

        void initMotor(const MotorPins& pins)
        {
            if (pins.step != noPin) outputAt(pins.step, !pins.stepActiveHigh);
            if (pins.dir != noPin) outputAt(pins.dir, pins.dirHighCountsUp);
        }

        void setPin(uint8_t pin, bool level)
        {
            if (pin != noPin) outputAt(pin, level);
        }

        errorCode open(unsigned channel, const ChannelSetup& setup)
        {
            prepareTables();
            lock();
            int found = -1; // a timer the library holds and that has a compare channel left ...
            for (unsigned t = 0; t < timerCount && found < 0; t++)
                if (takenOfTimer[t] != 0 && takenOfTimer[t] != 0x0F && !((excludedTimers >> timers[t].number) & 1)) found = (int)t;
            for (unsigned t = 0; t < timerCount && found < 0; t++) // ... or the first one that nothing else uses
                if (takenOfTimer[t] == 0 && (*timers[t].clockEnable & timers[t].clockBit) == 0 && !((excludedTimers >> timers[t].number) & 1))
                {
                    takeTimer(t);
                    found = (int)t;
                }
            if (found < 0)
            {
                unlock();
                return errorCode::noTimer;
            }
            unsigned k = (unsigned)__builtin_ctz(~(uint32_t)takenOfTimer[found]);
            takenOfTimer[found] |= (uint8_t)(1u << k);
            channelOfTimer[found][k] = (int8_t)channel;
            unlock();

            const Timer& timer = timers[found];
            Chan& c            = chans[channel];
            c                  = Chan();
            c.timer            = (int8_t)found;
            c.compare          = (int8_t)k;
            c.count            = (uint8_t)setup.count;
            c.tim              = timer.tim;
            c.ccr              = &timer.tim->CCR1 + k;
            c.bit              = TIM_SR_CC1IF << k; // the same bit as in the interrupt enable register
            c.countsPerSecond  = timerClock(timer) / (float)(timer.tim->PSC + 1);
            c.minCounts        = (int32_t)(pauseTime * c.countsPerSecond) + guard;
            float pulse        = setup.pulseWidth * 1e-6f * c.countsPerSecond;
            float longest      = 16384;
            c.pulseCounts      = pulse < (float)c.minCounts ? c.minCounts : pulse > longest ? (int32_t)longest : (int32_t)pulse;
            c.waitPulse        = setup.pulseWidth * 1e-6f <= shortPulse;
            c.leadCounts       = (int32_t)(leadTime * c.countsPerSecond);
            if (c.leadCounts > c.pulseCounts / 2) c.leadCounts = c.pulseCounts / 2;
            c.edgeCounts       = (int32_t)(edgeTime * c.countsPerSecond);
            if (c.edgeCounts > c.pulseCounts / 4) c.edgeCounts = c.pulseCounts / 4;
            float dirSetup     = setup.dirSetup * 1e-6f * c.countsPerSecond;
            c.dirCounts        = dirSetup > longest ? (int32_t)longest : dirSetup > 0 ? (int32_t)dirSetup + 1 : 0;
            for (unsigned i = 0; i < setup.count; i++)
            {
                const MotorPins& p = setup.motors[i];
                Motor& m           = c.motors[i];
                PinName step       = digitalPinToPinName(p.step);
                uint32_t stepMask  = 1u << STM_PIN(step);
                m.stepPort         = portRegister(step);
                m.stepActive       = p.stepActiveHigh ? stepMask : stepMask << 16;
                m.stepIdle         = p.stepActiveHigh ? stepMask << 16 : stepMask;
                m.dirPort          = nullptr;
                if (p.dir == noPin) continue;
                PinName dir      = digitalPinToPinName(p.dir);
                uint32_t dirMask = 1u << STM_PIN(dir);
                m.dirPort        = portRegister(dir);
                m.dirUp          = p.dirHighCountsUp ? dirMask : dirMask << 16;
                m.dirDown        = p.dirHighCountsUp ? dirMask << 16 : dirMask;
            }
            c.phase = Phase::beforeStep;
            return errorCode::OK;
        }

        void start(unsigned channel)
        {
            Chan& c = chans[channel];
            if (c.phase == Phase::closed) return;
            if (c.started)
            {
                if (c.last) // the last event is being executed and a new command has come: go on
                {
                    c.hasNext = fetch(channel, c.next);
                    c.last    = !c.hasNext;
                    if (c.hasNext) c.nextTotal = toCounts(c, c.next, c.cur.stepMask != 0);
                }
                return;
            }
            if (!fetch(channel, c.cur)) // nothing to do at all
            {
                lock();
                releaseTimer(channel);
                unlock();
                finished(channel);
                return;
            }
            c.started = true;
            c.last    = false;
            c.hasNext = false;
            c.phase   = Phase::beforeStep;
            bool dirWritten = setDirs(c, c.cur);

            int32_t first = toCounts(c, c.cur, false);
            if (first < 8 * guard) first = 8 * guard; // far enough ahead for the compare value to be taken over
            if (dirWritten && first < c.dirCounts) first = c.dirCounts;
            lock();
            c.due   = (uint16_t)((uint16_t)c.tim->CNT + first);
            *c.ccr  = c.due;
            c.armed = true;
            armedOfTimer[c.timer] |= c.bit;
            c.tim->SR = ~c.bit; // flag cleared, interrupt on
            c.tim->DIER |= c.bit;
            unlock();
        }

        void halt(unsigned channel, int32_t* notExecuted)
        {
            Chan& c = chans[channel];
            for (unsigned i = 0; i < maxMotors; i++) notExecuted[i] = 0;
            if (c.phase == Phase::closed) return;

            lock(); // no further interrupt of this channel
            if (c.tim) c.tim->DIER &= ~c.bit;
            if (c.timer >= 0) armedOfTimer[c.timer] &= ~c.bit;
            c.armed = false;
            unlock();
            auto count = [&](const Event& e) {
                for (uint32_t m = e.stepMask; m != 0; m &= m - 1)
                {
                    unsigned i = (unsigned)__builtin_ctz(m);
                    notExecuted[i] += ((e.dirMask >> i) & 1) ? 1 : -1;
                }
            };
            if (c.started && c.phase == Phase::beforeStep) count(c.cur); // fetched, its steps not made yet
            if (c.started && c.phase == Phase::inPulse)
            {
                if (c.hasNext) count(c.next);
                delayMicroseconds((uint32_t)((float)c.pulseCounts * 1e6f / c.countsPerSecond) + 1); // let the pulse that has begun end
                for (uint32_t m = c.cur.stepMask; m != 0; m &= m - 1)
                {
                    const Motor& k = c.motors[__builtin_ctz(m)];
                    *k.stepPort    = k.stepIdle;
                }
            }
            lock();
            releaseTimer(channel);
            unlock();
        }

        void lock()
        {
            uint32_t primask = __get_PRIMASK();
            __disable_irq();
            if (lockDepth++ == 0) savedPrimask = primask;
        }

        void unlock()
        {
            if (--lockDepth == 0 && (savedPrimask & 1) == 0) __enable_irq();
        }

        void idle()
        {
            yield();
        }

        void setInterruptPriority(uint8_t priority)
        {
            interruptPriority = priority;
            for (unsigned t = 0; t < timerCount; t++) // the timers the library holds now; the others get it when they are taken
                if (takenOfTimer[t] != 0) NVIC_SetPriority(timers[t].irq, priority >> 4);
        }

        void excludeTimers(uint32_t modules)
        {
            excludedTimers = modules;
        }

        uint32_t stm32::timerBit(const void* timer)
        {
            for (const Timer& t : timers)
                if (t.tim == timer) return 1u << t.number;
            return 0;
        }

        uint32_t stm32::interruptsWithoutWork()
        {
            return callsWithoutWork;
        }
    }
}

#endif
