#pragma once

// TeensyStep, advanced functions: for programs that calculate the motion themselves, for example a motion
// planner. They are not needed to move motors and groups; for that, include TeensyStep.h.
//
//   #include "TeensyStepAdvanced.h"
//   using namespace TeensyStep;
//
//   StepperGroup xy{x, y};
//   advanced::GroupPath path(xy);
//   path.add({10000, 0},    {100, 50, 10});   // 100 mm at 50 mm/s, pass the targets at 10 mm/s
//   path.add({10000, 5000}, {50, 50, 0});     // the next move, given ahead: it follows without a stop
//
// advanced::GroupPath: moves of a group that follow each other without a stop, given ahead, with their
//                      speeds in the unit of the caller.
// advanced::setInterruptPriority(): priority of the interrupts in which the steps are made.
// advanced::excludeTimers():        timers the library must not use.

#include "TeensyStep.h"
#include "api/GroupPath.h"
#include <initializer_list>
#if defined(ARDUINO_ARCH_STM32)
#include "backend/stm32/Stm32Backend.h"
#endif

namespace TeensyStep
{
    namespace advanced
    {
        /// Priority of the step interrupts unless setInterruptPriority() is called.
        constexpr uint8_t defaultInterruptPriority = backend::defaultInterruptPriority;

        /// @brief Sets the priority of the interrupts in which the step pulses are made. The numbers are
        /// those of the Teensy core (NVIC_SET_PRIORITY): 0 is the most urgent and 255 the least, in steps
        /// of 16; the default of the core for other interrupts is 128, its millisecond interrupt has 32.
        ///
        /// Default: 48. Interrupts with a lower number than the step interrupts delay the step pulses
        /// while they run; interrupts with a higher number are delayed by the step interrupts. With a
        /// priority of 32 or less, an arrival function that takes long stops millis().
        ///
        /// Takes effect at once, also for motors that are moving.
        inline void setInterruptPriority(uint8_t priority) { backend::setInterruptPriority(priority); }

#if defined(__IMXRT1062__) || defined(__MK64FX512__) || defined(__MK66FX1M0__)
        /// The timer modules of the board, for excludeTimers().
#if defined(__IMXRT1062__)
        enum class Timer : uint8_t { TMR1 = 1, TMR2, TMR3, TMR4 }; ///< the QuadTimer modules of a Teensy 4
#else
        enum class Timer : uint8_t { FTM0, FTM1, FTM2, FTM3 }; ///< the FlexTimer modules of a Teensy 3.5 or 3.6
#endif

        /// @brief Names the timers the library must not use, for example because another library or the
        /// sketch needs them:
        ///
        ///     advanced::excludeTimers({advanced::Timer::TMR2, advanced::Timer::TMR3});
        ///
        /// A timer is excluded with all its channels. The list replaces the one given before; an empty
        /// list (`{}`) excludes nothing. It counts for moves that start after the call: a motor that is
        /// moving keeps its timer. A move that finds no timer reports noTimer.
        ///
        /// Without this call the library takes any timer that nothing else uses.
        inline void excludeTimers(std::initializer_list<Timer> timers)
        {
            uint32_t modules = 0;
            for (Timer t : timers) modules |= 1u << static_cast<unsigned>(t);
            backend::excludeTimers(modules);
        }
#elif defined(ARDUINO_ARCH_STM32)
        /// @brief Names the timers the library must not use, for example because another library or the
        /// sketch needs them. The timers have the names of the core:
        ///
        ///     advanced::excludeTimers({TIM2, TIM3});
        ///
        /// The list replaces the one given before; an empty list (`{}`) excludes nothing. It counts for
        /// moves that start after the call: a motor that is moving keeps its timer. A move that finds no
        /// timer reports noTimer.
        ///
        /// Without this call the library takes any of its timers that nothing else uses (a timer whose
        /// clock is off), in the order TIM5, TIM4, TIM3, TIM2, TIM1, TIM8.
        inline void excludeTimers(std::initializer_list<const void*> timers)
        {
            uint32_t modules = 0;
            for (const void* t : timers) modules |= backend::stm32::timerBit(t);
            backend::excludeTimers(modules);
        }
#endif
    }
}
