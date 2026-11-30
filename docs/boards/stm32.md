# STM32 boards

*Draft for review, 2026-11-30. The STM32 backend is in development and not part of a release. Values marked
TBD have not been measured yet; notes for the reviewer are set in italics.*

The library runs on STM32F4 boards with the Arduino core of STMicroelectronics ("STM32duino"). Sketches are
the same as on a Teensy: the classes `Stepper` and `StepperGroup`, all move commands and the advanced API
work without changes. This chapter describes what is specific to these boards: the installation, the
timers and interrupts the library uses, and the step rates the processors reach.

## Supported boards

| Board | Processor | State |
|---|---|---|
| Nucleo-F401RE | STM32F401RE, 84 MHz | tested with the test suites of the library |
| Nucleo-F446RE | STM32F446RE, 180 MHz | TBD |
| Boards with STM32F411 (for example "Black Pill") | 100 MHz | TBD (compiles, not tested) |
| Boards with STM32F407, F429 | 168 MHz, 180 MHz | TBD (compiles, not tested) |
| STM32F746G-DISCO | STM32F746, 216 MHz | TBD (another processor family) |

"Tested" means that the test suites of the library ran on the board, with the step signals measured by a
logic analyzer. A board that is listed as "compiles" uses the same code, but nobody has measured it.

Other STM32 families (F1, F7, G4, H7 and others) are not supported yet. On these the library compiles,
and every move command returns the error `noTimer`.

## Installation

The library needs the Arduino core of STMicroelectronics. It was developed with version 3.1.0 of the
core (*TBD: the oldest version that works*).

=== "Arduino IDE"

    1.  Open *File → Preferences* and add this address to *Additional boards manager URLs*:

        ```
        https://github.com/stm32duino/BoardManagerFiles/raw/main/package_stmicroelectronics_index.json
        ```

    2.  Open the Boards Manager, search for "STM32 MCU based boards" and install it.
    3.  Install TeensyStep with the Library Manager, version TBD or later.
    4.  Select the board under *Tools → Board → STM32 MCU based boards*, and the exact board under
        *Tools → Board part number*.

=== "PlatformIO"

    *TBD: not tested yet.*

    ```ini
    [env:nucleo_f401re]
    platform  = ststm32
    board     = nucleo_f401re
    framework = arduino
    lib_deps  = luni64/TeensyStep@^TBD
    ```

No option of the *Tools* menu has to be changed for the library. In particular the setting *Optimize* can
stay at its default: the library compiles the functions that make the steps for speed by itself.

## A first sketch

```cpp
#include "TeensyStep.h"

Stepper motor(D2, D3);   // STEP on D2, DIR on D3

void setup()
{
    motor.setMaxSpeed(4000);        // steps per second
    motor.setAcceleration(20000);   // steps per second squared
}

void loop()
{
    motor.moveRel(8000);
    delay(500);
    motor.moveRel(-8000);
    delay(500);
}
```

Every digital pin can be a STEP or DIR pin; the pins need no timer function. On the Nucleo boards the
pins D0 and D1 are connected to the serial port of the debug probe (1) and should be left to it.
{ .annotate }

1.  **Debug probe**

    The second processor on a Nucleo or Discovery board (ST-Link). It programs the main processor and
    passes its serial port on to the PC.

## The clock of the board

All speeds and times of the library are derived from the clock of the processor, so they are as exact as
that clock. With the default settings of the core a Nucleo board runs from the oscillator inside the
processor, which may be off by up to 1 % (the board used for the tests was 0.74 % slow). A motor that is
set to 10,000 steps/s then makes 9,926 steps/s.

Where this matters, for example when the motion has to keep time with another machine, the board has to
run from a crystal. On a Nucleo board the debug probe provides a clock of 8 MHz from its crystal; a sketch
selects it by defining the function `SystemClock_Config()` of the core. (*TBD: a short example, or a link
to the documentation of the core.*) Boards with their own crystal that the core uses, as most boards with
an STM32F411 or F407 do, are exact without this step (*TBD: check for the boards of the table*).

## Timers

Every single motor that moves, and every group that moves, needs one compare channel (1) of a hardware
timer. The library uses the timers that have four such channels and an interrupt of their own:
{ .annotate }

1.  **Compare channel**

    A register of a timer that raises an interrupt when the counter of the timer reaches its value. The
    library uses the channels for the time only; no pin is connected to them.

| Processor | Timers the library uses | Moves at the same time |
|---|---|---|
| STM32F401, F411 | TIM5, TIM4, TIM3, TIM2, TIM1 | 16 |
| STM32F405, F407, F427, F429, F446 | TIM5, TIM4, TIM3, TIM2, TIM1, TIM8 | 16 |

A timer serves four moves. The library takes a timer when the first move needs it, in the order of the
table, and gives it back when its last move has ended; a second timer is taken when a fifth move starts.
A sketch with up to four motors or groups that move at the same time therefore needs one timer, TIM5.

The timers TIM6, TIM7 and TIM9 to TIM14 are never used. The core uses some of them for `tone()` and
`Servo` (on the Nucleo-F401RE: TIM10 and TIM11).

If no timer is free, the move command returns the error `noTimer` and the motor is unchanged.

### Together with PWM, tone(), Servo and HardwareTimer

Before the library takes a timer, it checks whether the timer is in use: a timer whose clock is switched
on belongs to something else and is skipped. This covers a `HardwareTimer` object of the sketch and a
timer that makes PWM with `analogWrite()`, as long as they are set up **before** the motors move.

In the opposite order, `analogWrite()` on a pin that belongs to a timer which motors are using sets that
timer up anew and disturbs the motors. There are two ways to avoid this:

- start the PWM outputs and create the `HardwareTimer` objects in `setup()`, before the first move; or
- tell the library which timers it must not use, as described in the next section.

Which pin belongs to which timer is shown in the pinout of the board. (*TBD: a table for the Nucleo
boards, as the one for the Teensy 4 in "Timers and interrupts".*)

### Excluding timers

A sketch names the timers the library must not use with a function of the advanced API. The timers have
the names of the core:

```cpp
#include "TeensyStepAdvanced.h"
using namespace TeensyStep;

void setup()
{
    advanced::excludeTimers({TIM2, TIM3});   // these two stay free for the sketch
}
```

- The list replaces the list given before. An empty list, `advanced::excludeTimers({})`, excludes nothing.
- The list counts for moves that start after the call. A motor that is moving keeps its timer until its
  move has ended.
- Every excluded timer reduces the number of moves that can run at the same time by four. A move that
  finds no timer returns `noTimer`.

## Interrupts

The step pulses are made in the compare interrupt of the timer. The core of STMicroelectronics defines
the interrupt functions of all timers itself, and a call through them costs about 2 µs. The library
therefore copies the interrupt vector table (1) of the processor into RAM at the first move (512 bytes)
and enters its own function for a timer while it uses that timer. All other interrupts go through the
copy to the functions of the core as before, and the entry of the core is put back when the timer is
given back.
{ .annotate }

1.  **Interrupt vector table**

    The table in which the processor looks up the function to call for each interrupt. It is in the
    flash memory at start; the processor can be told to use a table in RAM instead.

A sketch that moves the vector table itself, or a bootloader that expects it at a fixed place while the
sketch runs, has to take this into account. (*TBD: check with a bootloader, for example the one of a
3D printer board.*)

### Priority

The priority of the step interrupts is set as on a Teensy, with a number from 0 (most urgent) to 255. The
processor has 16 levels and uses the upper four bits of the number: the default of the library, 48, is
level 3.

| Interrupt | Level (0 is the most urgent) |
|---|---|
| Millisecond interrupt of the core (`millis()`) | 0 |
| Serial ports, USB | 1 |
| I2C (`Wire`) | 2 |
| **Step interrupts of the library (default)** | **3** |
| Pin interrupts (`attachInterrupt()`) | 6 |
| `HardwareTimer` functions | 14 |

Interrupts with a lower level than the step interrupts delay a step pulse while they run; interrupts
with a higher level wait for the step interrupts. `advanced::setInterruptPriority()` changes the level,
also for motors that are moving:

```cpp
advanced::setInterruptPriority(16);   // level 1: as urgent as the serial ports
```

*Question for the review: the serial ports and I2C are more urgent than the steps with these defaults,
which differs from the Teensy (there only the millisecond interrupt comes first). Their interrupts are
short, and the effect on the step signal has not been measured yet (TBD). Should the default on STM32 be
more urgent, for example level 1?*

## The step signal

Measured on a Nucleo-F401RE with a logic analyzer at 8 MHz (one sample is 0.125 µs), one motor, pulse
width set to 5 µs, the board running from the clock of the debug probe:

| Step rate | Mean period | Single periods | Pulse width |
|---:|---:|---|---:|
| 20 steps/s | 49,999.9 µs | within one sample of the analyzer | 7.7 µs |
| 1,000 steps/s | 1,000.00 µs | within one sample | 5.12 µs |
| 10,000 steps/s | 100.00 µs | within one sample | 5.12 µs |
| 50,000 steps/s | 20.00 µs | within one sample | 5.12 µs |

**The pulse width is a minimum.** A pulse is never shorter than set. It is longer where the processor
needs more time to calculate the next step than the pulse lasts, because the pulse ends when the
calculation is done: at very low speeds and while a motor accelerates or decelerates (TBD: the width in a
ramp). Drivers accept longer pulses. On a Teensy the calculation is faster than the usual pulse widths, so
the effect does not show there.

The setup time of DIR (`setDirSetupTime()`) is kept as on the Teensy boards: with 100 µs set, the step
follows 101.5 to 103.2 µs after the change of DIR.

## Performance

Measured on a Nucleo-F401RE at 84 MHz. The load is the share of the processor time the step interrupts
take from the sketch; see the chapter *Performance* for the method.

| Motors | Step rate | Load |
|---|---:|---:|
| One motor | 10,000 steps/s | 6 % |
| | 25,000 steps/s | 15 % |
| | 50,000 steps/s | 29 % |
| | 75,000 steps/s | 44 % |
| Group of three motors | 25,000 steps/s | 19 % |
| | 50,000 steps/s | 38 % |
| | 75,000 steps/s | 57 % |
| Group of four motors | 37,500 steps/s | 31 % |
| Four motors on their own | 15,000 steps/s each | 35 % |

In the groups the first motor runs at the stated rate and the others slower (half and a third of it in
the group of three). The values hold for constant speed.

A step at constant speed costs about 6 µs of processor time, a step of a ramp about 6 µs more (*TBD: the
second number is the calculation alone, 6.4 µs; the cost of a whole ramp step has to be measured*). The
step rate a motor reaches is therefore limited by its ramps:

| | Nucleo-F401RE, 84 MHz | Nucleo-F446RE, 180 MHz |
|---|---:|---:|
| Highest step rate of one motor, constant speed | TBD (100,000 steps/s were measured without a loss) | TBD |
| Highest step rate of one motor, with ramps | TBD | TBD |
| Highest step rate of a group of three | TBD | TBD |
| Jitter of a motor at 20,000 steps/s next to three other motors | periods of 45.2 to 53.0 µs instead of 50 | TBD |
| Move command of a group in the arrival function, 2 / 4 / 16 motors | 36 / 45 / 100 µs | TBD |

For comparison: a Teensy 4.1 needs about 1 µs for a step, a Teensy 3.6 about TBD.

**Motion planners.** A planner that hands over a move at every point of a path (chapter *Writing a motion
planner*) needs the time of a move command at each junction. On the F401 this limits the step rate at
which a path can pass its points to TBD (the paths of the Teensy examples, 25,000 to 40,000 steps/s, are
too fast for it).

!!! warning "Step rates that are too high stop the sketch"
    As on the Teensy boards: if the motors together ask for more steps per second than the processor can
    make, the interrupts take all its time, and the sketch stops responding until the motors slow down.
    Keep the sum of the step rates of all motors that move at the same time below TBD steps/s on an F401.

## Limits and differences to the Teensy boards

- **Processors:** STM32F4 only, with the Arduino core of STMicroelectronics. Processors without the
  means to move the vector table (Cortex-M0: STM32F0, G0, L0, C0) cannot be supported in this way.
- **Speed:** a step costs an STM32F401 about six times the processor time it costs a Teensy 4 (the
  comparison with a Teensy 3.6 and the highest step rates: TBD).
- **Pulse width:** a minimum, see above.
- **Clock:** boards that run from the oscillator inside the processor are up to 1 % off.
- **Timers:** whole timers are taken, four moves each; `analogWrite()` on a pin of a timer in use
  disturbs the motors.
- **Memory:** the library needs TBD KB of RAM (512 bytes of it for the vector table) and TBD KB of flash.
- **`excludeTimers()`** takes the timer names of the core (`TIM3`); on a Teensy the names are
  `advanced::Timer::TMR1` and so on.

## For users of version 2 on STM32

Version 2 had a branch for STM32 that used three whole timers for every controller and supported four
controllers. Version 3 needs a quarter of a timer for a motor or a group, has no controllers, and chooses
its timers itself. Sketches written for version 2 compile with the wrappers described in *Installation
and upgrading*. The list of timers that version 2 had in its sources no longer exists; timers that must
stay free are named with `advanced::excludeTimers()`. (*TBD: try the examples of the version 2 branch.*)
