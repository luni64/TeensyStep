#pragma once

// TEENSYSTEP_HOT marks the functions that run for every step. On Teensy 3.5 and 3.6 they are placed in RAM:
// at 120 and 180 MHz the processor reads code from the flash memory with wait states, and code in RAM runs
// about twice as fast. On STM32F4 they are compiled for speed: the core of ST compiles for size unless the
// user chooses otherwise in a menu, which costs a quarter of the step rate in ramps. (Code in RAM is slower
// than code in flash there, measured on an F401: 10.4 instead of 8.5 us for a step of a ramp.)
// On the other boards the mark does nothing (a Teensy 4 runs all code from RAM).

#if defined(__MK64FX512__) || defined(__MK66FX1M0__)
#define TEENSYSTEP_HOT __attribute__((section(".fastrun")))
#elif defined(ARDUINO_ARCH_STM32) && defined(STM32F4xx)
#define TEENSYSTEP_HOT __attribute__((optimize("O2")))
#else
#define TEENSYSTEP_HOT
#endif
