#pragma once

#include <cstdint>

namespace TeensyStep
{
    namespace backend
    {
        /// @brief Diagnostics of the STM32 backend, for tests, and what advanced::excludeTimers() needs.
        namespace stm32
        {
            /// @brief The bit of a timer for backend::excludeTimers(), from its name in the headers of ST
            /// (TIM3). 0 for a timer the backend never uses.
            uint32_t timerBit(const void* timer);

            /// @brief Number of calls of a timer interrupt that found nothing to do, since the start of the
            /// program. A command that stops a motor at once can cause one, if the interrupt of the motor was
            /// waiting at that moment. Moves that run and end by themselves cause none.
            uint32_t interruptsWithoutWork();
        }
    }
}
