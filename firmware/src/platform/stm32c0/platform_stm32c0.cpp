#include "platform.h"
#include "platform_clock.h"

#include <stdint.h>

class PlatformStm32c0 final {
public:
    static void delay_ms(uint32_t ms)
    {
        const uint32_t cycles_per_ms = kCpuHz / kDelayCycleDivisor;

        while (ms-- > 0U) {
            for (volatile uint32_t i = 0; i < cycles_per_ms; ++i) {
                __asm volatile("nop");
            }
        }
    }

private:
#ifndef CPU_HZ
    static constexpr uint32_t kCpuHz = PLATFORM_CLOCK_HZ;
#else
    static constexpr uint32_t kCpuHz = CPU_HZ;
#endif
    static constexpr uint32_t kDelayCycleDivisor = 40000UL;
};

void platform_delay_ms(uint32_t ms)
{
    PlatformStm32c0::delay_ms(ms);
}
