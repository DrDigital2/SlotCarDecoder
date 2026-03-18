#include "platform_gpio.h"

#include <stdbool.h>
#include <stdint.h>

class PlatformGpioStm32c0 final {
public:
    static void output_init(Gpio gpio, bool initial_high)
    {
        if (!is_valid(gpio)) {
            return;
        }

        const uint32_t port_base = port_base_for(gpio.port);
        enable_port_clock(gpio.port);

        set(gpio, initial_high);

        volatile uint32_t &moder = reg32(port_base, kGpioModerOffset);
        moder &= ~(0x3UL << (static_cast<uint32_t>(gpio.pin) * 2U));
        moder |= (0x1UL << (static_cast<uint32_t>(gpio.pin) * 2U));
    }

    static void set(Gpio gpio, bool high)
    {
        if (!is_valid(gpio)) {
            return;
        }

        volatile uint32_t &bsrr = reg32(port_base_for(gpio.port), kGpioBsrrOffset);

        if (high) {
            bsrr = (1UL << gpio.pin);
        } else {
            bsrr = (1UL << (static_cast<uint32_t>(gpio.pin) + 16U));
        }
    }

    static void toggle(Gpio gpio)
    {
        if (!is_valid(gpio)) {
            return;
        }

        volatile uint32_t &odr = reg32(port_base_for(gpio.port), kGpioOdrOffset);
        odr ^= (1UL << gpio.pin);
    }

private:
    static constexpr uint32_t kPeriphBase = 0x40000000UL;
    static constexpr uint32_t kRccBase = kPeriphBase + 0x00021000UL;
    static constexpr uint32_t kGpioBankBase = 0x50000000UL;
    static constexpr uint32_t kGpioBankStride = 0x00000400UL;

    static constexpr uint32_t kRccIopenrOffset = 0x34UL;
    static constexpr uint32_t kGpioModerOffset = 0x00UL;
    static constexpr uint32_t kGpioOdrOffset = 0x14UL;
    static constexpr uint32_t kGpioBsrrOffset = 0x18UL;

    static constexpr uint8_t kGpioPinMax = 15U;

    static volatile uint32_t &reg32(uint32_t base, uint32_t offset)
    {
        return *reinterpret_cast<volatile uint32_t *>(base + offset);
    }

    static uint32_t port_base_for(GpioPort port)
    {
        switch (port) {
        case GPIO_PORT_A:
        case GPIO_PORT_B:
        case GPIO_PORT_C:
            return kGpioBankBase + (static_cast<uint32_t>(port) * kGpioBankStride);
        case GPIO_PORT_F:
            return kGpioBankBase + (5UL * kGpioBankStride);
        default:
            return 0UL;
        }
    }

    static bool is_valid(Gpio gpio)
    {
        return (gpio.pin <= kGpioPinMax) && (port_base_for(gpio.port) != 0UL);
    }

    static void enable_port_clock(GpioPort port)
    {
        volatile uint32_t &iopenr = reg32(kRccBase, kRccIopenrOffset);
        iopenr |= (1UL << static_cast<uint32_t>(port));
    }
};

void platform_gpio_output_init(Gpio gpio, bool initial_high)
{
    PlatformGpioStm32c0::output_init(gpio, initial_high);
}

void platform_gpio_set(Gpio gpio, bool high)
{
    PlatformGpioStm32c0::set(gpio, high);
}

void platform_gpio_toggle(Gpio gpio)
{
    PlatformGpioStm32c0::toggle(gpio);
}
