#include "gpio.h"

#include <stdbool.h>

#include "platform_gpio.h"

class GpioModule final {
public:
    static void output_init(Gpio gpio, bool initial_high)
    {
        platform_gpio_output_init(gpio, initial_high);
    }

    static void set(Gpio gpio, bool high)
    {
        platform_gpio_set(gpio, high);
    }

    static void toggle(Gpio gpio)
    {
        platform_gpio_toggle(gpio);
    }
};

void gpio_output_init(Gpio gpio, bool initial_high)
{
    GpioModule::output_init(gpio, initial_high);
}

void gpio_set(Gpio gpio, bool high)
{
    GpioModule::set(gpio, high);
}

void gpio_toggle(Gpio gpio)
{
    GpioModule::toggle(gpio);
}
