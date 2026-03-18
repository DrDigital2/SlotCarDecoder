#ifndef PLATFORM_GPIO_H
#define PLATFORM_GPIO_H

#include <stdbool.h>

#include "gpio.h"

void platform_gpio_output_init(Gpio gpio, bool initial_high);
void platform_gpio_set(Gpio gpio, bool high);
void platform_gpio_toggle(Gpio gpio);

#endif
