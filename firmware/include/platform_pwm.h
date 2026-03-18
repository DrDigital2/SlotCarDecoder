#ifndef PLATFORM_PWM_H
#define PLATFORM_PWM_H

#include <stdbool.h>

#include "pwm_gpio.h"

bool platform_pwm_gpio_start(const PwmGpioConfig *config);

#endif
