#ifndef PWM_GPIO_H
#define PWM_GPIO_H

#include <stdbool.h>
#include <stdint.h>

#include "gpio.h"
#include "pwm_time.h"

typedef struct {
    Gpio gpio;
    PwmTime time;
    uint16_t duty_permille;
} PwmGpioConfig;

bool pwm_gpio_start(const PwmGpioConfig *config);

#endif
