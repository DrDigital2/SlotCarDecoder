#ifndef PLATFORM_MOTOR_PWM_H
#define PLATFORM_MOTOR_PWM_H

#include <stdbool.h>
#include <stdint.h>

bool platform_motor_pwm_init(uint32_t pwm_frequency_hz);
void platform_motor_pwm_set_u8(uint8_t duty);

#endif
