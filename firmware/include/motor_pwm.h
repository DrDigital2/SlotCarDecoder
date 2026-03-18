#ifndef MOTOR_PWM_H
#define MOTOR_PWM_H

#include <stdbool.h>
#include <stdint.h>

bool motor_pwm_init(void);
void motor_pwm_set_u8(uint8_t duty);
void motor_pwm_set_percent(uint8_t duty_percent);

#endif
