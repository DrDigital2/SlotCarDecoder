#ifndef PWM_TIME_H
#define PWM_TIME_H

#include <stdint.h>

typedef enum {
    PWM_CAR1 = 0,
    PWM_CAR2,
    PWM_CAR3,
    PWM_CAR4,
    PWM_CAR5,
    PWM_CAR6,
    PWM_GHOSTCAR,
    PWM_PACECAR
} PwmCarProfile;

typedef struct {
    uint32_t frequency_hz;
} PwmTime;

PwmTime pwm_time_from_hz(uint32_t hz);
PwmTime pwm_time_from_millihz(uint32_t millihz);
PwmTime pwm_time_from_car_profile(PwmCarProfile profile);

#endif
