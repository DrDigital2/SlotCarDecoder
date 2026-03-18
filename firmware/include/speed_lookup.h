#ifndef SPEED_LOOKUP_H
#define SPEED_LOOKUP_H

#include <stdint.h>

static inline uint8_t throttle_to_pwm_duty_u8(uint8_t throttle)
{
    static constexpr uint8_t throttleToPwmDutyTable[] = {
        0U,
        17U,
        34U,
        51U,
        68U,
        85U,
        102U,
        119U,
        136U,
        153U,
        170U,
        187U,
        204U,
        221U,
        238U,
        255U,
    };

    static constexpr uint8_t maxThrottleIndex =
        static_cast<uint8_t>((sizeof(throttleToPwmDutyTable) / sizeof(throttleToPwmDutyTable[0])) - 1U);

    if (throttle > maxThrottleIndex) {
        return throttleToPwmDutyTable[maxThrottleIndex];
    }

    return throttleToPwmDutyTable[throttle];
}

#endif
