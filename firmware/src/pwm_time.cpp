#include "pwm_time.h"

class PwmTimeModule final {
public:
    static PwmTime from_hz(uint32_t hz)
    {
        const PwmTime time = { hz };
        return time;
    }

    static PwmTime from_millihz(uint32_t millihz)
    {
        return from_hz((millihz + kMilliHzRoundHalf) / kMilliHzPerHz);
    }

    static PwmTime from_car_profile(PwmCarProfile profile)
    {
        switch (profile) {
        case PWM_CAR1:
            return from_hz(15600UL);
        case PWM_CAR2:
            return from_hz(7810UL);
        case PWM_CAR3:
            return from_hz(5210UL);
        case PWM_CAR4:
            return from_hz(3910UL);
        case PWM_CAR5:
            return from_hz(3120UL);
        case PWM_CAR6:
            return from_hz(2600UL);
        case PWM_GHOSTCAR:
            return from_hz(2230UL);
        case PWM_PACECAR:
            return from_hz(1950UL);
        default:
            return from_hz(0UL);
        }
    }

private:
    static constexpr uint32_t kMilliHzPerHz = 1000UL;
    static constexpr uint32_t kMilliHzRoundHalf = 500UL;
};

PwmTime pwm_time_from_hz(uint32_t hz)
{
    return PwmTimeModule::from_hz(hz);
}

PwmTime pwm_time_from_millihz(uint32_t millihz)
{
    return PwmTimeModule::from_millihz(millihz);
}

PwmTime pwm_time_from_car_profile(PwmCarProfile profile)
{
    return PwmTimeModule::from_car_profile(profile);
}
