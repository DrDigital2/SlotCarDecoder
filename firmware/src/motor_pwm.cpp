#include "motor_pwm.h"

#include "platform_motor_pwm.h"

class MotorPwmModule final {
public:
    static bool init(void)
    {
        return platform_motor_pwm_init(kMotorPwmFrequencyHz);
    }

    static void set_u8(uint8_t duty)
    {
        platform_motor_pwm_set_u8(duty);
    }

    static void set_percent(uint8_t duty_percent)
    {
        if (duty_percent > kPercentMax) {
            duty_percent = kPercentMax;
        }

        const uint16_t scaled = static_cast<uint16_t>(
            (static_cast<uint16_t>(duty_percent) * kDutyMax + kPercentHalf) / kPercentMax);
        set_u8(static_cast<uint8_t>(scaled));
    }

private:
    static constexpr uint32_t kMotorPwmFrequencyHz = 30000UL;
    static constexpr uint8_t kPercentMax = 100U;
    static constexpr uint16_t kDutyMax = 255U;
    static constexpr uint16_t kPercentHalf = 50U;
};

bool motor_pwm_init(void)
{
    return MotorPwmModule::init();
}

void motor_pwm_set_u8(uint8_t duty)
{
    MotorPwmModule::set_u8(duty);
}

void motor_pwm_set_percent(uint8_t duty_percent)
{
    MotorPwmModule::set_percent(duty_percent);
}
