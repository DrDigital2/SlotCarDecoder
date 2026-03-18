#include "pwm_gpio.h"

#include "platform_pwm.h"

class PwmGpioModule final {
public:
    static bool start(const PwmGpioConfig *config)
    {
        if (config == nullptr) {
            return false;
        }

        if ((config->duty_permille > kDutyPermilleMax) || (config->time.frequency_hz == 0UL)) {
            return false;
        }

        return platform_pwm_gpio_start(config);
    }

private:
    static constexpr uint16_t kDutyPermilleMax = 1000U;
};

bool pwm_gpio_start(const PwmGpioConfig *config)
{
    return PwmGpioModule::start(config);
}
