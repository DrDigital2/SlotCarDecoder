#include "platform_motor_pwm.h"
#include "platform_clock.h"

#include <stdbool.h>
#include <stdint.h>

class PlatformMotorPwmStm32c0 final {
public:
    bool init(uint32_t pwm_frequency_hz)
    {
        if (!compute_arr(pwm_frequency_hz, &motor_arr_)) {
            return false;
        }

        reg32(kRccBase, kRccIopenrOffset) |= (1UL << kRccGpioaenBit);
        reg32(kRccBase, kRccApbenr2Offset) |= (1UL << kRccTim1enBit);

        volatile uint32_t &moder = reg32(kGpioaBase, kGpioModerOffset);
        moder &= ~(0x3UL << (kPa5Pin * 2U));
        moder |= (0x2UL << (kPa5Pin * 2U));

        volatile uint32_t &afrl = reg32(kGpioaBase, kGpioAfrlOffset);
        afrl &= ~(0xFUL << (kPa5Pin * 4U));
        afrl |= (static_cast<uint32_t>(kPa5AfTim1Ch1) << (kPa5Pin * 4U));

        volatile uint32_t &cr1 = reg32(kTim1Base, kTimCr1Offset);
        cr1 = 0UL;

        reg32(kTim1Base, kTimPscOffset) = 0UL;
        reg32(kTim1Base, kTimArrOffset) = static_cast<uint32_t>(motor_arr_);
        reg32(kTim1Base, kTimCcr1Offset) = 0UL;

        volatile uint32_t &ccmr1 = reg32(kTim1Base, kTimCcmr1Offset);
        ccmr1 &= ~(0xFFUL);
        ccmr1 |= (0x68UL);

        volatile uint32_t &ccer = reg32(kTim1Base, kTimCcerOffset);
        ccer &= ~(0xFUL);
        ccer |= 0x1UL;

        reg32(kTim1Base, kTimBdtrOffset) |= (1UL << kTimBdtrMoeBit);
        reg32(kTim1Base, kTimEgrOffset) = (1UL << kTimEgrUgBit);

        cr1 |= (1UL << kTimCr1ArpeBit);
        cr1 |= (1UL << kTimCr1CenBit);

        return true;
    }

    void set_u8(uint8_t duty)
    {
        const uint32_t pulse = ((static_cast<uint32_t>(motor_arr_) + 1UL)
            * static_cast<uint32_t>(duty)
            + kDutyRoundHalf)
            / kDutyScaleMax;
        reg32(kTim1Base, kTimCcr1Offset) = pulse;
    }

private:
    static constexpr uint32_t kPeriphBase = 0x40000000UL;
    static constexpr uint32_t kRccBase = kPeriphBase + 0x00021000UL;
    static constexpr uint32_t kGpioaBase = 0x50000000UL;
    static constexpr uint32_t kTim1Base = kPeriphBase + 0x00012C00UL;

    static constexpr uint32_t kRccIopenrOffset = 0x34UL;
    static constexpr uint32_t kRccApbenr2Offset = 0x40UL;

    static constexpr uint32_t kGpioModerOffset = 0x00UL;
    static constexpr uint32_t kGpioAfrlOffset = 0x20UL;

    static constexpr uint32_t kTimCr1Offset = 0x00UL;
    static constexpr uint32_t kTimEgrOffset = 0x14UL;
    static constexpr uint32_t kTimCcmr1Offset = 0x18UL;
    static constexpr uint32_t kTimCcerOffset = 0x20UL;
    static constexpr uint32_t kTimPscOffset = 0x28UL;
    static constexpr uint32_t kTimArrOffset = 0x2CUL;
    static constexpr uint32_t kTimCcr1Offset = 0x34UL;
    static constexpr uint32_t kTimBdtrOffset = 0x44UL;

    static constexpr uint8_t kTimCr1CenBit = 0U;
    static constexpr uint8_t kTimCr1ArpeBit = 7U;
    static constexpr uint8_t kTimEgrUgBit = 0U;
    static constexpr uint8_t kTimBdtrMoeBit = 15U;

    static constexpr uint8_t kRccGpioaenBit = 0U;
    static constexpr uint8_t kRccTim1enBit = 11U;

    static constexpr uint32_t kPa5Pin = 5U;
    static constexpr uint8_t kPa5AfTim1Ch1 = 5U;

    static constexpr uint32_t kTimerArrMax = 65535UL;
    static constexpr uint32_t kDutyScaleMax = 255UL;
    static constexpr uint32_t kDutyRoundHalf = 127UL;

    uint16_t motor_arr_ = 0U;

    static volatile uint32_t &reg32(uint32_t base, uint32_t offset)
    {
        return *reinterpret_cast<volatile uint32_t *>(base + offset);
    }

    static bool compute_arr(uint32_t pwm_frequency_hz, uint16_t *arr)
    {
        if ((pwm_frequency_hz == 0UL) || (arr == nullptr)) {
            return false;
        }

        const uint32_t ticks = (PLATFORM_CLOCK_HZ + (pwm_frequency_hz / 2UL)) / pwm_frequency_hz;
        if ((ticks < 2UL) || (ticks > (kTimerArrMax + 1UL))) {
            return false;
        }

        *arr = static_cast<uint16_t>(ticks - 1UL);
        return true;
    }
};

static PlatformMotorPwmStm32c0 g_motor_pwm = {};

bool platform_motor_pwm_init(uint32_t pwm_frequency_hz)
{
    return g_motor_pwm.init(pwm_frequency_hz);
}

void platform_motor_pwm_set_u8(uint8_t duty)
{
    g_motor_pwm.set_u8(duty);
}
