#include "platform_pwm.h"
#include "platform_clock.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

class PlatformPwmStm32c0 final {
public:
    static bool gpio_start(const PwmGpioConfig *config)
    {
        if (config == nullptr) {
            return false;
        }

        const PwmPinMap *map = find_pin_map(config->gpio);
        if (map == nullptr) {
            return false;
        }

        uint16_t psc = 0U;
        uint16_t arr = 0U;
        if (!calculate_timer(config->time.frequency_hz, &psc, &arr)) {
            return false;
        }

        enable_clocks(*map);
        configure_gpio_af(*map);

        volatile uint32_t &cr1 = reg32(map->timer_base, kTimCr1Offset);
        cr1 = 0UL;

        reg32(map->timer_base, kTimPscOffset) = psc;
        reg32(map->timer_base, kTimArrOffset) = arr;

        volatile uint32_t *ccr_reg = tim_ccr_reg(map->timer_base, map->channel);
        if (ccr_reg == nullptr) {
            return false;
        }

        const uint32_t ccr_value = ((static_cast<uint32_t>(arr) + 1UL)
            * static_cast<uint32_t>(config->duty_permille))
            / kDutyPermilleFull;
        *ccr_reg = ccr_value;

        configure_channel(map->timer_base, map->channel);

        if (map->needs_moe) {
            reg32(map->timer_base, kTimBdtrOffset) |= (1UL << kTimBdtrMoeBit);
        }

        reg32(map->timer_base, kTimEgrOffset) = (1UL << kTimEgrUgBit);

        cr1 |= (1UL << kTimCr1ArpeBit);
        cr1 |= (1UL << kTimCr1CenBit);

        return true;
    }

private:
    struct PwmPinMap {
        Gpio gpio;
        uint32_t timer_base;
        uint32_t rcc_apbenr_offset;
        uint32_t rcc_timer_mask;
        uint8_t channel;
        uint8_t gpio_af;
        bool needs_moe;
    };

    static constexpr uint32_t kPeriphBase = 0x40000000UL;
    static constexpr uint32_t kRccBase = kPeriphBase + 0x00021000UL;
    static constexpr uint32_t kGpioBankBase = 0x50000000UL;
    static constexpr uint32_t kGpioBankStride = 0x00000400UL;

    static constexpr uint32_t kRccIopenrOffset = 0x34UL;
    static constexpr uint32_t kRccApbenr1Offset = 0x3CUL;
    static constexpr uint32_t kRccApbenr2Offset = 0x40UL;

    static constexpr uint32_t kTim3Base = kPeriphBase + 0x00000400UL;
    static constexpr uint32_t kTim1Base = kPeriphBase + 0x00012C00UL;

    static constexpr uint32_t kTimCr1Offset = 0x00UL;
    static constexpr uint32_t kTimEgrOffset = 0x14UL;
    static constexpr uint32_t kTimCcmr1Offset = 0x18UL;
    static constexpr uint32_t kTimCcmr2Offset = 0x1CUL;
    static constexpr uint32_t kTimCcerOffset = 0x20UL;
    static constexpr uint32_t kTimPscOffset = 0x28UL;
    static constexpr uint32_t kTimArrOffset = 0x2CUL;
    static constexpr uint32_t kTimCcr1Offset = 0x34UL;
    static constexpr uint32_t kTimCcr2Offset = 0x38UL;
    static constexpr uint32_t kTimCcr3Offset = 0x3CUL;
    static constexpr uint32_t kTimCcr4Offset = 0x40UL;
    static constexpr uint32_t kTimBdtrOffset = 0x44UL;

    static constexpr uint32_t kGpioModerOffset = 0x00UL;
    static constexpr uint32_t kGpioAfrlOffset = 0x20UL;
    static constexpr uint32_t kGpioAfrhOffset = 0x24UL;

    static constexpr uint8_t kTimCr1CenBit = 0U;
    static constexpr uint8_t kTimCr1ArpeBit = 7U;
    static constexpr uint8_t kTimEgrUgBit = 0U;
    static constexpr uint8_t kTimBdtrMoeBit = 15U;

    static constexpr uint8_t kRccTim3enBit = 1U;
    static constexpr uint8_t kRccTim1enBit = 11U;

    static constexpr uint32_t kTimerClockHz = PLATFORM_CLOCK_HZ;
    static constexpr uint32_t kTimerArrMax = 65535UL;
    static constexpr uint32_t kDutyPermilleFull = 1000UL;

    static volatile uint32_t &reg32(uint32_t base, uint32_t offset)
    {
        return *reinterpret_cast<volatile uint32_t *>(base + offset);
    }

    static uint32_t gpio_port_base(GpioPort port)
    {
        switch (port) {
        case GPIO_PORT_A:
        case GPIO_PORT_B:
        case GPIO_PORT_C:
            return kGpioBankBase + (static_cast<uint32_t>(port) * kGpioBankStride);
        case GPIO_PORT_F:
            return kGpioBankBase + (5UL * kGpioBankStride);
        default:
            return 0UL;
        }
    }

    static const PwmPinMap *find_pin_map(Gpio gpio)
    {
        static const PwmPinMap maps[] = {
            {
                { GPIO_PORT_A, 0U },
                kTim1Base,
                kRccApbenr2Offset,
                (1UL << kRccTim1enBit) | (1UL << 0U),
                1U,
                5U,
                true,
            },
            {
                { GPIO_PORT_C, 15U },
                kTim3Base,
                kRccApbenr1Offset,
                (1UL << kRccTim3enBit),
                3U,
                3U,
                false,
            },
        };

        for (size_t i = 0U; i < (sizeof(maps) / sizeof(maps[0])); ++i) {
            if ((maps[i].gpio.port == gpio.port) && (maps[i].gpio.pin == gpio.pin)) {
                return &maps[i];
            }
        }

        return nullptr;
    }

    static void enable_clocks(const PwmPinMap &map)
    {
        reg32(kRccBase, kRccIopenrOffset) |= (1UL << static_cast<uint32_t>(map.gpio.port));
        reg32(kRccBase, map.rcc_apbenr_offset) |= map.rcc_timer_mask;
    }

    static void configure_gpio_af(const PwmPinMap &map)
    {
        const uint32_t port_base = gpio_port_base(map.gpio.port);
        volatile uint32_t &moder = reg32(port_base, kGpioModerOffset);

        moder &= ~(0x3UL << (static_cast<uint32_t>(map.gpio.pin) * 2U));
        moder |= (0x2UL << (static_cast<uint32_t>(map.gpio.pin) * 2U));

        volatile uint32_t *afr = nullptr;
        uint32_t shift = 0UL;

        if (map.gpio.pin < 8U) {
            afr = &reg32(port_base, kGpioAfrlOffset);
            shift = static_cast<uint32_t>(map.gpio.pin) * 4U;
        } else {
            afr = &reg32(port_base, kGpioAfrhOffset);
            shift = static_cast<uint32_t>(map.gpio.pin - 8U) * 4U;
        }

        *afr &= ~(0xFUL << shift);
        *afr |= (static_cast<uint32_t>(map.gpio_af) << shift);
    }

    static bool calculate_timer(uint32_t freq_hz, uint16_t *psc, uint16_t *arr)
    {
        if ((freq_hz == 0UL) || (psc == nullptr) || (arr == nullptr)) {
            return false;
        }

        uint32_t ticks_per_period = (kTimerClockHz + (freq_hz / 2UL)) / freq_hz;
        if (ticks_per_period < 2UL) {
            ticks_per_period = 2UL;
        }

        uint32_t prescaler_div = (ticks_per_period + kTimerArrMax) / (kTimerArrMax + 1UL);
        if (prescaler_div == 0UL) {
            prescaler_div = 1UL;
        }
        if (prescaler_div > 65536UL) {
            return false;
        }

        uint32_t arr_plus_one = (ticks_per_period + (prescaler_div / 2UL)) / prescaler_div;
        if (arr_plus_one < 2UL) {
            arr_plus_one = 2UL;
        }
        if (arr_plus_one > (kTimerArrMax + 1UL)) {
            arr_plus_one = kTimerArrMax + 1UL;
        }

        *psc = static_cast<uint16_t>(prescaler_div - 1UL);
        *arr = static_cast<uint16_t>(arr_plus_one - 1UL);
        return true;
    }

    static volatile uint32_t *tim_ccr_reg(uint32_t timer_base, uint8_t channel)
    {
        switch (channel) {
        case 1U:
            return &reg32(timer_base, kTimCcr1Offset);
        case 2U:
            return &reg32(timer_base, kTimCcr2Offset);
        case 3U:
            return &reg32(timer_base, kTimCcr3Offset);
        case 4U:
            return &reg32(timer_base, kTimCcr4Offset);
        default:
            return nullptr;
        }
    }

    static void configure_channel(uint32_t timer_base, uint8_t channel)
    {
        volatile uint32_t *ccmr = nullptr;
        uint32_t shift = 0UL;

        if ((channel == 1U) || (channel == 2U)) {
            ccmr = &reg32(timer_base, kTimCcmr1Offset);
            shift = (channel == 1U) ? 0UL : 8UL;
        } else {
            ccmr = &reg32(timer_base, kTimCcmr2Offset);
            shift = (channel == 3U) ? 0UL : 8UL;
        }

        *ccmr &= ~(0xFFUL << shift);
        *ccmr |= (0x68UL << shift);

        volatile uint32_t &ccer = reg32(timer_base, kTimCcerOffset);
        const uint32_t ccer_shift = static_cast<uint32_t>(channel - 1U) * 4U;
        ccer &= ~(0xFUL << ccer_shift);
        ccer |= (0x1UL << ccer_shift);
    }
};

bool platform_pwm_gpio_start(const PwmGpioConfig *config)
{
    return PlatformPwmStm32c0::gpio_start(config);
}
