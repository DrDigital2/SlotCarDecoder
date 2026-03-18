#include "carrera_rx.h"
#include "platform_clock.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

class CarreraRxModule final {
public:
    void config_default(CarreraRxConfig *config) const
    {
        if (config == nullptr) {
            return;
        }

        config->invert_signal = false;
        config->half_bit_min_us = 80U;
        config->half_bit_max_us = 128U;
        config->sync_gap_min_us = 6000U;
        config->noise_filter_min_us = 30U;
        config->pull = CARRERA_RX_PULL_NONE;
    }

    bool start(const CarreraRxConfig *config, CarreraRxCallback callback, void *callbackContext)
    {
        if (!is_config_valid(config)) {
            return false;
        }

        const uint32_t primask = save_and_disable_interrupts();
        copy_config(config);
        decodedBlockCallback_ = callback;
        callbackContext_ = callbackContext;
        receiveQueueWriteIndex_ = 0U;
        receiveQueueReadIndex_ = 0U;
        clear_decoder_state();

        configure_pc14_as_input(decoderConfig_.pull);
        configure_timer14_one_megahertz();
        configure_exti_for_pc14();

        manchesterState_.symbol_time_valid = true;
        manchesterState_.interrupt_time_valid = true;
        manchesterState_.symbol_time_us = timer14_count_microseconds();
        manchesterState_.interrupt_time_us = manchesterState_.symbol_time_us;

        nvic_interrupt_set_enable_register_0() = (1UL << exti4_15InterruptNumber);
        isRunning_ = true;
        restore_interrupts(primask);
        return true;
    }

    void stop(void)
    {
        const uint32_t primask = save_and_disable_interrupts();

        register32(extiBaseAddress, extiInterruptMaskRegisterOffset1) &= ~extiPc14LineBit;
        nvic_interrupt_clear_enable_register_0() = (1UL << exti4_15InterruptNumber);
        isRunning_ = false;

        restore_interrupts(primask);
    }

    void reset(void)
    {
        const uint32_t primask = save_and_disable_interrupts();
        receiveQueueWriteIndex_ = 0U;
        receiveQueueReadIndex_ = 0U;
        clear_decoder_state();
        manchesterState_.symbol_time_valid = true;
        manchesterState_.interrupt_time_valid = true;
        manchesterState_.symbol_time_us = timer14_count_microseconds();
        manchesterState_.interrupt_time_us = manchesterState_.symbol_time_us;
        restore_interrupts(primask);
    }

    void process(void)
    {
        while (true) {
            const uint32_t primask = save_and_disable_interrupts();
            if (receiveQueueReadIndex_ == receiveQueueWriteIndex_) {
                restore_interrupts(primask);
                break;
            }

            RawWordSample sample;
            sample.rawWord = receiveQueue_[receiveQueueReadIndex_].rawWord;
            sample.slotIndex = receiveQueue_[receiveQueueReadIndex_].slotIndex;
            sample.timestampMicroseconds16 = receiveQueue_[receiveQueueReadIndex_].timestampMicroseconds16;
            receiveQueueReadIndex_ = static_cast<uint8_t>((receiveQueueReadIndex_ + 1U) & receiveQueueMask);
            restore_interrupts(primask);

            CarreraDecodedBlock decoded;
            decoded.slot_index = sample.slotIndex;
            decoded.timestamp_us_16 = sample.timestampMicroseconds16;
            const bool decodeSuccessful = carrera_protocol_decode_word(sample.rawWord, &decoded);
            if (!decodeSuccessful) {
                decoded.type = CARRERA_BLOCK_UNKNOWN;
            }

            if (decodedBlockCallback_ != nullptr) {
                decodedBlockCallback_(&decoded, callbackContext_);
            }
        }
    }

    void handle_exti_interrupt(void)
    {
        const uint32_t lineBit = extiPc14LineBit;
        const bool risingEdgePending = (register32(extiBaseAddress, extiRisingPendingRegisterOffset1) & lineBit) != 0U;
        const bool fallingEdgePending = (register32(extiBaseAddress, extiFallingPendingRegisterOffset1) & lineBit) != 0U;

        if (!isRunning_) {
            register32(extiBaseAddress, extiRisingPendingRegisterOffset1) = lineBit;
            register32(extiBaseAddress, extiFallingPendingRegisterOffset1) = lineBit;
            return;
        }

        if (risingEdgePending) {
            bool logicalLevelHigh = true;
            if (decoderConfig_.invert_signal) {
                logicalLevelHigh = false;
            }
            on_logical_edge(logicalLevelHigh, timer14_count_microseconds());
            register32(extiBaseAddress, extiRisingPendingRegisterOffset1) = lineBit;
        }

        if (fallingEdgePending) {
            bool logicalLevelHigh = false;
            if (decoderConfig_.invert_signal) {
                logicalLevelHigh = true;
            }
            on_logical_edge(logicalLevelHigh, timer14_count_microseconds());
            register32(extiBaseAddress, extiFallingPendingRegisterOffset1) = lineBit;
        }
    }

private:
    struct RawWordSample {
        uint16_t rawWord;
        uint16_t timestampMicroseconds16;
        uint8_t slotIndex;
    };

    struct ManchesterDecoderState {
        uint16_t symbol_time_us;
        uint16_t interrupt_time_us;
        uint16_t reconstructedWord;
        uint8_t slotIndex;
        bool symbol_time_valid;
        bool interrupt_time_valid;
    };

    static constexpr uint32_t peripheralBaseAddress = 0x40000000UL;
    static constexpr uint32_t rccBaseAddress = peripheralBaseAddress + 0x00021000UL;
    static constexpr uint32_t extiBaseAddress = peripheralBaseAddress + 0x00021800UL;
    static constexpr uint32_t timer14BaseAddress = peripheralBaseAddress + 0x00002000UL;
    static constexpr uint32_t gpioBankBaseAddress = 0x50000000UL;
    static constexpr uint32_t gpioBankStrideBytes = 0x00000400UL;
    static constexpr uint32_t gpioPortCBaseAddress = gpioBankBaseAddress + (2UL * gpioBankStrideBytes);

    static constexpr uint32_t rccIoPortEnableRegisterOffset = 0x34UL;
    static constexpr uint32_t rccApbEnableRegister2Offset = 0x40UL;

    static constexpr uint32_t gpioModeRegisterOffset = 0x00UL;
    static constexpr uint32_t gpioPullUpPullDownRegisterOffset = 0x0CUL;

    static constexpr uint32_t extiRisingTriggerSelectionRegisterOffset1 = 0x00UL;
    static constexpr uint32_t extiFallingTriggerSelectionRegisterOffset1 = 0x04UL;
    static constexpr uint32_t extiRisingPendingRegisterOffset1 = 0x0CUL;
    static constexpr uint32_t extiFallingPendingRegisterOffset1 = 0x10UL;
    static constexpr uint32_t extiConfigurationRegister4Offset = 0x6CUL;
    static constexpr uint32_t extiInterruptMaskRegisterOffset1 = 0x80UL;

    static constexpr uint32_t timerControlRegister1Offset = 0x00UL;
    static constexpr uint32_t timerEventGenerationRegisterOffset = 0x14UL;
    static constexpr uint32_t timerCounterRegisterOffset = 0x24UL;
    static constexpr uint32_t timerPrescalerRegisterOffset = 0x28UL;
    static constexpr uint32_t timerAutoReloadRegisterOffset = 0x2CUL;

    static constexpr uint32_t nvicInterruptSetEnableRegister0Address = 0xE000E100UL;
    static constexpr uint32_t nvicInterruptClearEnableRegister0Address = 0xE000E180UL;

    static constexpr uint32_t rccIoPortEnableGpioCPortBit = (1UL << 2U);
    static constexpr uint32_t rccApbEnable2SystemConfigurationBit = (1UL << 0U);
    static constexpr uint32_t rccApbEnable2Timer14Bit = (1UL << 15U);

    static constexpr uint32_t extiPc14LineBit = (1UL << 14U);
    static constexpr uint8_t exti4_15InterruptNumber = 7U;
    static constexpr uint32_t extiPortSelectionValueForPortC = 2UL;

    static constexpr uint8_t receiveQueueSize = 16U;
    static constexpr uint8_t receiveQueueMask = receiveQueueSize - 1U;
    static constexpr uint8_t emittedSlotCount = 10U;

    static constexpr uint16_t timerAutoReloadMaxValue = 0xFFFFU;
    static constexpr uint32_t timerUpdateGenerationValue = 1UL;

    static constexpr uint16_t emitMaskBySlot[emittedSlotCount] = {
        static_cast<uint16_t>(1U << 12U),
        static_cast<uint16_t>(1U << 9U),
        static_cast<uint16_t>(1U << 8U),
        static_cast<uint16_t>(1U << 9U),
        static_cast<uint16_t>(1U << 9U),
        static_cast<uint16_t>(1U << 9U),
        static_cast<uint16_t>(1U << 9U),
        static_cast<uint16_t>(1U << 9U),
        static_cast<uint16_t>(1U << 7U),
        static_cast<uint16_t>(1U << 9U)
    };

    volatile RawWordSample receiveQueue_[receiveQueueSize] = {};
    volatile uint8_t receiveQueueWriteIndex_ = 0U;
    volatile uint8_t receiveQueueReadIndex_ = 0U;

    ManchesterDecoderState manchesterState_ = {};
    CarreraRxConfig decoderConfig_ = {};
    CarreraRxCallback decodedBlockCallback_ = nullptr;
    void *callbackContext_ = nullptr;
    bool isRunning_ = false;

    static volatile uint32_t &register32(uint32_t baseAddress, uint32_t registerOffset)
    {
        return *reinterpret_cast<volatile uint32_t *>(baseAddress + registerOffset);
    }

    static volatile uint32_t &nvic_interrupt_set_enable_register_0(void)
    {
        return *reinterpret_cast<volatile uint32_t *>(nvicInterruptSetEnableRegister0Address);
    }

    static volatile uint32_t &nvic_interrupt_clear_enable_register_0(void)
    {
        return *reinterpret_cast<volatile uint32_t *>(nvicInterruptClearEnableRegister0Address);
    }

    static uint16_t timer14_count_microseconds(void)
    {
        return static_cast<uint16_t>(register32(timer14BaseAddress, timerCounterRegisterOffset));
    }

    static uint32_t save_and_disable_interrupts(void)
    {
        uint32_t primask;
        __asm volatile("mrs %0, primask" : "=r"(primask));
        __asm volatile("cpsid i");
        return primask;
    }

    static void restore_interrupts(uint32_t primask)
    {
        if ((primask & 0x1U) == 0U) {
            __asm volatile("cpsie i");
        }
    }

    void push_word_sample(uint16_t rawWord, uint8_t slotIndex, uint16_t timestampMicroseconds16)
    {
        const uint8_t writeIndex = receiveQueueWriteIndex_;
        const uint8_t nextWriteIndex = static_cast<uint8_t>((writeIndex + 1U) & receiveQueueMask);

        if (nextWriteIndex == receiveQueueReadIndex_) {
            receiveQueueReadIndex_ = static_cast<uint8_t>((receiveQueueReadIndex_ + 1U) & receiveQueueMask);
        }

        receiveQueue_[writeIndex].rawWord = rawWord;
        receiveQueue_[writeIndex].slotIndex = slotIndex;
        receiveQueue_[writeIndex].timestampMicroseconds16 = timestampMicroseconds16;
        receiveQueueWriteIndex_ = nextWriteIndex;
    }

    void emit_current_word(uint16_t timestampMicroseconds16)
    {
        push_word_sample(manchesterState_.reconstructedWord, manchesterState_.slotIndex, timestampMicroseconds16);
        manchesterState_.reconstructedWord = 0U;
        manchesterState_.slotIndex = static_cast<uint8_t>((manchesterState_.slotIndex + 1U) % emittedSlotCount);
    }

    void on_rising_edge(uint16_t symbolDeltaMicroseconds, uint16_t currentTimeMicroseconds)
    {
        if ((symbolDeltaMicroseconds >= decoderConfig_.half_bit_min_us)
            && (symbolDeltaMicroseconds < decoderConfig_.half_bit_max_us)) {
            manchesterState_.reconstructedWord <<= 1U;
            if ((manchesterState_.reconstructedWord & emitMaskBySlot[manchesterState_.slotIndex]) != 0U) {
                emit_current_word(currentTimeMicroseconds);
            }
            manchesterState_.symbol_time_us = currentTimeMicroseconds;
        }
    }

    void on_falling_edge(uint16_t symbolDeltaMicroseconds, uint16_t currentTimeMicroseconds)
    {
        if ((manchesterState_.reconstructedWord != 0U)
            && (symbolDeltaMicroseconds >= decoderConfig_.half_bit_min_us)
            && (symbolDeltaMicroseconds < decoderConfig_.half_bit_max_us)) {
            manchesterState_.reconstructedWord <<= 1U;
            manchesterState_.reconstructedWord |= 1U;
            if ((manchesterState_.reconstructedWord & emitMaskBySlot[manchesterState_.slotIndex]) != 0U) {
                emit_current_word(currentTimeMicroseconds);
            }
            manchesterState_.symbol_time_us = currentTimeMicroseconds;
        } else {
            if ((manchesterState_.slotIndex == 2U)
                && (manchesterState_.reconstructedWord != 0U)
                && (symbolDeltaMicroseconds >= decoderConfig_.half_bit_max_us)) {
                emit_current_word(currentTimeMicroseconds);
            }
            if (symbolDeltaMicroseconds > decoderConfig_.sync_gap_min_us) {
                if (manchesterState_.reconstructedWord != 0U) {
                    manchesterState_.slotIndex = 0U;
                }
                manchesterState_.reconstructedWord = 1U;
                manchesterState_.symbol_time_us = currentTimeMicroseconds;
            }
        }
    }

    void on_logical_edge(bool logicalLevelHigh, uint16_t currentTimeMicroseconds)
    {
        uint16_t interruptDeltaMicroseconds = 0U;

        if (manchesterState_.interrupt_time_valid) {
            interruptDeltaMicroseconds = static_cast<uint16_t>(currentTimeMicroseconds - manchesterState_.interrupt_time_us);
            if ((decoderConfig_.noise_filter_min_us > 0U)
                && (interruptDeltaMicroseconds < decoderConfig_.noise_filter_min_us)) {
                return;
            }
        } else {
            manchesterState_.interrupt_time_valid = true;
        }
        manchesterState_.interrupt_time_us = currentTimeMicroseconds;

        if (!manchesterState_.symbol_time_valid) {
            manchesterState_.symbol_time_valid = true;
            manchesterState_.symbol_time_us = currentTimeMicroseconds;
            return;
        }

        const uint16_t symbolDeltaMicroseconds = static_cast<uint16_t>(currentTimeMicroseconds - manchesterState_.symbol_time_us);
        if (logicalLevelHigh) {
            on_rising_edge(symbolDeltaMicroseconds, currentTimeMicroseconds);
        } else {
            on_falling_edge(symbolDeltaMicroseconds, currentTimeMicroseconds);
        }
    }

    void clear_decoder_state(void)
    {
        manchesterState_.symbol_time_us = 0U;
        manchesterState_.interrupt_time_us = 0U;
        manchesterState_.reconstructedWord = 0U;
        manchesterState_.slotIndex = 0U;
        manchesterState_.symbol_time_valid = false;
        manchesterState_.interrupt_time_valid = false;
    }

    void copy_config(const CarreraRxConfig *config)
    {
        decoderConfig_.invert_signal = config->invert_signal;
        decoderConfig_.half_bit_min_us = config->half_bit_min_us;
        decoderConfig_.half_bit_max_us = config->half_bit_max_us;
        decoderConfig_.sync_gap_min_us = config->sync_gap_min_us;
        decoderConfig_.noise_filter_min_us = config->noise_filter_min_us;
        decoderConfig_.pull = config->pull;
    }

    static bool is_config_valid(const CarreraRxConfig *config)
    {
        if (config == nullptr) {
            return false;
        }
        if (config->half_bit_min_us == 0U) {
            return false;
        }
        if (config->half_bit_min_us >= config->half_bit_max_us) {
            return false;
        }
        return config->sync_gap_min_us > config->half_bit_max_us;
    }

    static void configure_timer14_one_megahertz(void)
    {
        const uint32_t prescalerValue = (PLATFORM_CLOCK_HZ / 1000000UL) - 1UL;

        register32(rccBaseAddress, rccApbEnableRegister2Offset) |= rccApbEnable2Timer14Bit;

        register32(timer14BaseAddress, timerControlRegister1Offset) = 0U;
        register32(timer14BaseAddress, timerPrescalerRegisterOffset) = prescalerValue;
        register32(timer14BaseAddress, timerAutoReloadRegisterOffset) = timerAutoReloadMaxValue;
        register32(timer14BaseAddress, timerEventGenerationRegisterOffset) = timerUpdateGenerationValue;
        register32(timer14BaseAddress, timerCounterRegisterOffset) = 0U;
        register32(timer14BaseAddress, timerControlRegister1Offset) = 1U;
    }

    static void configure_pc14_as_input(CarreraRxPull pullMode)
    {
        const uint32_t pinShift = 14U * 2U;
        uint32_t pullRegisterValue = 0U;

        register32(rccBaseAddress, rccIoPortEnableRegisterOffset) |= rccIoPortEnableGpioCPortBit;
        register32(gpioPortCBaseAddress, gpioModeRegisterOffset) &= ~(0x3UL << pinShift);

        switch (pullMode) {
        case CARRERA_RX_PULL_UP:
            pullRegisterValue = 0x1UL;
            break;
        case CARRERA_RX_PULL_DOWN:
            pullRegisterValue = 0x2UL;
            break;
        case CARRERA_RX_PULL_NONE:
        default:
            pullRegisterValue = 0x0UL;
            break;
        }

        register32(gpioPortCBaseAddress, gpioPullUpPullDownRegisterOffset) &= ~(0x3UL << pinShift);
        register32(gpioPortCBaseAddress, gpioPullUpPullDownRegisterOffset) |= (pullRegisterValue << pinShift);
    }

    static void configure_exti_for_pc14(void)
    {
        register32(rccBaseAddress, rccApbEnableRegister2Offset) |= rccApbEnable2SystemConfigurationBit;

        register32(extiBaseAddress, extiConfigurationRegister4Offset) &= ~(0xFFUL << 16U);
        register32(extiBaseAddress, extiConfigurationRegister4Offset) |= (extiPortSelectionValueForPortC << 16U);

        register32(extiBaseAddress, extiRisingTriggerSelectionRegisterOffset1) |= extiPc14LineBit;
        register32(extiBaseAddress, extiFallingTriggerSelectionRegisterOffset1) |= extiPc14LineBit;
        register32(extiBaseAddress, extiRisingPendingRegisterOffset1) = extiPc14LineBit;
        register32(extiBaseAddress, extiFallingPendingRegisterOffset1) = extiPc14LineBit;
        register32(extiBaseAddress, extiInterruptMaskRegisterOffset1) |= extiPc14LineBit;
    }
};

static CarreraRxModule carreraRxModule = {};

void carrera_rx_config_default(CarreraRxConfig *config)
{
    carreraRxModule.config_default(config);
}

bool carrera_rx_start(const CarreraRxConfig *config, CarreraRxCallback callback, void *context)
{
    return carreraRxModule.start(config, callback, context);
}

void carrera_rx_stop(void)
{
    carreraRxModule.stop();
}

void carrera_rx_reset(void)
{
    carreraRxModule.reset();
}

void carrera_rx_process(void)
{
    carreraRxModule.process();
}

extern "C" void EXTI4_15_IRQHandler(void)
{
    carreraRxModule.handle_exti_interrupt();
}
