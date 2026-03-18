#include <stdint.h>

#include "carrera_rx.h"
#include "controller_programming.h"
#include "gpio.h"
#include "motor_pwm.h"
#include "nvm_persistence.h"
#include "platform.h"
#include "pwm_gpio.h"
#include "pwm_time.h"
#include "speed_lookup.h"

class CarreraApp final
{
public:
    void init(void)
    {
        gpio_output_init(backlightLedGpio_, false);
        gpio_output_init(frontlightLedGpio_, true);
        (void)motor_pwm_init();

        initialize_nvm();
        apply_ir_profile(programmingModule_.active_controller_address());

        carrera_rx_config_default(&receiverConfig_);
        receiverConfig_.pull = CARRERA_RX_PULL_DOWN;
        (void)carrera_rx_start(&receiverConfig_, &CarreraApp::on_carrera_block, this);
    }

    void run_forever(void)
    {
        while (true)
        {
            carrera_rx_process();
            programmingModule_.tick(uptimeMilliseconds_);

            const uint8_t activeControllerAddress = programmingModule_.active_controller_address();
            const uint8_t pendingControllerAddress = programmingModule_.pending_controller_address();
            const bool hasPendingControllerAddress = programmingModule_.has_pending_controller_address();

            uint8_t activeThrottle = 0U;
            bool activeBrakePressed = false;

            if (activeControllerAddress < controllerCount)
            {
                activeThrottle = controllerStates_[activeControllerAddress].throttle;
                activeBrakePressed = controllerStates_[activeControllerAddress].brakePressed;
            }

            if (current_known_controller_address != activeControllerAddress)
            {
                apply_ir_profile(activeControllerAddress);
            }

            if (activeThrottle > programmedSpeedSource_.value)
            {
                activeThrottle = programmedSpeedSource_.value;
            }

            refresh_persistence_sources(
                activeControllerAddress,
                hasPendingControllerAddress,
                pendingControllerAddress,
                activeThrottle,
                activeBrakePressed);

            uint8_t appliedMotorDuty = throttle_to_pwm_duty_u8(activeThrottle);
            if (programmingModule_.motor_override_active())
            {
                appliedMotorDuty = programmingModule_.motor_override_duty_u8();
            }
            motor_pwm_set_u8(appliedMotorDuty);

            if (programmingModule_.is_programming_mode_active())
            {
                const bool isProgrammingLedOn = programmingModule_.is_programming_led_on();
                gpio_set(backlightLedGpio_, isProgrammingLedOn);
                gpio_set(frontlightLedGpio_, !isProgrammingLedOn);
            }
            else if (programmingModule_.is_arming_feedback_active())
            {
                const bool isArmingLedOn =
                    ((uptimeMilliseconds_ / armingFeedbackBlinkHalfPeriodMilliseconds) % 2U) == 0U;
                gpio_set(backlightLedGpio_, isArmingLedOn);
                gpio_set(frontlightLedGpio_, !activeBrakePressed);
                sync_backlight_tracking(activeThrottle);
                const PwmGpioConfig infraredLedPwmNew_ = {
                    {GPIO_PORT_C, 15U},
                    pwm_time_from_car_profile(static_cast<PwmCarProfile>(activeControllerAddress)),
                    500U,
                };
                (void)pwm_gpio_start(&infraredLedPwmNew_);
            }
            else
            {
                gpio_set(frontlightLedGpio_, !activeBrakePressed);
                gpio_set(backlightLedGpio_, backlight_signature_led_on(activeThrottle));
            }

            const bool safeToErase = (appliedMotorDuty == 0U) || programmingModule_.is_programming_mode_active();
            nvm_.tick(uptimeMilliseconds_, safeToErase);

            platform_delay_ms(loopDelayMilliseconds);
            ++uptimeMilliseconds_;
        }
    }

private:
    uint8_t current_known_controller_address = 1;
    struct ControllerState
    {
        uint8_t throttle;
        bool brakePressed;
    };

    struct PersistedValueSource
    {
        uint8_t value;
        bool dirty;
    };

    static bool source_is_dirty(void *context)
    {
        PersistedValueSource *const source = static_cast<PersistedValueSource *>(context);
        if (source == nullptr)
        {
            return false;
        }

        if (!source->dirty)
        {
            return false;
        }

        source->dirty = false;
        return true;
    }

    static uint8_t source_read_value(void *context)
    {
        PersistedValueSource *const source = static_cast<PersistedValueSource *>(context);
        if (source == nullptr)
        {
            return 0U;
        }

        return source->value;
    }

    static void set_source_value(PersistedValueSource *source, uint8_t newValue)
    {
        if (source == nullptr)
        {
            return;
        }

        if (source->value != newValue)
        {
            source->value = newValue;
            source->dirty = true;
        }
    }

    static bool is_elapsed(
        uint32_t nowMilliseconds,
        uint32_t startMilliseconds,
        uint32_t durationMilliseconds)
    {
        return static_cast<uint32_t>(nowMilliseconds - startMilliseconds) >= durationMilliseconds;
    }

    void sync_backlight_tracking(uint8_t activeThrottle)
    {
        if (activeThrottle > 0U)
        {
            lastDrivingTimestampMilliseconds_ = uptimeMilliseconds_;
        }
        previousThrottleForBacklight_ = activeThrottle;
        decelerationFlashActive_ = false;
    }

    bool backlight_pwm_on_for_duty(uint8_t dutyPercent)
    {
        if (dutyPercent >= 100U)
        {
            return true;
        }

        const uint8_t onSteps = static_cast<uint8_t>(
            (static_cast<uint16_t>(dutyPercent) * backlightPwmSteps + 50U) / 100U);
        const bool isOn = backlightPwmPhase_ < onSteps;
        backlightPwmPhase_ = static_cast<uint8_t>((backlightPwmPhase_ + 1U) % backlightPwmSteps);
        return isOn;
    }

    bool backlight_signature_led_on(uint8_t activeThrottle)
    {
        if ((previousThrottleForBacklight_ > 0U) && (static_cast<uint16_t>(activeThrottle) * 2U < static_cast<uint16_t>(previousThrottleForBacklight_)))
        {
            decelerationFlashActive_ = true;
            decelerationFlashStartTimestampMilliseconds_ = uptimeMilliseconds_;
        }

        if (activeThrottle > 0U)
        {
            lastDrivingTimestampMilliseconds_ = uptimeMilliseconds_;
        }
        previousThrottleForBacklight_ = activeThrottle;

        if (decelerationFlashActive_ && !is_elapsed(
                                            uptimeMilliseconds_,
                                            decelerationFlashStartTimestampMilliseconds_,
                                            decelerationFlashDurationMilliseconds))
        {
            return true;
        }
        decelerationFlashActive_ = false;

        if (is_elapsed(
                uptimeMilliseconds_,
                lastDrivingTimestampMilliseconds_,
                idleHeartbeatStartDelayMilliseconds))
        {
            const uint32_t heartbeatPhaseMilliseconds = uptimeMilliseconds_ % idleHeartbeatPeriodMilliseconds;
            return heartbeatPhaseMilliseconds < idleHeartbeatOnMilliseconds;
        }

        return backlight_pwm_on_for_duty(drivingBacklightDutyPercent);
    }

    void initialize_nvm(void)
    {
        const NvmPersistentState defaults = {
            0U,
            kNvmNoPendingController,
            15U,
            0U,
            0U,
        };

        nvm_.set_default_state(defaults);
        const bool loaded = nvm_.initialize();
        const NvmPersistentState restored = nvm_.state();

        nvm_.register_provider(
            NvmField::CurrentController,
            &CarreraApp::source_is_dirty,
            &CarreraApp::source_read_value,
            &currentControllerSource_);
        nvm_.register_provider(
            NvmField::PendingController,
            &CarreraApp::source_is_dirty,
            &CarreraApp::source_read_value,
            &pendingControllerSource_);
        nvm_.register_provider(
            NvmField::ProgrammedSpeed,
            &CarreraApp::source_is_dirty,
            &CarreraApp::source_read_value,
            &programmedSpeedSource_);
        nvm_.register_provider(
            NvmField::ProgrammedBrake,
            &CarreraApp::source_is_dirty,
            &CarreraApp::source_read_value,
            &programmedBrakeSource_);
        nvm_.register_provider(
            NvmField::ProgrammedFuel,
            &CarreraApp::source_is_dirty,
            &CarreraApp::source_read_value,
            &programmedFuelSource_);

        uint8_t restoredActiveController = 0U;
        uint8_t restoredPendingController = 0U;
        bool restoredHasPendingController = false;

        if (loaded)
        {
            if (restored.current_controller < controllerCount)
            {
                restoredActiveController = restored.current_controller;
            }
            if ((restored.pending_controller != kNvmNoPendingController) && (restored.pending_controller < controllerCount))
            {
                restoredPendingController = restored.pending_controller;
                restoredHasPendingController = true;
            }
        }

        programmingModule_.restore_persistent_addresses(
            restoredActiveController,
            restoredHasPendingController,
            restoredPendingController);
        current_known_controller_address = programmingModule_.active_controller_address();

        currentControllerSource_.value = restoredActiveController;
        pendingControllerSource_.value = restoredHasPendingController
                                             ? restoredPendingController
                                             : kNvmNoPendingController;
        programmedSpeedSource_.value = restored.programmed_speed;
        programmedBrakeSource_.value = restored.programmed_brake;
        programmedFuelSource_.value = restored.programmed_fuel;

        currentControllerSource_.dirty = false;
        pendingControllerSource_.dirty = false;
        programmedSpeedSource_.dirty = false;
        programmedBrakeSource_.dirty = false;
        programmedFuelSource_.dirty = false;
    }

    void apply_ir_profile(uint8_t controllerAddress)
    {
        if (controllerAddress >= controllerCount)
        {
            return;
        }

        PwmGpioConfig irConfige = irConfig(controllerAddress);
        if (pwm_gpio_start(&irConfige))
        {
            current_known_controller_address = controllerAddress;
        }
    }

    void refresh_persistence_sources(
        uint8_t activeControllerAddress,
        bool hasPendingControllerAddress,
        uint8_t pendingControllerAddress,
        uint8_t currentSpeed,
        bool currentBrake)
    {
        set_source_value(&currentControllerSource_, activeControllerAddress);
        set_source_value(
            &pendingControllerSource_,
            hasPendingControllerAddress ? pendingControllerAddress : kNvmNoPendingController);
        (void)currentSpeed;
        (void)currentBrake;
    }

    static void on_carrera_block(const CarreraDecodedBlock *block, void *context)
    {
        CarreraApp *const app = static_cast<CarreraApp *>(context);
        if ((app == nullptr) || (block == nullptr))
        {
            return;
        }
        app->handle_decoded_block(*block);
    }

    void handle_decoded_block(const CarreraDecodedBlock &block)
    {
        programmingModule_.on_decoded_block(block, uptimeMilliseconds_);

        if (block.type != CARRERA_BLOCK_CONTROLLER)
        {
            if (block.type == CARRERA_BLOCK_COMMAND)
            {
                handle_command_block(block.data.command);
            }
            return;
        }

        const uint8_t controllerAddress = block.data.controller.address;
        if (controllerAddress >= controllerCount)
        {
            return;
        }

        controllerStates_[controllerAddress].throttle = block.data.controller.throttle;
        controllerStates_[controllerAddress].brakePressed = block.data.controller.lane_change;
    }

    void handle_command_block(const CarreraCommandBlock &commandBlock)
    {
        CarreraCommand command = CARRERA_COMMAND_PROGRAM_SPEED;
        if (!carrera_command_block_get_enum(&commandBlock, &command))
        {
            return;
        }

        const uint8_t activeControllerAddress = programmingModule_.active_controller_address();
        if (commandBlock.address != activeControllerAddress)
        {
            return;
        }

        switch (command)
        {
        case CARRERA_COMMAND_PROGRAM_SPEED:
            programmedSpeedSource_.value = static_cast<uint8_t>(commandBlock.value & 0x0FU);
            programmedSpeedSource_.dirty = true;
            break;
        case CARRERA_COMMAND_PROGRAM_BRAKE:
            programmedBrakeSource_.value = static_cast<uint8_t>(commandBlock.value & 0x0FU);
            programmedBrakeSource_.dirty = true;
            break;
        case CARRERA_COMMAND_PROGRAM_FUEL:
            programmedFuelSource_.value = static_cast<uint8_t>(commandBlock.value & 0x0FU);
            programmedFuelSource_.dirty = true;
            break;
        default:
            break;
        }
    }

    static constexpr uint8_t controllerCount = 8U;
    static constexpr uint32_t armingFeedbackBlinkHalfPeriodMilliseconds = 60U;
    static constexpr uint32_t idleHeartbeatStartDelayMilliseconds = 4000U;
    static constexpr uint32_t idleHeartbeatPeriodMilliseconds = 1000U;
    static constexpr uint32_t idleHeartbeatOnMilliseconds = 400U;
    static constexpr uint32_t decelerationFlashDurationMilliseconds = 1000U;
    static constexpr uint8_t drivingBacklightDutyPercent = 10U;
    static constexpr uint8_t backlightPwmSteps = 10U;
    static constexpr uint32_t loopDelayMilliseconds = 1U;

    const Gpio backlightLedGpio_ = {GPIO_PORT_A, 0U};
    const Gpio frontlightLedGpio_ = {GPIO_PORT_A, 6U};
    PwmGpioConfig irConfig(uint8_t car_address)
    {
        return {
            {GPIO_PORT_C, 15U},
            pwm_time_from_car_profile(static_cast<PwmCarProfile>(car_address)),
            500U,
        };
    }

    CarreraRxConfig receiverConfig_ = {};
    ControllerProgrammingModule programmingModule_ = {};
    NvmPersistenceModule nvm_ = {};

    ControllerState controllerStates_[controllerCount] = {};

    PersistedValueSource currentControllerSource_ = {};
    PersistedValueSource pendingControllerSource_ = {};
    PersistedValueSource programmedSpeedSource_ = {};
    PersistedValueSource programmedBrakeSource_ = {};
    PersistedValueSource programmedFuelSource_ = {};

    uint32_t uptimeMilliseconds_ = 0U;
    uint32_t lastDrivingTimestampMilliseconds_ = 0U;
    uint32_t decelerationFlashStartTimestampMilliseconds_ = 0U;
    uint8_t previousThrottleForBacklight_ = 0U;
    uint8_t backlightPwmPhase_ = 0U;
    bool decelerationFlashActive_ = false;
};

int main(void)
{
    CarreraApp app;
    app.init();
    app.run_forever();
    return 0;
}
