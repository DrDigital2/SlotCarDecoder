#ifndef CONTROLLER_PROGRAMMING_H
#define CONTROLLER_PROGRAMMING_H

#include <stdint.h>

#include "carrera_protocol.h"

class ControllerProgrammingModule final {
public:
    ControllerProgrammingModule();

    void tick(uint32_t nowMilliseconds);
    void on_decoded_block(const CarreraDecodedBlock &block, uint32_t nowMilliseconds);

    void restore_persistent_addresses(
        uint8_t activeControllerAddress,
        bool hasPendingControllerAddress,
        uint8_t pendingControllerAddress);

    uint8_t active_controller_address(void) const;
    bool has_pending_controller_address(void) const;
    uint8_t pending_controller_address(void) const;
    bool is_arming_feedback_active(void) const;

    bool is_programming_mode_active(void) const;
    bool is_programming_led_on(void) const;

    bool motor_override_active(void) const;
    uint8_t motor_override_duty_u8(void) const;

private:
    enum class ProgrammingState : uint8_t {
        Normal,
        WaitingForBusPowerCycle,
        ProgrammingWindow,
        ConfirmationVibration,
    };

    struct DoubleTapDetector {
        enum class Phase : uint8_t {
            Idle,
            FirstPress,
            WaitingForSecondPress,
            SecondPress,
        };

        bool update(bool buttonPressed, uint32_t nowMilliseconds);
        void reset(void);

        bool lastButtonPressed = false;
        Phase phase = Phase::Idle;
        uint32_t firstPressTimestampMilliseconds = 0U;
    };

    static constexpr uint8_t controllerCount = 8U;
    static constexpr uint8_t dutyAtThirtyPercentU8 = 77U;

    static constexpr uint32_t firstPressReleaseTimeoutMilliseconds = 600U;
    static constexpr uint32_t secondPressReleaseTimeoutMilliseconds = 2000U;

    static constexpr uint32_t busSignalLossTimeoutMilliseconds = 50U;
    static constexpr uint32_t armingFeedbackDurationMilliseconds = 400U;
    static constexpr uint32_t programmingWindowDurationMilliseconds = 4000U;
    static constexpr uint32_t confirmationVibrationDurationMilliseconds = 200U;
    static constexpr uint32_t programmingLedBlinkPeriodMilliseconds = 200U;

    static bool is_elapsed(uint32_t nowMilliseconds, uint32_t startMilliseconds, uint32_t durationMilliseconds);

    void on_bus_activity(uint32_t nowMilliseconds);
    void begin_programming_window(uint32_t nowMilliseconds);
    void begin_confirmation_vibration(uint32_t nowMilliseconds);
    void return_to_normal_state(void);

    void reset_all_detectors(void);

    ProgrammingState state_ = ProgrammingState::Normal;

    bool isBusSignalAvailable_ = false;
    bool observedBusDropAfterArm_ = false;
    uint32_t lastBusActivityTimestampMilliseconds_ = 0U;

    bool hasPendingProgrammingController_ = false;
    uint8_t pendingProgrammingControllerAddress_ = 0U;
    uint8_t activeControllerAddress_ = 0U;

    uint32_t programmingWindowStartTimestampMilliseconds_ = 0U;
    uint32_t confirmationVibrationStartTimestampMilliseconds_ = 0U;
    uint32_t armingFeedbackStartTimestampMilliseconds_ = 0U;
    uint32_t currentTimestampMilliseconds_ = 0U;

    DoubleTapDetector tapDetectors_[controllerCount] = {};
};

#endif
