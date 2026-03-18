#include "controller_programming.h"

ControllerProgrammingModule::ControllerProgrammingModule() = default;

bool ControllerProgrammingModule::DoubleTapDetector::update(bool buttonPressed, uint32_t nowMilliseconds)
{
    if ((phase == Phase::FirstPress)
        && ControllerProgrammingModule::is_elapsed(
            nowMilliseconds,
            firstPressTimestampMilliseconds,
            ControllerProgrammingModule::firstPressReleaseTimeoutMilliseconds)) {
        reset();
    }

    if (((phase == Phase::WaitingForSecondPress) || (phase == Phase::SecondPress))
        && ControllerProgrammingModule::is_elapsed(
            nowMilliseconds,
            firstPressTimestampMilliseconds,
            ControllerProgrammingModule::secondPressReleaseTimeoutMilliseconds)) {
        reset();
    }

    const bool risingEdge = buttonPressed && !lastButtonPressed;
    const bool fallingEdge = !buttonPressed && lastButtonPressed;
    bool isDoubleTapComplete = false;

    switch (phase) {
    case Phase::Idle:
        if (risingEdge) {
            phase = Phase::FirstPress;
            firstPressTimestampMilliseconds = nowMilliseconds;
        }
        break;

    case Phase::FirstPress:
        if (fallingEdge) {
            if (ControllerProgrammingModule::is_elapsed(
                    nowMilliseconds,
                    firstPressTimestampMilliseconds,
                    ControllerProgrammingModule::firstPressReleaseTimeoutMilliseconds)) {
                reset();
            } else {
                phase = Phase::WaitingForSecondPress;
            }
        }
        break;

    case Phase::WaitingForSecondPress:
        if (risingEdge) {
            phase = Phase::SecondPress;
        }
        break;

    case Phase::SecondPress:
        if (fallingEdge) {
            if (!ControllerProgrammingModule::is_elapsed(
                    nowMilliseconds,
                    firstPressTimestampMilliseconds,
                    ControllerProgrammingModule::secondPressReleaseTimeoutMilliseconds)) {
                isDoubleTapComplete = true;
            }
            reset();
        }
        break;
    }

    lastButtonPressed = buttonPressed;
    return isDoubleTapComplete;
}

void ControllerProgrammingModule::DoubleTapDetector::reset(void)
{
    lastButtonPressed = false;
    phase = Phase::Idle;
    firstPressTimestampMilliseconds = 0U;
}

bool ControllerProgrammingModule::is_elapsed(
    uint32_t nowMilliseconds,
    uint32_t startMilliseconds,
    uint32_t durationMilliseconds)
{
    return static_cast<uint32_t>(nowMilliseconds - startMilliseconds) >= durationMilliseconds;
}

void ControllerProgrammingModule::tick(uint32_t nowMilliseconds)
{
    currentTimestampMilliseconds_ = nowMilliseconds;

    if (isBusSignalAvailable_
        && is_elapsed(
            nowMilliseconds,
            lastBusActivityTimestampMilliseconds_,
            busSignalLossTimeoutMilliseconds)) {
        isBusSignalAvailable_ = false;
        if (state_ == ProgrammingState::WaitingForBusPowerCycle) {
            observedBusDropAfterArm_ = true;
        }
    }

    if (state_ == ProgrammingState::ProgrammingWindow) {
        if (is_elapsed(
                nowMilliseconds,
                programmingWindowStartTimestampMilliseconds_,
                programmingWindowDurationMilliseconds)) {
            return_to_normal_state();
        }
    }

    if (state_ == ProgrammingState::ConfirmationVibration) {
        if (is_elapsed(
                nowMilliseconds,
                confirmationVibrationStartTimestampMilliseconds_,
                confirmationVibrationDurationMilliseconds)) {
            return_to_normal_state();
        }
    }
}

void ControllerProgrammingModule::on_decoded_block(const CarreraDecodedBlock &block, uint32_t nowMilliseconds)
{
    currentTimestampMilliseconds_ = nowMilliseconds;
    on_bus_activity(nowMilliseconds);

    if (block.type != CARRERA_BLOCK_CONTROLLER) {
        return;
    }

    const uint8_t controllerAddress = block.data.controller.address;
    if (controllerAddress >= controllerCount) {
        return;
    }

    if (block.data.controller.throttle > 0U) {
        tapDetectors_[controllerAddress].reset();
        return;
    }

    const bool buttonPressed = block.data.controller.lane_change;
    const bool isDoubleTap = tapDetectors_[controllerAddress].update(buttonPressed, nowMilliseconds);

    if (!isDoubleTap) {
        return;
    }

    if ((state_ == ProgrammingState::Normal) || (state_ == ProgrammingState::WaitingForBusPowerCycle)) {
        pendingProgrammingControllerAddress_ = controllerAddress;
        hasPendingProgrammingController_ = true;
        observedBusDropAfterArm_ = false;
        armingFeedbackStartTimestampMilliseconds_ = nowMilliseconds;
        state_ = ProgrammingState::WaitingForBusPowerCycle;
        reset_all_detectors();
        return;
    }

    if ((state_ == ProgrammingState::ProgrammingWindow)
        && hasPendingProgrammingController_
        && (controllerAddress == pendingProgrammingControllerAddress_)) {
        activeControllerAddress_ = pendingProgrammingControllerAddress_;
        begin_confirmation_vibration(nowMilliseconds);
    }
}

void ControllerProgrammingModule::restore_persistent_addresses(
    uint8_t activeControllerAddress,
    bool hasPendingControllerAddress,
    uint8_t pendingControllerAddress)
{
    if (activeControllerAddress < controllerCount) {
        activeControllerAddress_ = activeControllerAddress;
    } else {
        activeControllerAddress_ = 0U;
    }

    if (hasPendingControllerAddress && (pendingControllerAddress < controllerCount)) {
        hasPendingProgrammingController_ = true;
        pendingProgrammingControllerAddress_ = pendingControllerAddress;
        state_ = ProgrammingState::WaitingForBusPowerCycle;
        observedBusDropAfterArm_ = true;
    } else {
        hasPendingProgrammingController_ = false;
        pendingProgrammingControllerAddress_ = 0U;
        state_ = ProgrammingState::Normal;
        observedBusDropAfterArm_ = false;
    }
}

uint8_t ControllerProgrammingModule::active_controller_address(void) const
{
    return activeControllerAddress_;
}

bool ControllerProgrammingModule::has_pending_controller_address(void) const
{
    return hasPendingProgrammingController_;
}

uint8_t ControllerProgrammingModule::pending_controller_address(void) const
{
    return pendingProgrammingControllerAddress_;
}

bool ControllerProgrammingModule::is_arming_feedback_active(void) const
{
    if (state_ != ProgrammingState::WaitingForBusPowerCycle) {
        return false;
    }

    return !is_elapsed(
        currentTimestampMilliseconds_,
        armingFeedbackStartTimestampMilliseconds_,
        armingFeedbackDurationMilliseconds);
}

bool ControllerProgrammingModule::is_programming_mode_active(void) const
{
    return state_ == ProgrammingState::ProgrammingWindow;
}

bool ControllerProgrammingModule::is_programming_led_on(void) const
{
    if (state_ != ProgrammingState::ProgrammingWindow) {
        return false;
    }

    const uint32_t elapsedMilliseconds = static_cast<uint32_t>(
        currentTimestampMilliseconds_ - programmingWindowStartTimestampMilliseconds_);
    return (elapsedMilliseconds % programmingLedBlinkPeriodMilliseconds)
        < (programmingLedBlinkPeriodMilliseconds / 2U);
}

bool ControllerProgrammingModule::motor_override_active(void) const
{
    return state_ == ProgrammingState::ConfirmationVibration;
}

uint8_t ControllerProgrammingModule::motor_override_duty_u8(void) const
{
    if (state_ == ProgrammingState::ConfirmationVibration) {
        return dutyAtThirtyPercentU8;
    }
    return 0U;
}

void ControllerProgrammingModule::on_bus_activity(uint32_t nowMilliseconds)
{
    const bool wasBusAvailable = isBusSignalAvailable_;
    isBusSignalAvailable_ = true;
    lastBusActivityTimestampMilliseconds_ = nowMilliseconds;

    if (!wasBusAvailable
        && (state_ == ProgrammingState::WaitingForBusPowerCycle)
        && observedBusDropAfterArm_
        && hasPendingProgrammingController_) {
        begin_programming_window(nowMilliseconds);
    }
}

void ControllerProgrammingModule::begin_programming_window(uint32_t nowMilliseconds)
{
    state_ = ProgrammingState::ProgrammingWindow;
    programmingWindowStartTimestampMilliseconds_ = nowMilliseconds;
    reset_all_detectors();
}

void ControllerProgrammingModule::begin_confirmation_vibration(uint32_t nowMilliseconds)
{
    state_ = ProgrammingState::ConfirmationVibration;
    confirmationVibrationStartTimestampMilliseconds_ = nowMilliseconds;
    reset_all_detectors();
}

void ControllerProgrammingModule::return_to_normal_state(void)
{
    state_ = ProgrammingState::Normal;
    hasPendingProgrammingController_ = false;
    observedBusDropAfterArm_ = false;
    reset_all_detectors();
}

void ControllerProgrammingModule::reset_all_detectors(void)
{
    for (uint8_t i = 0U; i < controllerCount; ++i) {
        tapDetectors_[i].reset();
    }
}
