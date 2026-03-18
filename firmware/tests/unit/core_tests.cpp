#include <gtest/gtest.h>

#include "carrera_protocol.h"
#include "controller_programming.h"
#include "gpio.h"
#include "motor_pwm.h"
#include "nvm_persistence.h"
#include "platform_gpio.h"
#include "platform_motor_pwm.h"
#include "platform_nvm.h"
#include "platform_pwm.h"
#include "pwm_gpio.h"
#include "pwm_time.h"
#include "speed_lookup.h"

namespace {

struct StubState {
    int platform_pwm_gpio_start_calls = 0;
    const PwmGpioConfig *platform_pwm_last_cfg = nullptr;
    bool platform_pwm_return_value = false;

    int platform_motor_init_calls = 0;
    uint32_t platform_motor_last_freq_hz = 0;
    bool platform_motor_init_return_value = false;

    int platform_motor_set_u8_calls = 0;
    uint8_t platform_motor_last_duty = 0;

    int platform_gpio_output_init_calls = 0;
    Gpio platform_gpio_output_last_gpio{};
    bool platform_gpio_output_last_initial_high = false;

    int platform_gpio_set_calls = 0;
    Gpio platform_gpio_set_last_gpio{};
    bool platform_gpio_set_last_high = false;

    int platform_gpio_toggle_calls = 0;
    Gpio platform_gpio_toggle_last_gpio{};
};

StubState g_stub;

struct NvmFlashStub {
    static constexpr uint32_t flashBaseAddress = 0x08000000UL;
    static constexpr uint32_t flashSizeBytes = 16UL * 1024UL;
    static constexpr uint32_t pageSizeBytes = 2UL * 1024UL;
    static constexpr uint32_t nvmPage0Address = flashBaseAddress + flashSizeBytes - (2UL * pageSizeBytes);
    static constexpr uint32_t nvmPage1Address = flashBaseAddress + flashSizeBytes - pageSizeBytes;
    static constexpr uint32_t slotSizeBytes = 8UL;
    static constexpr uint32_t slotsPerPage = pageSizeBytes / slotSizeBytes;
    static constexpr uint32_t totalSlots = slotsPerPage * 2UL;

    uint64_t cells[totalSlots] = {};
    bool failNextProgram = false;
    bool corruptNextProgram = false;
    bool failNextErase = false;
};

NvmFlashStub g_nvm_flash_stub;

bool nvm_slot_index_from_address(uint32_t address, uint32_t *slotIndex)
{
    if (slotIndex == nullptr) {
        return false;
    }

    if ((address < NvmFlashStub::nvmPage0Address)
        || (address >= (NvmFlashStub::nvmPage1Address + NvmFlashStub::pageSizeBytes))
        || ((address % NvmFlashStub::slotSizeBytes) != 0U)) {
        return false;
    }

    *slotIndex = (address - NvmFlashStub::nvmPage0Address) / NvmFlashStub::slotSizeBytes;
    return (*slotIndex < NvmFlashStub::totalSlots);
}

void reset_nvm_flash_stub()
{
    g_nvm_flash_stub = NvmFlashStub{};
    for (uint32_t i = 0U; i < NvmFlashStub::totalSlots; ++i) {
        g_nvm_flash_stub.cells[i] = 0xFFFFFFFFFFFFFFFFULL;
    }
}

void reset_stub()
{
    g_stub = StubState{};
    reset_nvm_flash_stub();
}

CarreraDecodedBlock make_controller_block(uint8_t address, bool lane_change_pressed, uint8_t throttle = 0U)
{
    CarreraDecodedBlock block{};
    block.type = CARRERA_BLOCK_CONTROLLER;
    block.data.controller.address = address;
    block.data.controller.lane_change = lane_change_pressed;
    block.data.controller.throttle = throttle;
    block.data.controller.fuel_mode = false;
    return block;
}

CarreraDecodedBlock make_activity_block(void)
{
    CarreraDecodedBlock block{};
    block.type = CARRERA_BLOCK_ACTIVITY;
    block.data.activity.active_mask = 0U;
    block.data.activity.any_pressed = false;
    return block;
}

void feed_controller_button(
    ControllerProgrammingModule &module,
    uint8_t address,
    bool pressed,
    uint32_t now_ms)
{
    const CarreraDecodedBlock block = make_controller_block(address, pressed, 0U);
    module.on_decoded_block(block, now_ms);
    module.tick(now_ms);
}

void feed_controller_button_with_throttle(
    ControllerProgrammingModule &module,
    uint8_t address,
    bool pressed,
    uint8_t throttle,
    uint32_t now_ms)
{
    const CarreraDecodedBlock block = make_controller_block(address, pressed, throttle);
    module.on_decoded_block(block, now_ms);
    module.tick(now_ms);
}

void enter_programming_mode(
    ControllerProgrammingModule &module,
    uint8_t address)
{
    feed_controller_button(module, address, true, 0U);
    feed_controller_button(module, address, false, 100U);
    feed_controller_button(module, address, true, 200U);
    feed_controller_button(module, address, false, 300U);

    module.tick(400U);
    feed_controller_button(module, address, false, 500U);
}

struct NvmProviderSource {
    uint8_t value = 0U;
    bool dirty = false;
};

bool nvm_provider_is_dirty(void *context)
{
    NvmProviderSource *const source = static_cast<NvmProviderSource *>(context);
    if (source == nullptr) {
        return false;
    }

    if (!source->dirty) {
        return false;
    }

    source->dirty = false;
    return true;
}

uint8_t nvm_provider_read_value(void *context)
{
    NvmProviderSource *const source = static_cast<NvmProviderSource *>(context);
    return (source == nullptr) ? 0U : source->value;
}

void register_all_nvm_providers(
    NvmPersistenceModule *module,
    NvmProviderSource *currentController,
    NvmProviderSource *pendingController,
    NvmProviderSource *programmedSpeed,
    NvmProviderSource *programmedBrake,
    NvmProviderSource *programmedFuel)
{
    ASSERT_NE(module, nullptr);
    module->register_provider(NvmField::CurrentController, nvm_provider_is_dirty, nvm_provider_read_value, currentController);
    module->register_provider(NvmField::PendingController, nvm_provider_is_dirty, nvm_provider_read_value, pendingController);
    module->register_provider(NvmField::ProgrammedSpeed, nvm_provider_is_dirty, nvm_provider_read_value, programmedSpeed);
    module->register_provider(NvmField::ProgrammedBrake, nvm_provider_is_dirty, nvm_provider_read_value, programmedBrake);
    module->register_provider(NvmField::ProgrammedFuel, nvm_provider_is_dirty, nvm_provider_read_value, programmedFuel);
}

}  // namespace

bool platform_pwm_gpio_start(const PwmGpioConfig *config)
{
    g_stub.platform_pwm_gpio_start_calls++;
    g_stub.platform_pwm_last_cfg = config;
    return g_stub.platform_pwm_return_value;
}

bool platform_motor_pwm_init(uint32_t pwm_frequency_hz)
{
    g_stub.platform_motor_init_calls++;
    g_stub.platform_motor_last_freq_hz = pwm_frequency_hz;
    return g_stub.platform_motor_init_return_value;
}

void platform_motor_pwm_set_u8(uint8_t duty)
{
    g_stub.platform_motor_set_u8_calls++;
    g_stub.platform_motor_last_duty = duty;
}

void platform_gpio_output_init(Gpio gpio, bool initial_high)
{
    g_stub.platform_gpio_output_init_calls++;
    g_stub.platform_gpio_output_last_gpio = gpio;
    g_stub.platform_gpio_output_last_initial_high = initial_high;
}

void platform_gpio_set(Gpio gpio, bool high)
{
    g_stub.platform_gpio_set_calls++;
    g_stub.platform_gpio_set_last_gpio = gpio;
    g_stub.platform_gpio_set_last_high = high;
}

void platform_gpio_toggle(Gpio gpio)
{
    g_stub.platform_gpio_toggle_calls++;
    g_stub.platform_gpio_toggle_last_gpio = gpio;
}

uint64_t platform_nvm_flash_read_doubleword(uint32_t address)
{
    uint32_t slotIndex = 0U;
    if (!nvm_slot_index_from_address(address, &slotIndex)) {
        return 0xFFFFFFFFFFFFFFFFULL;
    }
    return g_nvm_flash_stub.cells[slotIndex];
}

bool platform_nvm_flash_program_doubleword(uint32_t address, uint64_t value)
{
    uint32_t slotIndex = 0U;
    if (!nvm_slot_index_from_address(address, &slotIndex)) {
        return false;
    }

    if (g_nvm_flash_stub.failNextProgram) {
        g_nvm_flash_stub.failNextProgram = false;
        return false;
    }

    if (g_nvm_flash_stub.cells[slotIndex] != 0xFFFFFFFFFFFFFFFFULL) {
        return false;
    }

    if (g_nvm_flash_stub.corruptNextProgram) {
        g_nvm_flash_stub.corruptNextProgram = false;
        g_nvm_flash_stub.cells[slotIndex] = value ^ 0x0000000000000001ULL;
        return true;
    }

    g_nvm_flash_stub.cells[slotIndex] = value;
    return true;
}

bool platform_nvm_flash_erase_page(uint32_t pageStartAddress)
{
    if (g_nvm_flash_stub.failNextErase) {
        g_nvm_flash_stub.failNextErase = false;
        return false;
    }

    uint32_t firstSlot = 0U;
    if (pageStartAddress == NvmFlashStub::nvmPage0Address) {
        firstSlot = 0U;
    } else if (pageStartAddress == NvmFlashStub::nvmPage1Address) {
        firstSlot = NvmFlashStub::slotsPerPage;
    } else {
        return false;
    }

    for (uint32_t i = 0U; i < NvmFlashStub::slotsPerPage; ++i) {
        g_nvm_flash_stub.cells[firstSlot + i] = 0xFFFFFFFFFFFFFFFFULL;
    }

    return true;
}

class CoreLibTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        reset_stub();
    }
};

TEST_F(CoreLibTest, PwmTimeFromHzReturnsInputFrequency)
{
    const PwmTime t = pwm_time_from_hz(12345U);
    EXPECT_EQ(t.frequency_hz, 12345U);
}

TEST_F(CoreLibTest, PwmTimeFromMilliHzRoundsToNearestHz)
{
    EXPECT_EQ(pwm_time_from_millihz(1499U).frequency_hz, 1U);
    EXPECT_EQ(pwm_time_from_millihz(1500U).frequency_hz, 2U);
}

TEST_F(CoreLibTest, PwmTimeFromCarProfileReturnsExpectedFrequencies)
{
    EXPECT_EQ(pwm_time_from_car_profile(PWM_CAR1).frequency_hz, 15600U);
    EXPECT_EQ(pwm_time_from_car_profile(PWM_CAR2).frequency_hz, 7810U);
    EXPECT_EQ(pwm_time_from_car_profile(PWM_CAR3).frequency_hz, 5210U);
    EXPECT_EQ(pwm_time_from_car_profile(PWM_CAR4).frequency_hz, 3910U);
    EXPECT_EQ(pwm_time_from_car_profile(PWM_CAR5).frequency_hz, 3120U);
    EXPECT_EQ(pwm_time_from_car_profile(PWM_CAR6).frequency_hz, 2600U);
    EXPECT_EQ(pwm_time_from_car_profile(PWM_GHOSTCAR).frequency_hz, 2230U);
    EXPECT_EQ(pwm_time_from_car_profile(PWM_PACECAR).frequency_hz, 1950U);
}

TEST_F(CoreLibTest, PwmTimeFromCarProfileReturnsZeroForInvalidProfile)
{
    const PwmCarProfile invalid = static_cast<PwmCarProfile>(255);
    EXPECT_EQ(pwm_time_from_car_profile(invalid).frequency_hz, 0U);
}

TEST_F(CoreLibTest, PwmGpioStartRejectsNullConfig)
{
    EXPECT_FALSE(pwm_gpio_start(nullptr));
    EXPECT_EQ(g_stub.platform_pwm_gpio_start_calls, 0);
}

TEST_F(CoreLibTest, PwmGpioStartRejectsInvalidDutyPermille)
{
    PwmGpioConfig cfg{};
    cfg.time = pwm_time_from_hz(1000U);
    cfg.duty_permille = 1001U;

    EXPECT_FALSE(pwm_gpio_start(&cfg));
    EXPECT_EQ(g_stub.platform_pwm_gpio_start_calls, 0);
}

TEST_F(CoreLibTest, PwmGpioStartRejectsZeroFrequency)
{
    PwmGpioConfig cfg{};
    cfg.time = pwm_time_from_hz(0U);
    cfg.duty_permille = 500U;

    EXPECT_FALSE(pwm_gpio_start(&cfg));
    EXPECT_EQ(g_stub.platform_pwm_gpio_start_calls, 0);
}

TEST_F(CoreLibTest, PwmGpioStartCallsPlatformForValidConfig)
{
    PwmGpioConfig cfg{};
    cfg.gpio = {GPIO_PORT_C, 15U};
    cfg.time = pwm_time_from_hz(15600U);
    cfg.duty_permille = 500U;

    g_stub.platform_pwm_return_value = true;

    EXPECT_TRUE(pwm_gpio_start(&cfg));
    EXPECT_EQ(g_stub.platform_pwm_gpio_start_calls, 1);
    EXPECT_EQ(g_stub.platform_pwm_last_cfg, &cfg);
}

TEST_F(CoreLibTest, MotorPwmInitUsesFixedFrequency)
{
    g_stub.platform_motor_init_return_value = true;

    EXPECT_TRUE(motor_pwm_init());
    EXPECT_EQ(g_stub.platform_motor_init_calls, 1);
    EXPECT_EQ(g_stub.platform_motor_last_freq_hz, 30000U);
}

TEST_F(CoreLibTest, MotorPwmSetU8ForwardsDuty)
{
    motor_pwm_set_u8(77U);

    EXPECT_EQ(g_stub.platform_motor_set_u8_calls, 1);
    EXPECT_EQ(g_stub.platform_motor_last_duty, 77U);
}

TEST_F(CoreLibTest, MotorPwmSetPercentScalesAndRounds)
{
    motor_pwm_set_percent(0U);
    EXPECT_EQ(g_stub.platform_motor_last_duty, 0U);

    motor_pwm_set_percent(1U);
    EXPECT_EQ(g_stub.platform_motor_last_duty, 3U);

    motor_pwm_set_percent(50U);
    EXPECT_EQ(g_stub.platform_motor_last_duty, 128U);

    motor_pwm_set_percent(100U);
    EXPECT_EQ(g_stub.platform_motor_last_duty, 255U);
}

TEST_F(CoreLibTest, MotorPwmSetPercentClampsAboveHundred)
{
    motor_pwm_set_percent(255U);

    EXPECT_EQ(g_stub.platform_motor_set_u8_calls, 1);
    EXPECT_EQ(g_stub.platform_motor_last_duty, 255U);
}

TEST_F(CoreLibTest, SpeedLookupMapsThrottleToDuty)
{
    EXPECT_EQ(throttle_to_pwm_duty_u8(0U), 0U);
    EXPECT_EQ(throttle_to_pwm_duty_u8(1U), 17U);
    EXPECT_EQ(throttle_to_pwm_duty_u8(8U), 136U);
    EXPECT_EQ(throttle_to_pwm_duty_u8(15U), 255U);
}

TEST_F(CoreLibTest, SpeedLookupClampsOutOfRangeThrottle)
{
    EXPECT_EQ(throttle_to_pwm_duty_u8(16U), 255U);
    EXPECT_EQ(throttle_to_pwm_duty_u8(255U), 255U);
}

TEST_F(CoreLibTest, GpioOutputInitForwardsArguments)
{
    const Gpio gpio{GPIO_PORT_A, 6U};

    gpio_output_init(gpio, true);

    EXPECT_EQ(g_stub.platform_gpio_output_init_calls, 1);
    EXPECT_EQ(g_stub.platform_gpio_output_last_gpio.port, GPIO_PORT_A);
    EXPECT_EQ(g_stub.platform_gpio_output_last_gpio.pin, 6U);
    EXPECT_TRUE(g_stub.platform_gpio_output_last_initial_high);
}

TEST_F(CoreLibTest, GpioSetForwardsArguments)
{
    const Gpio gpio{GPIO_PORT_A, 0U};

    gpio_set(gpio, false);

    EXPECT_EQ(g_stub.platform_gpio_set_calls, 1);
    EXPECT_EQ(g_stub.platform_gpio_set_last_gpio.port, GPIO_PORT_A);
    EXPECT_EQ(g_stub.platform_gpio_set_last_gpio.pin, 0U);
    EXPECT_FALSE(g_stub.platform_gpio_set_last_high);
}

TEST_F(CoreLibTest, GpioToggleForwardsArguments)
{
    const Gpio gpio{GPIO_PORT_C, 15U};

    gpio_toggle(gpio);

    EXPECT_EQ(g_stub.platform_gpio_toggle_calls, 1);
    EXPECT_EQ(g_stub.platform_gpio_toggle_last_gpio.port, GPIO_PORT_C);
    EXPECT_EQ(g_stub.platform_gpio_toggle_last_gpio.pin, 15U);
}

TEST_F(CoreLibTest, CarreraProtocolDecodesControllerBlock)
{
    CarreraDecodedBlock block{};

    ASSERT_TRUE(carrera_protocol_decode_word(0x0273U, &block));
    EXPECT_EQ(block.type, CARRERA_BLOCK_CONTROLLER);
    EXPECT_EQ(block.data.controller.address, 1U);
    EXPECT_FALSE(block.data.controller.lane_change);
    EXPECT_EQ(block.data.controller.throttle, 9U);
    EXPECT_TRUE(block.data.controller.fuel_mode);
}

TEST_F(CoreLibTest, CarreraProtocolDecodesAutonomousBlock)
{
    CarreraDecodedBlock block{};

    ASSERT_TRUE(carrera_protocol_decode_word(0x03C7U, &block));
    EXPECT_EQ(block.type, CARRERA_BLOCK_AUTONOMOUS);
    EXPECT_FALSE(block.data.autonomous.stopped);
    EXPECT_FALSE(block.data.autonomous.pace_car_in);
    EXPECT_TRUE(block.data.autonomous.pace_car_active);
    EXPECT_TRUE(block.data.autonomous.fuel_mode);
}

TEST_F(CoreLibTest, CarreraProtocolDecodesActivityBlock)
{
    CarreraDecodedBlock block{};

    ASSERT_TRUE(carrera_protocol_decode_word(0x00A5U, &block));
    EXPECT_EQ(block.type, CARRERA_BLOCK_ACTIVITY);
    EXPECT_EQ(block.data.activity.active_mask, 0x12U);
    EXPECT_TRUE(block.data.activity.any_pressed);
}

TEST_F(CoreLibTest, CarreraProtocolDecodesAcknowledgeBlock)
{
    CarreraDecodedBlock block{};

    ASSERT_TRUE(carrera_protocol_decode_word(0x0101U, &block));
    EXPECT_EQ(block.type, CARRERA_BLOCK_ACKNOWLEDGE);
    EXPECT_EQ(block.data.acknowledge.acknowledge_mask, 0x80U);
}

TEST_F(CoreLibTest, CarreraProtocolDecodesCommandBlock)
{
    CarreraDecodedBlock block{};

    ASSERT_TRUE(carrera_protocol_decode_word(0x1A0FU, &block));
    EXPECT_EQ(block.type, CARRERA_BLOCK_COMMAND);
    EXPECT_EQ(block.data.command.command, 16U);
    EXPECT_EQ(block.data.command.address, 7U);
    EXPECT_EQ(block.data.command.value, 5U);

    CarreraCommand command = CARRERA_COMMAND_PROGRAM_SPEED;
    ASSERT_TRUE(carrera_command_block_get_enum(&block.data.command, &command));
    EXPECT_EQ(command, CARRERA_COMMAND_START_LIGHTS);
}

TEST_F(CoreLibTest, CarreraProtocolCommandEnumRoundTripsKnownCommands)
{
    CarreraCommandBlock block{0U, 3U, 9U};

    carrera_command_block_set_enum(&block, CARRERA_COMMAND_PROGRAM_BRAKE);
    EXPECT_EQ(block.command, 1U);

    CarreraCommand command = CARRERA_COMMAND_PROGRAM_SPEED;
    ASSERT_TRUE(carrera_command_block_get_enum(&block, &command));
    EXPECT_EQ(command, CARRERA_COMMAND_PROGRAM_BRAKE);
    EXPECT_EQ(carrera_command_to_u8(CARRERA_COMMAND_PITLANE_MODE), 20U);
}

TEST_F(CoreLibTest, CarreraProtocolCommandEnumRejectsUnknownCommands)
{
    CarreraCommand command = CARRERA_COMMAND_PROGRAM_SPEED;

    EXPECT_FALSE(carrera_command_from_u8(3U, &command));
    EXPECT_FALSE(carrera_command_block_get_enum(nullptr, &command));
    EXPECT_FALSE(carrera_command_from_u8(255U, &command));
}

TEST_F(CoreLibTest, CarreraProtocolRejectsUnknownWord)
{
    CarreraDecodedBlock block{};

    EXPECT_FALSE(carrera_protocol_decode_word(0x5555U, &block));
    EXPECT_EQ(block.type, CARRERA_BLOCK_UNKNOWN);
}

TEST_F(CoreLibTest, ControllerProgrammingEntersProgrammingModeAfterArmAndBusCycle)
{
    ControllerProgrammingModule module;

    enter_programming_mode(module, 3U);

    EXPECT_TRUE(module.is_programming_mode_active());
    EXPECT_FALSE(module.motor_override_active());
    EXPECT_EQ(module.motor_override_duty_u8(), 0U);
    EXPECT_EQ(module.active_controller_address(), 0U);
}

TEST_F(CoreLibTest, ControllerProgrammingArmingFeedbackPulseIsBriefBeforeBusCycle)
{
    ControllerProgrammingModule module;

    feed_controller_button(module, 3U, true, 0U);
    feed_controller_button(module, 3U, false, 100U);
    feed_controller_button(module, 3U, true, 200U);
    feed_controller_button(module, 3U, false, 300U);

    module.tick(320U);
    EXPECT_TRUE(module.has_pending_controller_address());
    EXPECT_EQ(module.pending_controller_address(), 3U);
    EXPECT_TRUE(module.is_arming_feedback_active());

    module.tick(800U);
    EXPECT_FALSE(module.is_arming_feedback_active());
    EXPECT_FALSE(module.is_programming_mode_active());
}

TEST_F(CoreLibTest, ControllerProgrammingIgnoresArmingDoubleTapWhenThrottleIsGreaterThanZero)
{
    ControllerProgrammingModule module;

    feed_controller_button_with_throttle(module, 3U, true, 5U, 0U);
    feed_controller_button_with_throttle(module, 3U, false, 5U, 100U);
    feed_controller_button_with_throttle(module, 3U, true, 5U, 200U);
    feed_controller_button_with_throttle(module, 3U, false, 5U, 300U);

    EXPECT_FALSE(module.has_pending_controller_address());
    EXPECT_FALSE(module.is_arming_feedback_active());
    EXPECT_FALSE(module.is_programming_mode_active());
}

TEST_F(CoreLibTest, ControllerProgrammingLatestArmingControllerOverwritesPreviousPendingController)
{
    ControllerProgrammingModule module;

    feed_controller_button(module, 2U, true, 0U);
    feed_controller_button(module, 2U, false, 100U);
    feed_controller_button(module, 2U, true, 200U);
    feed_controller_button(module, 2U, false, 300U);

    EXPECT_TRUE(module.has_pending_controller_address());
    EXPECT_EQ(module.pending_controller_address(), 2U);

    feed_controller_button(module, 5U, true, 400U);
    feed_controller_button(module, 5U, false, 500U);
    feed_controller_button(module, 5U, true, 600U);
    feed_controller_button(module, 5U, false, 700U);

    EXPECT_TRUE(module.has_pending_controller_address());
    EXPECT_EQ(module.pending_controller_address(), 5U);
}

TEST_F(CoreLibTest, ControllerProgrammingRestoredPendingAddressReopensWindowOnBusActivity)
{
    ControllerProgrammingModule module;
    module.restore_persistent_addresses(1U, true, 6U);

    const CarreraDecodedBlock activity = make_activity_block();
    module.on_decoded_block(activity, 50U);

    EXPECT_TRUE(module.is_programming_mode_active());
    EXPECT_TRUE(module.has_pending_controller_address());
    EXPECT_EQ(module.pending_controller_address(), 6U);
}

TEST_F(CoreLibTest, ControllerProgrammingConfirmsWithSecondDoubleTapAndVibratesMotor)
{
    ControllerProgrammingModule module;

    enter_programming_mode(module, 2U);
    ASSERT_TRUE(module.is_programming_mode_active());

    feed_controller_button(module, 2U, true, 520U);
    feed_controller_button(module, 2U, false, 580U);
    feed_controller_button(module, 2U, true, 650U);
    feed_controller_button(module, 2U, false, 700U);

    EXPECT_FALSE(module.is_programming_mode_active());
    EXPECT_TRUE(module.motor_override_active());
    EXPECT_EQ(module.motor_override_duty_u8(), 77U);
    EXPECT_EQ(module.active_controller_address(), 2U);

    module.tick(901U);
    EXPECT_FALSE(module.motor_override_active());
}

TEST_F(CoreLibTest, ControllerProgrammingRejectsFirstPressHeldLongerThan600Milliseconds)
{
    ControllerProgrammingModule module;

    enter_programming_mode(module, 4U);
    ASSERT_TRUE(module.is_programming_mode_active());

    feed_controller_button(module, 4U, true, 520U);
    feed_controller_button(module, 4U, false, 1201U);
    feed_controller_button(module, 4U, true, 1300U);
    feed_controller_button(module, 4U, false, 1400U);

    EXPECT_TRUE(module.is_programming_mode_active());
    EXPECT_EQ(module.active_controller_address(), 0U);
}

TEST_F(CoreLibTest, ControllerProgrammingRejectsSecondReleaseAfterTwoSeconds)
{
    ControllerProgrammingModule module;

    enter_programming_mode(module, 5U);
    ASSERT_TRUE(module.is_programming_mode_active());

    feed_controller_button(module, 5U, true, 520U);
    feed_controller_button(module, 5U, false, 580U);
    feed_controller_button(module, 5U, true, 2300U);
    feed_controller_button(module, 5U, false, 2601U);

    EXPECT_TRUE(module.is_programming_mode_active());
    EXPECT_EQ(module.active_controller_address(), 0U);
}

TEST_F(CoreLibTest, NvmPersistenceStoresAndRestoresLatestState)
{
    NvmPersistenceModule module;
    const NvmPersistentState defaults = {0U, kNvmNoPendingController, 0U, 0U, 0U};
    module.set_default_state(defaults);
    ASSERT_FALSE(module.initialize());

    NvmProviderSource currentController{3U, true};
    NvmProviderSource pendingController{5U, true};
    NvmProviderSource programmedSpeed{11U, true};
    NvmProviderSource programmedBrake{1U, true};
    NvmProviderSource programmedFuel{7U, true};
    register_all_nvm_providers(
        &module,
        &currentController,
        &pendingController,
        &programmedSpeed,
        &programmedBrake,
        &programmedFuel);

    module.tick(100U, true);

    NvmPersistenceModule reload;
    reload.set_default_state(defaults);
    ASSERT_TRUE(reload.initialize());

    const NvmPersistentState restored = reload.state();
    EXPECT_EQ(restored.current_controller, 3U);
    EXPECT_EQ(restored.pending_controller, 5U);
    EXPECT_EQ(restored.programmed_speed, 11U);
    EXPECT_EQ(restored.programmed_brake, 1U);
    EXPECT_EQ(restored.programmed_fuel, 7U);
}

TEST_F(CoreLibTest, NvmPersistenceRecoversFromTornMirrorWrite)
{
    NvmPersistenceModule module;
    module.set_default_state({0U, kNvmNoPendingController, 0U, 0U, 0U});
    (void)module.initialize();

    NvmProviderSource currentController{2U, true};
    NvmProviderSource pendingController{1U, true};
    NvmProviderSource programmedSpeed{9U, true};
    NvmProviderSource programmedBrake{1U, true};
    NvmProviderSource programmedFuel{4U, true};
    register_all_nvm_providers(
        &module,
        &currentController,
        &pendingController,
        &programmedSpeed,
        &programmedBrake,
        &programmedFuel);
    module.tick(100U, true);

    const uint32_t mirrorSlotAddress = NvmFlashStub::nvmPage0Address + (2U * NvmFlashStub::slotSizeBytes);
    const uint32_t mirrorSlotIndex = (mirrorSlotAddress - NvmFlashStub::nvmPage0Address) / NvmFlashStub::slotSizeBytes;
    g_nvm_flash_stub.cells[mirrorSlotIndex] = 0xFFFFFFFFFFFFFFFFULL;

    NvmPersistenceModule reload;
    reload.set_default_state({0U, kNvmNoPendingController, 0U, 0U, 0U});
    ASSERT_TRUE(reload.initialize());

    const NvmPersistentState restored = reload.state();
    EXPECT_EQ(restored.current_controller, 2U);
    EXPECT_EQ(restored.pending_controller, 1U);
    EXPECT_EQ(restored.programmed_speed, 9U);
    EXPECT_EQ(restored.programmed_brake, 1U);
    EXPECT_EQ(restored.programmed_fuel, 4U);
}

TEST_F(CoreLibTest, NvmPersistenceUsesMirrorWhenPrimaryCorrupted)
{
    NvmPersistenceModule module;
    module.set_default_state({0U, kNvmNoPendingController, 0U, 0U, 0U});
    (void)module.initialize();

    NvmProviderSource currentController{6U, true};
    NvmProviderSource pendingController{4U, true};
    NvmProviderSource programmedSpeed{15U, true};
    NvmProviderSource programmedBrake{0U, true};
    NvmProviderSource programmedFuel{12U, true};
    register_all_nvm_providers(
        &module,
        &currentController,
        &pendingController,
        &programmedSpeed,
        &programmedBrake,
        &programmedFuel);
    module.tick(100U, true);

    const uint32_t primarySlotAddress = NvmFlashStub::nvmPage0Address + (1U * NvmFlashStub::slotSizeBytes);
    const uint32_t primarySlotIndex = (primarySlotAddress - NvmFlashStub::nvmPage0Address) / NvmFlashStub::slotSizeBytes;
    g_nvm_flash_stub.cells[primarySlotIndex] ^= 0x0000000000000100ULL;

    NvmPersistenceModule reload;
    reload.set_default_state({0U, kNvmNoPendingController, 0U, 0U, 0U});
    ASSERT_TRUE(reload.initialize());

    const NvmPersistentState restored = reload.state();
    EXPECT_EQ(restored.current_controller, 6U);
    EXPECT_EQ(restored.pending_controller, 4U);
    EXPECT_EQ(restored.programmed_speed, 15U);
    EXPECT_EQ(restored.programmed_brake, 0U);
    EXPECT_EQ(restored.programmed_fuel, 12U);
}

TEST_F(CoreLibTest, NvmPersistenceTracksEraseCountAcrossPageRollover)
{
    NvmPersistenceModule module;
    module.set_default_state({0U, kNvmNoPendingController, 0U, 0U, 0U});
    (void)module.initialize();

    NvmProviderSource currentController{0U, false};
    NvmProviderSource pendingController{kNvmNoPendingController, false};
    NvmProviderSource programmedSpeed{0U, false};
    NvmProviderSource programmedBrake{0U, false};
    NvmProviderSource programmedFuel{0U, false};
    register_all_nvm_providers(
        &module,
        &currentController,
        &pendingController,
        &programmedSpeed,
        &programmedBrake,
        &programmedFuel);

    uint32_t nowMs = 0U;
    for (uint16_t i = 0U; i < 140U; ++i) {
        nowMs += 100U;
        programmedSpeed.value = static_cast<uint8_t>(i & 0xFFU);
        programmedSpeed.dirty = true;
        module.tick(nowMs, true);
    }

    const uint16_t activeEraseCount = module.active_page_erase_count();
    const uint16_t inactiveEraseCount = module.inactive_page_erase_count();
    EXPECT_TRUE((activeEraseCount > 0U) || (inactiveEraseCount > 0U));

    NvmPersistenceModule reload;
    reload.set_default_state({0U, kNvmNoPendingController, 0U, 0U, 0U});
    ASSERT_TRUE(reload.initialize());
    EXPECT_EQ(reload.active_page_erase_count(), module.active_page_erase_count());
    EXPECT_EQ(reload.inactive_page_erase_count(), module.inactive_page_erase_count());
}

TEST_F(CoreLibTest, NvmPersistenceDetectsBadCellOnReadbackMismatch)
{
    NvmPersistenceModule module;
    module.set_default_state({0U, kNvmNoPendingController, 0U, 0U, 0U});
    (void)module.initialize();

    NvmProviderSource currentController{1U, true};
    NvmProviderSource pendingController{2U, true};
    NvmProviderSource programmedSpeed{3U, true};
    NvmProviderSource programmedBrake{1U, true};
    NvmProviderSource programmedFuel{9U, true};
    register_all_nvm_providers(
        &module,
        &currentController,
        &pendingController,
        &programmedSpeed,
        &programmedBrake,
        &programmedFuel);

    g_nvm_flash_stub.corruptNextProgram = true;
    module.tick(100U, true);

    EXPECT_TRUE(module.last_write_verify_failed());
    EXPECT_GT(module.detected_bad_cell_count(), 0U);
}

TEST_F(CoreLibTest, NvmPersistenceStoresFieldsAsFourBitValues)
{
    NvmPersistenceModule module;
    module.set_default_state({0U, kNvmNoPendingController, 0U, 0U, 0U});
    (void)module.initialize();

    NvmProviderSource currentController{0x1FU, true};
    NvmProviderSource pendingController{0x2AU, true};
    NvmProviderSource programmedSpeed{0x3CU, true};
    NvmProviderSource programmedBrake{0x4DU, true};
    NvmProviderSource programmedFuel{0x5EU, true};
    register_all_nvm_providers(
        &module,
        &currentController,
        &pendingController,
        &programmedSpeed,
        &programmedBrake,
        &programmedFuel);

    module.tick(100U, true);

    NvmPersistenceModule reload;
    reload.set_default_state({0U, kNvmNoPendingController, 0U, 0U, 0U});
    ASSERT_TRUE(reload.initialize());

    const NvmPersistentState restored = reload.state();
    EXPECT_EQ(restored.current_controller, 15U);
    EXPECT_EQ(restored.pending_controller, 10U);
    EXPECT_EQ(restored.programmed_speed, 12U);
    EXPECT_EQ(restored.programmed_brake, 13U);
    EXPECT_EQ(restored.programmed_fuel, 14U);
}

TEST_F(CoreLibTest, NvmPersistenceDefaultStateKeepsNoPendingControllerSentinel)
{
    NvmPersistenceModule module;
    const NvmPersistentState defaults = {0U, kNvmNoPendingController, 0U, 0U, 0U};
    module.set_default_state(defaults);

    ASSERT_FALSE(module.initialize());

    const NvmPersistentState restored = module.state();
    EXPECT_EQ(restored.pending_controller, kNvmNoPendingController);
}
