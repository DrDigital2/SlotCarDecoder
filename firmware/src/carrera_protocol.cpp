#include "carrera_protocol.h"

class CarreraProtocolDecoder final {
public:
    static bool decode_word(uint16_t rawWord, CarreraDecodedBlock *decoded)
    {
        if (decoded == nullptr) {
            return false;
        }

        decoded->raw_word = rawWord;
        decoded->type = CARRERA_BLOCK_UNKNOWN;

        if (is_command(rawWord)) {
            decoded->type = CARRERA_BLOCK_COMMAND;
            decoded->data.command.command = static_cast<uint8_t>(((rawWord & bit7Mask) >> 7U)
                                                                | ((rawWord & bit6Mask) >> 5U)
                                                                | ((rawWord & bit5Mask) >> 3U)
                                                                | ((rawWord & bit4Mask) >> 1U)
                                                                | ((rawWord & bit3Mask) << 1U));
            decoded->data.command.address = static_cast<uint8_t>(((rawWord & bit0Mask) << 2U)
                                                                | (rawWord & bit1Mask)
                                                                | ((rawWord & bit2Mask) >> 2U));
            decoded->data.command.value = static_cast<uint8_t>(((rawWord & bit11Mask) >> 11U)
                                                              | ((rawWord & bit10Mask) >> 9U)
                                                              | ((rawWord & bit9Mask) >> 7U)
                                                              | ((rawWord & bit8Mask) >> 5U));
            return true;
        }

        if (is_controller(rawWord)) {
            decoded->type = CARRERA_BLOCK_CONTROLLER;
            decoded->data.controller.address = static_cast<uint8_t>((rawWord >> 6U) & 0x07U);
            decoded->data.controller.lane_change = (rawWord & 0x0020U) == 0U;
            decoded->data.controller.throttle = static_cast<uint8_t>((rawWord >> 1U) & 0x0FU);
            decoded->data.controller.fuel_mode = (rawWord & 0x0001U) != 0U;
            return true;
        }

        if (is_autonomous(rawWord)) {
            decoded->type = CARRERA_BLOCK_AUTONOMOUS;
            decoded->data.autonomous.stopped = (rawWord & 0x0020U) != 0U;
            decoded->data.autonomous.pace_car_in = (rawWord & 0x0004U) == 0U;
            decoded->data.autonomous.pace_car_active = (rawWord & 0x0002U) != 0U;
            decoded->data.autonomous.fuel_mode = (rawWord & 0x0001U) != 0U;
            return true;
        }

        if (is_activity(rawWord)) {
            decoded->type = CARRERA_BLOCK_ACTIVITY;
            decoded->data.activity.active_mask = static_cast<uint8_t>(
                reverse_bits_8(static_cast<uint8_t>(rawWord >> 1U)) >> 2U);
            decoded->data.activity.any_pressed = (rawWord & 0x0001U) != 0U;
            return true;
        }

        if (is_acknowledge(rawWord)) {
            decoded->type = CARRERA_BLOCK_ACKNOWLEDGE;
            decoded->data.acknowledge.acknowledge_mask = reverse_bits_8(static_cast<uint8_t>(rawWord));
            return true;
        }

        return false;
    }

private:
    static constexpr uint16_t bit0Mask = 0x0001U;
    static constexpr uint16_t bit1Mask = 0x0002U;
    static constexpr uint16_t bit2Mask = 0x0004U;
    static constexpr uint16_t bit3Mask = 0x0008U;
    static constexpr uint16_t bit4Mask = 0x0010U;
    static constexpr uint16_t bit5Mask = 0x0020U;
    static constexpr uint16_t bit6Mask = 0x0040U;
    static constexpr uint16_t bit7Mask = 0x0080U;
    static constexpr uint16_t bit8Mask = 0x0100U;
    static constexpr uint16_t bit9Mask = 0x0200U;
    static constexpr uint16_t bit10Mask = 0x0400U;
    static constexpr uint16_t bit11Mask = 0x0800U;

    static constexpr uint16_t controllerFormatMask = static_cast<uint16_t>(~0x01FFU);
    static constexpr uint16_t controllerFormatValue = 0x0200U;
    static constexpr uint16_t autonomousFormatMask = static_cast<uint16_t>(~0x003FU);
    static constexpr uint16_t autonomousFormatValue = 0x03C0U;
    static constexpr uint16_t activityFormatMask = static_cast<uint16_t>(~0x007FU);
    static constexpr uint16_t activityFormatValue = 0x0080U;
    static constexpr uint16_t acknowledgeFormatMask = static_cast<uint16_t>(~0x00FFU);
    static constexpr uint16_t acknowledgeFormatValue = 0x0100U;
    static constexpr uint16_t commandFormatMask = static_cast<uint16_t>(~0x0FFFU);
    static constexpr uint16_t commandFormatValue = 0x1000U;

    static uint8_t reverse_bits_8(uint8_t data)
    {
        data = static_cast<uint8_t>(((data & 0x55U) << 1U) | ((data >> 1U) & 0x55U));
        data = static_cast<uint8_t>(((data & 0x33U) << 2U) | ((data >> 2U) & 0x33U));
        data = static_cast<uint8_t>(((data & 0xF0U) >> 4U) | ((data & 0x0FU) << 4U));
        return data;
    }

    static bool is_controller(uint16_t rawWord)
    {
        return ((rawWord & controllerFormatMask) == controllerFormatValue)
            && ((rawWord & autonomousFormatMask) != autonomousFormatValue);
    }

    static bool is_autonomous(uint16_t rawWord)
    {
        return (rawWord & autonomousFormatMask) == autonomousFormatValue;
    }

    static bool is_activity(uint16_t rawWord)
    {
        return (rawWord & activityFormatMask) == activityFormatValue;
    }

    static bool is_acknowledge(uint16_t rawWord)
    {
        return (rawWord & acknowledgeFormatMask) == acknowledgeFormatValue;
    }

    static bool is_command(uint16_t rawWord)
    {
        return (rawWord & commandFormatMask) == commandFormatValue;
    }
};

bool carrera_protocol_decode_word(uint16_t raw_word, CarreraDecodedBlock *decoded)
{
    return CarreraProtocolDecoder::decode_word(raw_word, decoded);
}

bool carrera_command_from_u8(uint8_t raw_command, CarreraCommand *command)
{
    if (command == nullptr) {
        return false;
    }

    switch (raw_command) {
    case CARRERA_COMMAND_PROGRAM_SPEED:
    case CARRERA_COMMAND_PROGRAM_BRAKE:
    case CARRERA_COMMAND_PROGRAM_FUEL:
    case CARRERA_COMMAND_RACE_STATUS:
    case CARRERA_COMMAND_FUELING_MODE:
    case CARRERA_COMMAND_POSITION:
    case CARRERA_COMMAND_RACE_FINISHED:
    case CARRERA_COMMAND_LAP_COMPLETED_BEST:
    case CARRERA_COMMAND_LAP_COMPLETED:
    case CARRERA_COMMAND_FUEL_LEVEL:
    case CARRERA_COMMAND_FALSE_START:
    case CARRERA_COMMAND_START_LIGHTS:
    case CARRERA_COMMAND_LEADER_LAP_HIGH:
    case CARRERA_COMMAND_LEADER_LAP_LOW:
    case CARRERA_COMMAND_RESET:
    case CARRERA_COMMAND_PITLANE_MODE:
    case CARRERA_COMMAND_PERFORMANCE_MODE:
        *command = static_cast<CarreraCommand>(raw_command);
        return true;
    default:
        return false;
    }
}

uint8_t carrera_command_to_u8(CarreraCommand command)
{
    return static_cast<uint8_t>(command);
}

bool carrera_command_block_get_enum(const CarreraCommandBlock *block, CarreraCommand *command)
{
    if (block == nullptr) {
        return false;
    }

    return carrera_command_from_u8(block->command, command);
}

void carrera_command_block_set_enum(CarreraCommandBlock *block, CarreraCommand command)
{
    if (block == nullptr) {
        return;
    }

    block->command = carrera_command_to_u8(command);
}
