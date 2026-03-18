#ifndef CARRERA_PROTOCOL_H
#define CARRERA_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    CARRERA_BLOCK_UNKNOWN = 0,
    CARRERA_BLOCK_CONTROLLER,
    CARRERA_BLOCK_AUTONOMOUS,
    CARRERA_BLOCK_ACTIVITY,
    CARRERA_BLOCK_ACKNOWLEDGE,
    CARRERA_BLOCK_COMMAND
} CarreraBlockType;

typedef struct {
    uint8_t address;
    bool lane_change;
    uint8_t throttle;
    bool fuel_mode;
} CarreraControllerBlock;

typedef struct {
    bool stopped;
    bool pace_car_in;
    bool pace_car_active;
    bool fuel_mode;
} CarreraAutonomousBlock;

typedef struct {
    uint8_t active_mask;
    bool any_pressed;
} CarreraActivityBlock;

typedef struct {
    uint8_t acknowledge_mask;
} CarreraAcknowledgeBlock;

typedef enum {
    CARRERA_COMMAND_PROGRAM_SPEED = 0,
    CARRERA_COMMAND_PROGRAM_BRAKE = 1,
    CARRERA_COMMAND_PROGRAM_FUEL = 2,
    CARRERA_COMMAND_RACE_STATUS = 4,
    CARRERA_COMMAND_FUELING_MODE = 5,
    CARRERA_COMMAND_POSITION = 6,
    CARRERA_COMMAND_RACE_FINISHED = 7,
    CARRERA_COMMAND_LAP_COMPLETED_BEST = 8,
    CARRERA_COMMAND_LAP_COMPLETED = 9,
    CARRERA_COMMAND_FUEL_LEVEL = 10,
    CARRERA_COMMAND_FALSE_START = 11,
    CARRERA_COMMAND_START_LIGHTS = 16,
    CARRERA_COMMAND_LEADER_LAP_HIGH = 17,
    CARRERA_COMMAND_LEADER_LAP_LOW = 18,
    CARRERA_COMMAND_RESET = 19,
    CARRERA_COMMAND_PITLANE_MODE = 20,
    CARRERA_COMMAND_PERFORMANCE_MODE = 21,
} CarreraCommand;

typedef struct {
    /*
     * Carrera command block:
     * - command = Befehl
     * - address = Regler
     * - value = Wert
     *
     * Known commands:
     *  0  value 0..15, address 0..5: program speed
     *  1  value 0..15, address 0..5: program brake
     *  2  value 0..15, address 0..5: program tank size
     *  4  address 0..5: race status / blink / tank level
     *  5  value 0..1, address 0..7: leave or enter fueling-possible mode
     *  6  value 1..8, address 0..7: transfer position; value 9, address 0 resets positions/laps
     *  7  value 1, address 0..7: race finished
     *  8  value 1, address 0..7: lap with best time
     *  9  value 1, address 0..7: lap without best time
     * 10  address 0..5: fuel level; special 15/0 disables DD fuel display; 15/4 resets first prog word
     * 11  value 1, address 0..5: false start
     * 16  value 0..5, address 7: CU/start light LEDs
     * 17  value 0..15, address 7: leader lap high nibble
     * 18  value 0..15, address 7: leader lap low nibble
     * 19  value 0, address 7: reset
     * 20  value 1..4, address 7: pitlane/checklane target mode; value 15 resets/tests adapter presence
     * 21  value 0..1, address 7: performance measurement mode off/on
     */
    uint8_t command;
    uint8_t address;
    uint8_t value;
} CarreraCommandBlock;

typedef struct {
    uint16_t raw_word;
    uint8_t slot_index;
    uint16_t timestamp_us_16;
    CarreraBlockType type;
    union {
        CarreraControllerBlock controller;
        CarreraAutonomousBlock autonomous;
        CarreraActivityBlock activity;
        CarreraAcknowledgeBlock acknowledge;
        CarreraCommandBlock command;
    } data;
} CarreraDecodedBlock;

bool carrera_protocol_decode_word(uint16_t raw_word, CarreraDecodedBlock *decoded);

bool carrera_command_from_u8(uint8_t raw_command, CarreraCommand *command);
uint8_t carrera_command_to_u8(CarreraCommand command);
bool carrera_command_block_get_enum(const CarreraCommandBlock *block, CarreraCommand *command);
void carrera_command_block_set_enum(CarreraCommandBlock *block, CarreraCommand command);

#endif
