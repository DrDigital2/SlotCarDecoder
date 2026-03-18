# STM32C011 Timer/PWM + GPIO Libraries

This project is implemented and tested as C++ modules.

Core control libraries:

- `gpio` library: binary output control only (init/set/toggle)
- `pwm_gpio` library: generic timer-driven PWM output on selected pins
- `motor_pwm` library: dedicated brushed-DC motor PWM on `PA5`

Both PWM paths run in hardware after setup (no CPU toggling loop needed).

## Demo Behavior

`src/main.cpp` configures:

- `PC15` as the IR LED using hardware PWM (`CAR1 = 15.6 kHz`, `50%` duty cycle)
- `PA5` as motor PWM using hardware timer output (`30 kHz`)
- `PA0` as backlight (GPIO toggle)
- `PA6` as front light indicator
- `PC14` as Carrera Manchester input (interrupt-driven decode)

Runtime behavior:

- selected controller throttle (`0..15`) is mapped to motor duty (`0..255`)
- front light reflects lane-change button state from the selected controller
- backlight toggles every `200 ms` as heartbeat
- programming mode flashes the backlight LED, stops motor output, and requires a confirmation double-tap
- selected controller/speed/brake state is persisted in redundant flash records

## Motor PWM Module

Public API (`include/motor_pwm.h`):

- `motor_pwm_init()`
- `motor_pwm_set_u8(uint8_t duty)` where `duty` is `0..255`
- `motor_pwm_set_percent(uint8_t duty_percent)` where `duty_percent` is `0..100`

This module is independent from the existing `gpio` and `pwm_gpio` libraries.

## Object-Oriented Module Structure

The runtime behavior is unchanged, but each module now has a dedicated class:

- `GpioModule` (`src/gpio.cpp`)
- `PwmTimeModule` (`src/pwm_time.cpp`)
- `PwmGpioModule` (`src/pwm_gpio.cpp`)
- `MotorPwmModule` (`src/motor_pwm.cpp`)
- `CarreraProtocolDecoder` (`src/carrera_protocol.cpp`)
- `CarreraRxModule` (`src/carrera_rx.cpp`)
- `ControllerProgrammingModule` (`src/controller_programming.cpp`)
- `NvmPersistenceModule` (`src/nvm_persistence.cpp`)
- `PlatformGpioStm32c0` (`src/platform/stm32c0/platform_gpio_stm32c0.cpp`)
- `PlatformPwmStm32c0` (`src/platform/stm32c0/platform_pwm_stm32c0.cpp`)
- `PlatformMotorPwmStm32c0` (`src/platform/stm32c0/platform_motor_pwm_stm32c0.cpp`)
- `PlatformStm32c0` (`src/platform/stm32c0/platform_stm32c0.cpp`)

App-facing APIs are used directly from C++ application code and C++ tests.

## Car Frequency Profiles

`include/pwm_time.h` provides built-in profiles:

- `CAR1`: `15.6 kHz`
- `CAR2`: `7.81 kHz`
- `CAR3`: `5.21 kHz`
- `CAR4`: `3.91 kHz`
- `CAR5`: `3.12 kHz`
- `CAR6`: `2.60 kHz`
- `GHOSTCAR`: `2.23 kHz`
- `PACECAR`: `1.95 kHz`

## Build

```sh
make -C firmware
```

Outputs are generated in `firmware/build/`.

VS Code task: `stm32c0: build blink_pa0`

## Host Unit Tests (GoogleTest)

The software layer can be unit tested on the host with GoogleTest while
platform backends are stubbed.

Project workflow rule: if something must be compiled or executed, keep a
matching entry in `.vscode/tasks.json`.

```sh
make -C firmware test-host
```

This command only configures and compiles the host unit tests.

Run tests manually when needed:

```sh
make -C firmware test-host-run
```

Equivalent step-by-step commands:

```sh
cmake -S firmware/tests -B firmware/build-host-tests
cmake --build firmware/build-host-tests
```

VS Code tasks:

- `host-test: compile all unit tests`

Testing sidebar (C++ TestMate):

- Build first with the task above.
- Then run tests from the VS Code Testing view (no auto-run on compile).

This builds and runs tests from `firmware/tests/` against:

- time/profile conversion logic (`pwm_time`)
- input validation (`pwm_gpio_start`)
- duty scaling/clamping (`motor_pwm_set_percent`)
- API-to-platform forwarding (`gpio`, `motor_pwm`, `pwm_gpio`)
- Carrera packet field decoding (`carrera_protocol`)
- controller reprogramming state machine timing and confirmation flow
- NVM persistence redundancy, corruption recovery, and erase-count tracking

## NVM Persistence (Flash Journal v2)

State persisted (4 bytes):

- `current_controller`
- `pending_controller`
- `programmed_speed`
- `programmed_brake`
- `programmed_fuel`

Storage and robustness:

- backend: internal flash (`STM32C011`, one bank)
- reserved region: last 2 flash pages (`2 KB + 2 KB`) using ping-pong rotation
- page header in first cell stores: magic/version, epoch, and per-page `erase_count`
- append-only data records, written as redundant record pairs (`primary` + `mirror`)
- each record contains magic, changed mask, sequence, payload, CRC
- torn/corrupt records are detected by magic/CRC and ignored during recovery
- program operation includes immediate readback verify
- verify failures increment bad-cell diagnostics and trigger early rollover when threshold is reached

Write model:

- callback-based providers (`is_dirty` + `read_value`)
- no queued event log; changes are coalesced to latest values
- periodic flush interval: `100 ms`
- erase/rollover only when `safeToErase` is true in main loop

## Controller Reprogramming Flow

Implemented in `ControllerProgrammingModule` and integrated in `main.cpp`.

1. During normal drive operation, each controller lane-change button is monitored.
2. A valid double-tap sequence (`press -> release -> press -> release`) arms reprogramming for that controller address.
   - immediate pre-lift feedback: backlight LED turns on briefly (`120 ms`) to acknowledge arming was detected
3. The car waits for a bus power cycle (bus signal disappears, then returns).
4. After bus signal returns, programming mode opens for `4 seconds`.
5. In programming mode:
   - motor output is forced to `0` regardless of throttle input
   - backlight LED flashes
   - only the previously armed controller address is accepted
6. A second valid double-tap from that same controller confirms programming.
7. Confirmation feedback: motor vibrates for `200 ms` at `30%` duty (`77/255`).

Double-tap timing guards:

- first press must be released within `600 ms`
- second press must be released within `2000 ms` from the first press

Persistence behavior:

- the selected controller and pending controller address are persisted in flash
- persistent programmed values (`programmed_speed`, `programmed_brake`, `programmed_fuel`) are stored in NVM

## Carrera RX Decoder (PC14)

New module: interrupt-driven Carrera Manchester receiver on `PC14`:

- input pin: `PC14` (EXTI line 14, both edges)
- timestamp source: `TIM14` running at `1 MHz` (1 us ticks)
- decoding context: edge ISR reconstructs raw CU words, callback is called in
  main-context via `carrera_rx_process()`
- configurable noise filter: `noise_filter_min_us` rejects short edge gaps
  before Manchester decode

Timing defaults (`CarreraRxConfig`):

- half-bit window: `80..127 us`
- sync gap start-of-block threshold: `> 6000 us`
- noise filter minimum edge distance: `30 us`

Access decoded data:

- raw word (`raw_word`)
- slot position in CU cycle (`slot_index`)
- type (`CONTROLLER`, `AUTONOMOUS`, `ACTIVITY`, `ACKNOWLEDGE`, `COMMAND`)
- decoded fields in typed structs

Main integration:

- configure/start receiver with `carrera_rx_start(...)`
- call `carrera_rx_process()` in main loop
- provide callback near `main` to consume each newly decoded block

### Decode Path (GPIO to Main)

Signal flow in this firmware:

1. `PC14` is configured as an input with optional pull and is attached to EXTI line 14 for both edges.
2. `TIM14` runs at `1 MHz`, providing microsecond timestamps for each edge.
3. The EXTI ISR (`EXTI4_15_IRQHandler`) reads edge polarity and forwards timing to the Manchester state machine.
4. `rx_on_logical_edge()` applies the noise filter, maintains symbol timing, and updates the Manchester buffer.
5. When a complete word is recognized, it is queued along with its slot index and timestamp.
6. `carrera_rx_process()` runs in the main loop, drains the queue, decodes the raw word into typed fields, and invokes the user callback.
7. The application (`main.cpp`) consumes decoded data (`throttle`, `lane_change`) to drive PWM and GPIO outputs.

Decoder internals now use explicit English naming:

- `slotIndex` for block/slot position tracking
- `reconstructedWord` for the Manchester reconstruction word buffer

### Decoded Block Structs

`carrera_protocol.h` provides:

- `CarreraControllerBlock`: `address`, `lane_change`, `throttle`, `fuel_mode`
- `CarreraAutonomousBlock`: `stopped`, `pace_car_in`, `pace_car_active`, `fuel_mode`
- `CarreraActivityBlock`: `active_mask`, `any_pressed`
- `CarreraAcknowledgeBlock`: `acknowledge_mask`
- `CarreraCommandBlock`: `command` (`Befehl`), `address` (`Regler`), `value` (`Wert`)
- Optional typed command helpers:
  `carrera_command_from_u8()`, `carrera_command_to_u8()`,
  `carrera_command_block_get_enum()`, `carrera_command_block_set_enum()`

## Clock Calibration

The STM32C0 backend uses a calibrated platform clock constant in
`include/platform_clock.h`, derived from your measurement that output
frequency was `4x` too low when assuming `48 MHz`.

## File Layout

- App: `src/main.cpp`
- Binary GPIO API: `include/gpio.h`, `src/gpio.cpp`
- Generic PWM time abstraction: `include/pwm_time.h`, `src/pwm_time.cpp`
- Generic PWM GPIO API: `include/pwm_gpio.h`, `src/pwm_gpio.cpp`
- Motor PWM API: `include/motor_pwm.h`, `src/motor_pwm.cpp`
- Controller reprogramming state machine: `include/controller_programming.h`, `src/controller_programming.cpp`
- NVM persistence state machine/journal: `include/nvm_persistence.h`, `src/nvm_persistence.cpp`
- Carrera protocol decode: `include/carrera_protocol.h`, `src/carrera_protocol.cpp`
- Carrera RX ISR/queue/callback bridge: `include/carrera_rx.h`, `src/carrera_rx.cpp`
- Platform interfaces: `include/platform*.h`
- STM32C0 backend: `src/platform/stm32c0/*.cpp`
- Platform flash NVM backend: `include/platform_nvm.h`, `src/platform/stm32c0/platform_nvm_stm32c0.cpp`
- Minimal freestanding libc shim (`memset`/`memcpy`/`memmove`): `src/libc_shim.c`

## Supported PWM Pin Mappings (current backend)

- Generic PWM: `PA0 -> TIM1_CH1 (AF5)`, `PC15 -> TIM3_CH3 (AF3)`
- Motor PWM: `PA5 -> TIM1_CH1 (AF2)`

## Carrera Protocol References

- http://www.wasserstoffe.de/carrera-hacks/protocol-decode/index.html
- http://www.wasserstoffe.de/carrera-hacks/manchester-decode/index.html
- http://www.wasserstoffe.de/carrera-hacks/manchester-encode/index.html
- http://slotbaer.de/carrera-digital-124-132/9-cu-daten-protokoll.html
- http://slotbaer.de/carrera-digital-124-132/12-d132-d124-daten-protokoll.html
- http://slotbaer.de/carrera-digital-124-132.html
- https://github.com/tkem/CarreraDigitalControlUnit

If you target another STM32 part later, keep app-level code unchanged and add another backend implementation under `src/platform/<family>/`.

## Suggested Next Improvements

The current decode and control behavior should stay as-is. Incremental
improvements that keep that behavior:

- Add host tests for `CarreraRxModule` queue overflow behavior and sync-gap reset.
- Add compile-time static assertions for pin-map/channel consistency.
- Split register constants into a dedicated MCU register map header per peripheral.
