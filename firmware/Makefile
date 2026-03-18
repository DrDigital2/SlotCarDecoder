TARGET := blink_pa0_pa6
BUILD_DIR := build

CC := arm-none-eabi-gcc
CXX := arm-none-eabi-g++
OBJCOPY := arm-none-eabi-objcopy
SIZE := arm-none-eabi-size

CPU_FLAGS := -mcpu=cortex-m0plus -mthumb
OPT_FLAGS := -O3 -DNDEBUG
LTO_FLAGS := -flto
COMMON_FLAGS := $(CPU_FLAGS) -Wall -Wextra -Wpedantic -Wshadow -Wundef -Wcast-align -Wwrite-strings -Wuninitialized -Wmaybe-uninitialized -Wconversion -Wsign-conversion $(OPT_FLAGS) $(LTO_FLAGS) -ffreestanding -fno-builtin -Iinclude
CFLAGS := $(COMMON_FLAGS) -std=c11 -Wstrict-prototypes -Wmissing-prototypes
CXXFLAGS := $(COMMON_FLAGS) -std=c++17 -fno-exceptions -fno-rtti -fno-threadsafe-statics -fno-use-cxa-atexit
LDFLAGS := $(CPU_FLAGS) $(LTO_FLAGS) -nostdlib -Wl,--gc-sections -Wl,--undefined=memcpy -Wl,--undefined=memset -Wl,--undefined=memmove -T linker/stm32c011f4u6.ld -lgcc

SRCS_C := \
	src/startup_stm32c011f4u6.c \
	src/libc_shim.c
SRCS_CPP := \
	src/main.cpp \
	src/gpio.cpp \
	src/pwm_time.cpp \
	src/pwm_gpio.cpp \
	src/motor_pwm.cpp \
	src/controller_programming.cpp \
	src/nvm_persistence.cpp \
	src/carrera_protocol.cpp \
	src/carrera_rx.cpp \
	src/platform/stm32c0/platform_gpio_stm32c0.cpp \
	src/platform/stm32c0/platform_stm32c0.cpp \
	src/platform/stm32c0/platform_pwm_stm32c0.cpp \
	src/platform/stm32c0/platform_motor_pwm_stm32c0.cpp \
	src/platform/stm32c0/platform_nvm_stm32c0.cpp

OBJS := $(patsubst src/%.c,$(BUILD_DIR)/%.o,$(SRCS_C)) \
	$(patsubst src/%.cpp,$(BUILD_DIR)/%.o,$(SRCS_CPP))
ELF := $(BUILD_DIR)/$(TARGET).elf
BIN := $(BUILD_DIR)/$(TARGET).bin
HEX := $(BUILD_DIR)/$(TARGET).hex

.PHONY: all clean size test-host test-host-run

TEST_BUILD_DIR := build-host-tests

all: $(ELF) $(BIN) $(HEX) size

$(BUILD_DIR)/%.o: src/%.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD_DIR)/%.o: src/%.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(ELF): $(OBJS)
	$(CXX) $(OBJS) $(LDFLAGS) -o $@

$(BIN): $(ELF)
	$(OBJCOPY) -O binary $< $@

$(HEX): $(ELF)
	$(OBJCOPY) -O ihex $< $@

size: $(ELF)
	$(SIZE) $<

clean:
	rm -rf $(BUILD_DIR)

test-host:
	cmake -S tests -B $(TEST_BUILD_DIR) -DCMAKE_BUILD_TYPE=RelWithDebInfo
	cmake --build $(TEST_BUILD_DIR)

test-host-run:
	ctest --test-dir $(TEST_BUILD_DIR) --output-on-failure
