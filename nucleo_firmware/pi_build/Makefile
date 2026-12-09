SRC ?= $(abspath $(dir $(lastword $(MAKEFILE_LIST)))/../camera_centroid_receiver)
BUILD ?= build
CPU = -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
DEFS = -DUSE_HAL_DRIVER -DSTM32L432xx
INC = -I$(SRC)/Core/Inc -I$(SRC)/Drivers/STM32L4xx_HAL_Driver/Inc -I$(SRC)/Drivers/STM32L4xx_HAL_Driver/Inc/Legacy \
      -I$(SRC)/Drivers/CMSIS/Device/ST/STM32L4xx/Include -I$(SRC)/Drivers/CMSIS/Include
COMMON = $(CPU) $(DEFS) $(INC) -O2 -ffunction-sections -fdata-sections -Wall
CFLAGS = $(COMMON) -std=gnu11
CXXFLAGS = $(COMMON) -std=gnu++17 -fno-exceptions -fno-rtti -fno-use-cxa-atexit
LDFLAGS = $(CPU) -T$(SRC)/STM32L432KCUX_FLASH.ld --specs=nano.specs --specs=nosys.specs -Wl,--gc-sections -Wl,-Map=$(BUILD)/fw.map -u _printf_float
CSRC = $(wildcard $(SRC)/Core/Src/*.c) $(wildcard $(SRC)/Drivers/STM32L4xx_HAL_Driver/Src/*.c)
CXXSRC = $(wildcard $(SRC)/Core/Src/*.cpp)
ASRC = $(wildcard $(SRC)/Core/Startup/*.s)
OBJ = $(patsubst $(SRC)/%,$(BUILD)/%,$(CSRC:.c=.o) $(CXXSRC:.cpp=.o) $(ASRC:.s=.o))
all: $(BUILD)/fw.bin
$(BUILD)/%.o: $(SRC)/%.c ; @mkdir -p $(dir $@); arm-none-eabi-gcc $(CFLAGS) -c $< -o $@
$(BUILD)/%.o: $(SRC)/%.cpp ; @mkdir -p $(dir $@); arm-none-eabi-g++ $(CXXFLAGS) -c $< -o $@
$(BUILD)/%.o: $(SRC)/%.s ; @mkdir -p $(dir $@); arm-none-eabi-gcc $(CPU) -x assembler-with-cpp -c $< -o $@
$(BUILD)/fw.elf: $(OBJ) ; arm-none-eabi-g++ $(LDFLAGS) $^ -o $@ -lm; arm-none-eabi-size $@
$(BUILD)/fw.bin: $(BUILD)/fw.elf ; arm-none-eabi-objcopy -O binary $< $@
clean: ; rm -rf $(BUILD)

# Flash ONE board by ST-Link serial, then clear the STM32L4 FLASH_SR.PEMPTY
# flag and reset. Without the PEMPTY clear the chip can boot into the ROM
# bootloader after an SWD flash (it did on 2026-12-08): PA12 amp-enable and
# the DAC pins then float and the actuator flails. UNPLUG THE ACTUATOR (or
# kill amp power) before flashing, plug it back only after a heartbeat shows
# amp=0. T board = 066FFF515152827187153930.
SERIAL ?=
flash: $(BUILD)/fw.bin
	@test -n "$(SERIAL)" || (echo "usage: make flash SERIAL=<st-link serial>  (st-info --probe)"; exit 1)
	st-flash --serial $(SERIAL) read $(BUILD)/backup_$(SERIAL).bin 0x08000000 0x40000
	st-flash --serial $(SERIAL) write $(BUILD)/fw.bin 0x08000000
	openocd -f interface/stlink.cfg -c "adapter serial $(SERIAL)" -f target/stm32l4x.cfg \
	  -c init -c "reset halt" -c "mww 0x40022008 0x45670123" -c "mww 0x40022008 0xCDEF89AB" -c "mww 0x40022010 0x00020000" -c "mdw 0x40022010 1" -c "reset run" -c shutdown
.PHONY: all clean flash
