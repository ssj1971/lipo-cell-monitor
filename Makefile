TARGET    ?= battery_system_final
BUILD_DIR ?= build

PREFIX  ?= arm-none-eabi-
CC       = $(PREFIX)gcc
OBJCOPY  = $(PREFIX)objcopy
SIZE     = $(PREFIX)size

# Override with your STM32CubeF4 CMSIS paths, e.g.:
# make CMSIS_CORE=/path/to/CMSIS/Include CMSIS_DEV=/path/to/Device/ST/STM32F4xx/Include
CMSIS_CORE ?= ../STM32Cube_FW_F4/Drivers/CMSIS/Include
CMSIS_DEV  ?= ../STM32Cube_FW_F4/Drivers/CMSIS/Device/ST/STM32F4xx/Include

MCU_FLAGS = -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
CFLAGS    = $(MCU_FLAGS) -O2 -Wall -fdata-sections -ffunction-sections -DSTM32F411xE -I"$(CMSIS_CORE)" -I"$(CMSIS_DEV)"
ASFLAGS   = $(MCU_FLAGS)
LDFLAGS   = $(MCU_FLAGS) -TSTM32F411CEUX_FLASH.ld -specs=nano.specs -specs=nosys.specs -Wl,--gc-sections,-Map=$(BUILD_DIR)/$(TARGET).map

OBJS = $(BUILD_DIR)/main.o $(BUILD_DIR)/system_stm32f4xx.o $(BUILD_DIR)/startup.o

.PHONY: all clean

all: $(BUILD_DIR)/$(TARGET).elf $(BUILD_DIR)/$(TARGET).bin
	$(SIZE) $(BUILD_DIR)/$(TARGET).elf

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/main.o: src/main.c src/crisp_fonts.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD_DIR)/system_stm32f4xx.o: src/system_stm32f4xx.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD_DIR)/startup.o: src/startup_stm32f411ceux.s | $(BUILD_DIR)
	$(CC) $(ASFLAGS) -c $< -o $@

$(BUILD_DIR)/$(TARGET).elf: $(OBJS)
	$(CC) $(OBJS) $(LDFLAGS) -o $@

$(BUILD_DIR)/$(TARGET).bin: $(BUILD_DIR)/$(TARGET).elf
	$(OBJCOPY) -O binary $< $@

clean:
	rm -rf $(BUILD_DIR)
