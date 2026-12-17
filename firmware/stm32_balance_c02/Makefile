################################################################
# CE224 Balanced Robot - C02 self-balancing PID (STM32F407VGT6 @ 168 MHz)
#   make        -> build/elf/hex/bin
#   make test   -> host-side unit tests (tests/test_ctrl.c)
#   make clean
################################################################

TARGET   = CE224_Balance_C02
BUILD    = build

CUBEF4_REPO ?= $(HOME)/STM32Cube/Repository/STM32Cube_FW_F4_V1.28.3
HAL_ROOT  = $(CUBEF4_REPO)/Drivers/STM32F4xx_HAL_Driver
CMSIS_ROOT= $(CUBEF4_REPO)/Drivers/CMSIS
DEVTPL    = $(CMSIS_ROOT)/Device/ST/STM32F4xx/Source/Templates

APP_SRC = \
App/balance_ctrl.c \
App/console.c \
App/encoders.c \
App/imu.c \
App/motors.c

CORE_SRC = \
Core/Src/main.c \
Core/Src/stm32f4xx_hal_msp.c \
Core/Src/stm32f4xx_it.c \
Core/Src/syscalls.c

HAL_SRC = \
$(HAL_ROOT)/Src/stm32f4xx_hal.c \
$(HAL_ROOT)/Src/stm32f4xx_hal_cortex.c \
$(HAL_ROOT)/Src/stm32f4xx_hal_rcc.c \
$(HAL_ROOT)/Src/stm32f4xx_hal_rcc_ex.c \
$(HAL_ROOT)/Src/stm32f4xx_hal_flash.c \
$(HAL_ROOT)/Src/stm32f4xx_hal_flash_ex.c \
$(HAL_ROOT)/Src/stm32f4xx_hal_flash_ramfunc.c \
$(HAL_ROOT)/Src/stm32f4xx_hal_gpio.c \
$(HAL_ROOT)/Src/stm32f4xx_hal_dma.c \
$(HAL_ROOT)/Src/stm32f4xx_hal_dma_ex.c \
$(HAL_ROOT)/Src/stm32f4xx_hal_tim.c \
$(HAL_ROOT)/Src/stm32f4xx_hal_tim_ex.c \
$(HAL_ROOT)/Src/stm32f4xx_hal_i2c.c \
$(HAL_ROOT)/Src/stm32f4xx_hal_i2c_ex.c \
$(HAL_ROOT)/Src/stm32f4xx_hal_uart.c \
$(HAL_ROOT)/Src/stm32f4xx_hal_pwr.c \
$(HAL_ROOT)/Src/stm32f4xx_hal_pwr_ex.c

SYS_SRC  = $(DEVTPL)/system_stm32f4xx.c
C_SOURCES = $(APP_SRC) $(CORE_SRC) $(HAL_SRC) $(SYS_SRC)
ASM_SOURCES = $(DEVTPL)/gcc/startup_stm32f407xx.s

HOSTCC = gcc
PREFIX = arm-none-eabi-
ifndef GCC_PATH
ifeq ($(shell command -v $(PREFIX)gcc 2>/dev/null),)
GCC_PATH = $(HOME)/.local/share/arm-toolchain/usr/bin
endif
endif
ifdef GCC_PATH
CC = $(GCC_PATH)/$(PREFIX)gcc
AS = $(GCC_PATH)/$(PREFIX)gcc -x assembler-with-cpp
CP = $(GCC_PATH)/$(PREFIX)objcopy
SZ = $(GCC_PATH)/$(PREFIX)size
else
CC = $(PREFIX)gcc
AS = $(PREFIX)gcc -x assembler-with-cpp
CP = $(PREFIX)objcopy
SZ = $(PREFIX)size
endif

MCU = -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
OPT = -Og

C_DEFS = -DUSE_HAL_DRIVER -DSTM32F407xx

C_INCLUDES = \
-IApp \
-ICore/Inc \
-I$(HAL_ROOT)/Inc \
-I$(HAL_ROOT)/Inc/Legacy \
-I$(CMSIS_ROOT)/Device/ST/STM32F4xx/Include \
-I$(CMSIS_ROOT)/Include

CFLAGS  = $(MCU) $(C_DEFS) $(C_INCLUDES) $(OPT) -g -gdwarf-2 \
          -Wall -Wextra -Werror -std=gnu11 -fdata-sections -ffunction-sections
ASFLAGS = $(MCU) $(OPT) -Wall -fdata-sections -ffunction-sections

LDSCRIPT = STM32F407VGTx_FLASH.ld
LIBS     = -lc -lm
LDFLAGS  = $(MCU) -specs=nano.specs -T$(LDSCRIPT) $(LIBS) \
           -Wl,-Map=$(BUILD)/$(TARGET).map,--cref -Wl,--gc-sections

OBJECTS = $(addprefix $(BUILD)/,$(notdir $(C_SOURCES:.c=.o)))
VENDOR_OBJECTS = $(addprefix $(BUILD)/,$(notdir $(HAL_SRC:.c=.o) $(SYS_SRC:.c=.o)))
$(VENDOR_OBJECTS): CFLAGS += -Wno-unused-parameter
vpath %.c $(sort $(dir $(C_SOURCES)))
OBJECTS += $(addprefix $(BUILD)/,$(notdir $(ASM_SOURCES:.s=.o)))
vpath %.s $(sort $(dir $(ASM_SOURCES)))

.PHONY: all clean test

all: $(BUILD)/$(TARGET).elf $(BUILD)/$(TARGET).hex $(BUILD)/$(TARGET).bin

$(BUILD)/%.o: %.c Makefile | $(BUILD)
	$(CC) -c $(CFLAGS) -MMD -MP -MF"$(@:%.o=%.d)" $< -o $@

$(BUILD)/%.o: %.s Makefile | $(BUILD)
	$(AS) -c $(ASFLAGS) $< -o $@

$(BUILD)/$(TARGET).elf: $(OBJECTS) Makefile
	$(CC) $(OBJECTS) $(LDFLAGS) -o $@
	$(SZ) $@

$(BUILD)/%.hex: $(BUILD)/%.elf
	$(CP) -O ihex $< $@

$(BUILD)/%.bin: $(BUILD)/%.elf
	$(CP) -O binary -S $< $@

$(BUILD):
	mkdir -p $@

test: tests/test_ctrl.c App/balance_ctrl.c | $(BUILD)
	$(HOSTCC) -std=c11 -Wall -Wextra -Werror -O1 -g -IApp \
		tests/test_ctrl.c App/balance_ctrl.c -lm -o $(BUILD)/test_ctrl
	$(BUILD)/test_ctrl

clean:
	rm -rf $(BUILD)

-include $(wildcard $(BUILD)/*.d)
