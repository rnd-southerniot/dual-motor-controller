TARGET := dual-motor-controller
BUILD_DIR := build

CC      := arm-none-eabi-gcc
OBJCOPY := arm-none-eabi-objcopy
SIZE    := arm-none-eabi-size

# Compiler defines
C_DEFS := -DUSE_HAL_DRIVER -DSTM32F429xx -DUSE_STM32F429I_DISCO -DBSP_I2C_SPEED=400000

# Include paths
C_INCLUDES := \
  -ICore/Inc \
  -IDrivers/CMSIS/Include \
  -IDrivers/CMSIS/Device/ST/STM32F4xx/Include \
  -IDrivers/STM32F4xx_HAL_Driver/Inc \
  -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy \
  -IDrivers/BSP/STM32F429I-Discovery \
  -IDrivers/BSP/Components/Common \
  -IDrivers/BSP/Components/ili9341 \
  -IDrivers/Utilities/Fonts

# CPU flags (Cortex-M4 with FPU)
CPU_FLAGS := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard

# Compiler flags
CFLAGS := $(CPU_FLAGS) $(C_DEFS) $(C_INCLUDES) \
  -Og -g3 -Wall -Wextra -Wno-unused-parameter \
  -ffunction-sections -fdata-sections -fno-common

# Linker flags
LDFLAGS := $(CPU_FLAGS) \
  -TSTM32F429ZITX_FLASH.ld \
  -Wl,--gc-sections \
  -Wl,-Map=$(BUILD_DIR)/$(TARGET).map \
  --specs=nosys.specs -lm

# Application sources
APP_SRCS := \
  Core/Src/main.c \
  Core/Src/board_config.c \
  Core/Src/motor_driver.c \
  Core/Src/encoder.c \
  Core/Src/pid_controller.c \
  Core/Src/speed_controller.c \
  Core/Src/position_controller.c \
  Core/Src/uart_protocol.c \
  Core/Src/autotune.c \
  Core/Src/telemetry.c \
  Core/Src/safety.c \
  Core/Src/motor_config.c \
  Core/Src/sync_controller.c \
  Core/Src/startup.c \
  Core/Src/system_stm32f4xx.c \
  Core/Src/imu_l3gd20.c \
  Core/Src/imu_lsm303.c \
  Core/Src/imu_filter.c \
  Core/Src/balance_controller.c \
  Core/Src/imu_lsm303d.c \
  Core/Src/lcd_display.c

# HAL driver sources (only what we need)
HAL_SRCS := \
  Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal.c \
  Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_cortex.c \
  Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma.c \
  Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_exti.c \
  Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash.c \
  Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash_ex.c \
  Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_gpio.c \
  Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr.c \
  Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr_ex.c \
  Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc.c \
  Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc_ex.c \
  Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim.c \
  Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim_ex.c \
  Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_uart.c \
  Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_spi.c \
  Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_i2c.c \
  Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_ltdc.c \
  Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_ltdc_ex.c \
  Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_sdram.c \
  Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma2d.c \
  Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_ll_fmc.c

# BSP sources
BSP_SRCS := \
  Drivers/BSP/STM32F429I-Discovery/stm32f429i_discovery.c \
  Drivers/BSP/STM32F429I-Discovery/stm32f429i_discovery_lcd.c \
  Drivers/BSP/STM32F429I-Discovery/stm32f429i_discovery_sdram.c \
  Drivers/BSP/Components/ili9341/ili9341.c

SRCS := $(APP_SRCS) $(HAL_SRCS) $(BSP_SRCS)
OBJS := $(addprefix $(BUILD_DIR)/,$(SRCS:.c=.o))

.PHONY: all flash clean size

all: $(BUILD_DIR)/$(TARGET).elf $(BUILD_DIR)/$(TARGET).bin size

$(BUILD_DIR)/%.o: %.c | $(BUILD_DIR)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD_DIR)/$(TARGET).elf: $(OBJS) STM32F429ZITX_FLASH.ld
	$(CC) $(OBJS) $(LDFLAGS) -o $@

$(BUILD_DIR)/$(TARGET).bin: $(BUILD_DIR)/$(TARGET).elf
	$(OBJCOPY) -O binary $< $@

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

size: $(BUILD_DIR)/$(TARGET).elf
	$(SIZE) $<

flash: $(BUILD_DIR)/$(TARGET).bin
	st-flash --reset write $< 0x08000000

clean:
	rm -rf $(BUILD_DIR)
