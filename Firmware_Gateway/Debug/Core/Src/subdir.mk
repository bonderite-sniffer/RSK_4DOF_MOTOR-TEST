################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (14.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Core/Src/app.c \
../Core/Src/calib.c \
../Core/Src/can_bus.c \
../Core/Src/command.c \
../Core/Src/gateway.c \
../Core/Src/link.c \
../Core/Src/main.c \
../Core/Src/mcp2515.c \
../Core/Src/mcp2515_diag.c \
../Core/Src/motor_ctrl.c \
../Core/Src/robstride.c \
../Core/Src/spi_bus.c \
../Core/Src/stm32h7xx_hal_msp.c \
../Core/Src/stm32h7xx_it.c \
../Core/Src/syscalls.c \
../Core/Src/sysmem.c \
../Core/Src/system_stm32h7xx.c \
../Core/Src/telemetry.c \
../Core/Src/usb_link.c 

OBJS += \
./Core/Src/app.o \
./Core/Src/calib.o \
./Core/Src/can_bus.o \
./Core/Src/command.o \
./Core/Src/gateway.o \
./Core/Src/link.o \
./Core/Src/main.o \
./Core/Src/mcp2515.o \
./Core/Src/mcp2515_diag.o \
./Core/Src/motor_ctrl.o \
./Core/Src/robstride.o \
./Core/Src/spi_bus.o \
./Core/Src/stm32h7xx_hal_msp.o \
./Core/Src/stm32h7xx_it.o \
./Core/Src/syscalls.o \
./Core/Src/sysmem.o \
./Core/Src/system_stm32h7xx.o \
./Core/Src/telemetry.o \
./Core/Src/usb_link.o 

C_DEPS += \
./Core/Src/app.d \
./Core/Src/calib.d \
./Core/Src/can_bus.d \
./Core/Src/command.d \
./Core/Src/gateway.d \
./Core/Src/link.d \
./Core/Src/main.d \
./Core/Src/mcp2515.d \
./Core/Src/mcp2515_diag.d \
./Core/Src/motor_ctrl.d \
./Core/Src/robstride.d \
./Core/Src/spi_bus.d \
./Core/Src/stm32h7xx_hal_msp.d \
./Core/Src/stm32h7xx_it.d \
./Core/Src/syscalls.d \
./Core/Src/sysmem.d \
./Core/Src/system_stm32h7xx.d \
./Core/Src/telemetry.d \
./Core/Src/usb_link.d 


# Each subdirectory must supply rules for building sources it contributes
Core/Src/%.o Core/Src/%.su Core/Src/%.cyclo: ../Core/Src/%.c Core/Src/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m7 -std=gnu11 -g3 -DDEBUG -DUSE_PWR_LDO_SUPPLY -DUSE_HAL_DRIVER -DSTM32H723xx -c -I../USB_DEVICE/App -I../USB_DEVICE/Target -I../Core/Inc -I../Drivers/STM32H7xx_HAL_Driver/Inc -I../Drivers/STM32H7xx_HAL_Driver/Inc/Legacy -I../Middlewares/ST/STM32_USB_Device_Library/Core/Inc -I../Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc -I../Drivers/CMSIS/Device/ST/STM32H7xx/Include -I../Drivers/CMSIS/Include -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv5-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Core-2f-Src

clean-Core-2f-Src:
	-$(RM) ./Core/Src/app.cyclo ./Core/Src/app.d ./Core/Src/app.o ./Core/Src/app.su ./Core/Src/calib.cyclo ./Core/Src/calib.d ./Core/Src/calib.o ./Core/Src/calib.su ./Core/Src/can_bus.cyclo ./Core/Src/can_bus.d ./Core/Src/can_bus.o ./Core/Src/can_bus.su ./Core/Src/command.cyclo ./Core/Src/command.d ./Core/Src/command.o ./Core/Src/command.su ./Core/Src/gateway.cyclo ./Core/Src/gateway.d ./Core/Src/gateway.o ./Core/Src/gateway.su ./Core/Src/link.cyclo ./Core/Src/link.d ./Core/Src/link.o ./Core/Src/link.su ./Core/Src/main.cyclo ./Core/Src/main.d ./Core/Src/main.o ./Core/Src/main.su ./Core/Src/mcp2515.cyclo ./Core/Src/mcp2515.d ./Core/Src/mcp2515.o ./Core/Src/mcp2515.su ./Core/Src/mcp2515_diag.cyclo ./Core/Src/mcp2515_diag.d ./Core/Src/mcp2515_diag.o ./Core/Src/mcp2515_diag.su ./Core/Src/motor_ctrl.cyclo ./Core/Src/motor_ctrl.d ./Core/Src/motor_ctrl.o ./Core/Src/motor_ctrl.su ./Core/Src/robstride.cyclo ./Core/Src/robstride.d ./Core/Src/robstride.o ./Core/Src/robstride.su ./Core/Src/spi_bus.cyclo ./Core/Src/spi_bus.d ./Core/Src/spi_bus.o ./Core/Src/spi_bus.su ./Core/Src/stm32h7xx_hal_msp.cyclo ./Core/Src/stm32h7xx_hal_msp.d ./Core/Src/stm32h7xx_hal_msp.o ./Core/Src/stm32h7xx_hal_msp.su ./Core/Src/stm32h7xx_it.cyclo ./Core/Src/stm32h7xx_it.d ./Core/Src/stm32h7xx_it.o ./Core/Src/stm32h7xx_it.su ./Core/Src/syscalls.cyclo ./Core/Src/syscalls.d ./Core/Src/syscalls.o ./Core/Src/syscalls.su ./Core/Src/sysmem.cyclo ./Core/Src/sysmem.d ./Core/Src/sysmem.o ./Core/Src/sysmem.su ./Core/Src/system_stm32h7xx.cyclo ./Core/Src/system_stm32h7xx.d ./Core/Src/system_stm32h7xx.o ./Core/Src/system_stm32h7xx.su ./Core/Src/telemetry.cyclo ./Core/Src/telemetry.d ./Core/Src/telemetry.o ./Core/Src/telemetry.su ./Core/Src/usb_link.cyclo ./Core/Src/usb_link.d ./Core/Src/usb_link.o ./Core/Src/usb_link.su

.PHONY: clean-Core-2f-Src

