################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (14.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../BSP/Scr/bsp_bluetooth.c \
../BSP/Scr/bsp_encoder.c \
../BSP/Scr/bsp_input.c \
../BSP/Scr/bsp_ir_sensor.c \
../BSP/Scr/bsp_led.c \
../BSP/Scr/bsp_motor.c 

OBJS += \
./BSP/Scr/bsp_bluetooth.o \
./BSP/Scr/bsp_encoder.o \
./BSP/Scr/bsp_input.o \
./BSP/Scr/bsp_ir_sensor.o \
./BSP/Scr/bsp_led.o \
./BSP/Scr/bsp_motor.o 

C_DEPS += \
./BSP/Scr/bsp_bluetooth.d \
./BSP/Scr/bsp_encoder.d \
./BSP/Scr/bsp_input.d \
./BSP/Scr/bsp_ir_sensor.d \
./BSP/Scr/bsp_led.d \
./BSP/Scr/bsp_motor.d 


# Each subdirectory must supply rules for building sources it contributes
BSP/Scr/%.o BSP/Scr/%.su BSP/Scr/%.cyclo: ../BSP/Scr/%.c BSP/Scr/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32F411xE -c -I../Core/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc/Legacy -I../Drivers/CMSIS/Device/ST/STM32F4xx/Include -I../Drivers/CMSIS/Include -I../App/Inc -I../BSP/inc -I../Control/inc -O0 -ffunction-sections -fdata-sections -Wall -Wextra -fstack-protector-all -Warray-bounds=2 -Wall -Wextra -Wuninitialized -Wmaybe-uninitialized -Wreturn-type -Warray-bounds=2 -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-BSP-2f-Scr

clean-BSP-2f-Scr:
	-$(RM) ./BSP/Scr/bsp_bluetooth.cyclo ./BSP/Scr/bsp_bluetooth.d ./BSP/Scr/bsp_bluetooth.o ./BSP/Scr/bsp_bluetooth.su ./BSP/Scr/bsp_encoder.cyclo ./BSP/Scr/bsp_encoder.d ./BSP/Scr/bsp_encoder.o ./BSP/Scr/bsp_encoder.su ./BSP/Scr/bsp_input.cyclo ./BSP/Scr/bsp_input.d ./BSP/Scr/bsp_input.o ./BSP/Scr/bsp_input.su ./BSP/Scr/bsp_ir_sensor.cyclo ./BSP/Scr/bsp_ir_sensor.d ./BSP/Scr/bsp_ir_sensor.o ./BSP/Scr/bsp_ir_sensor.su ./BSP/Scr/bsp_led.cyclo ./BSP/Scr/bsp_led.d ./BSP/Scr/bsp_led.o ./BSP/Scr/bsp_led.su ./BSP/Scr/bsp_motor.cyclo ./BSP/Scr/bsp_motor.d ./BSP/Scr/bsp_motor.o ./BSP/Scr/bsp_motor.su

.PHONY: clean-BSP-2f-Scr

