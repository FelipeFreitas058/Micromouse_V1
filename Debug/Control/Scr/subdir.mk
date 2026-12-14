################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (14.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Control/Scr/bsp_imu.c \
../Control/Scr/motion_control.c \
../Control/Scr/motion_profile.c \
../Control/Scr/odometry.c \
../Control/Scr/pid.c 

OBJS += \
./Control/Scr/bsp_imu.o \
./Control/Scr/motion_control.o \
./Control/Scr/motion_profile.o \
./Control/Scr/odometry.o \
./Control/Scr/pid.o 

C_DEPS += \
./Control/Scr/bsp_imu.d \
./Control/Scr/motion_control.d \
./Control/Scr/motion_profile.d \
./Control/Scr/odometry.d \
./Control/Scr/pid.d 


# Each subdirectory must supply rules for building sources it contributes
Control/Scr/%.o Control/Scr/%.su Control/Scr/%.cyclo: ../Control/Scr/%.c Control/Scr/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32F411xE -c -I../Core/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc/Legacy -I../Drivers/CMSIS/Device/ST/STM32F4xx/Include -I../Drivers/CMSIS/Include -I../App/Inc -I../BSP/inc -I../Control/inc -O0 -ffunction-sections -fdata-sections -Wall -Wextra -fstack-protector-all -Warray-bounds=2 -Wall -Wextra -Wuninitialized -Wmaybe-uninitialized -Wreturn-type -Warray-bounds=2 -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Control-2f-Scr

clean-Control-2f-Scr:
	-$(RM) ./Control/Scr/bsp_imu.cyclo ./Control/Scr/bsp_imu.d ./Control/Scr/bsp_imu.o ./Control/Scr/bsp_imu.su ./Control/Scr/motion_control.cyclo ./Control/Scr/motion_control.d ./Control/Scr/motion_control.o ./Control/Scr/motion_control.su ./Control/Scr/motion_profile.cyclo ./Control/Scr/motion_profile.d ./Control/Scr/motion_profile.o ./Control/Scr/motion_profile.su ./Control/Scr/odometry.cyclo ./Control/Scr/odometry.d ./Control/Scr/odometry.o ./Control/Scr/odometry.su ./Control/Scr/pid.cyclo ./Control/Scr/pid.d ./Control/Scr/pid.o ./Control/Scr/pid.su

.PHONY: clean-Control-2f-Scr

