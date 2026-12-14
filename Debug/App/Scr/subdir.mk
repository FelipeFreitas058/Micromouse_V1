################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (14.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../App/Scr/maze_solver.c 

OBJS += \
./App/Scr/maze_solver.o 

C_DEPS += \
./App/Scr/maze_solver.d 


# Each subdirectory must supply rules for building sources it contributes
App/Scr/%.o App/Scr/%.su App/Scr/%.cyclo: ../App/Scr/%.c App/Scr/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32F411xE -c -I../Core/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc/Legacy -I../Drivers/CMSIS/Device/ST/STM32F4xx/Include -I../Drivers/CMSIS/Include -I../App/Inc -I../BSP/inc -I../Control/inc -O0 -ffunction-sections -fdata-sections -Wall -Wextra -fstack-protector-all -Warray-bounds=2 -Wall -Wextra -Wuninitialized -Wmaybe-uninitialized -Wreturn-type -Warray-bounds=2 -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-App-2f-Scr

clean-App-2f-Scr:
	-$(RM) ./App/Scr/maze_solver.cyclo ./App/Scr/maze_solver.d ./App/Scr/maze_solver.o ./App/Scr/maze_solver.su

.PHONY: clean-App-2f-Scr

