################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (14.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../App/Src/Display_task.c \
../App/Src/EEPROM.c \
../App/Src/Fonts.c \
../App/Src/Keypad_task.c \
../App/Src/Motor_task.c \
../App/Src/ProtocolConfig.c \
../App/Src/Sensor_task.c \
../App/Src/Telemetry_task.c \
../App/Src/UartCom_task.c \
../App/Src/nv3030b.c \
../App/Src/pcf8574.c \
../App/Src/ulog.c 

OBJS += \
./App/Src/Display_task.o \
./App/Src/EEPROM.o \
./App/Src/Fonts.o \
./App/Src/Keypad_task.o \
./App/Src/Motor_task.o \
./App/Src/ProtocolConfig.o \
./App/Src/Sensor_task.o \
./App/Src/Telemetry_task.o \
./App/Src/UartCom_task.o \
./App/Src/nv3030b.o \
./App/Src/pcf8574.o \
./App/Src/ulog.o 

C_DEPS += \
./App/Src/Display_task.d \
./App/Src/EEPROM.d \
./App/Src/Fonts.d \
./App/Src/Keypad_task.d \
./App/Src/Motor_task.d \
./App/Src/ProtocolConfig.d \
./App/Src/Sensor_task.d \
./App/Src/Telemetry_task.d \
./App/Src/UartCom_task.d \
./App/Src/nv3030b.d \
./App/Src/pcf8574.d \
./App/Src/ulog.d 


# Each subdirectory must supply rules for building sources it contributes
App/Src/%.o App/Src/%.su App/Src/%.cyclo: ../App/Src/%.c App/Src/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32F411xE -c -I../USB_DEVICE/App -I../USB_DEVICE/Target -I../Core/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc/Legacy -I../Middlewares/ST/STM32_USB_Device_Library/Core/Inc -I../Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc -I../Drivers/CMSIS/Device/ST/STM32F4xx/Include -I../Drivers/CMSIS/Include -I../Middlewares/Third_Party/FreeRTOS/Source/include -I../Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2 -I../Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../App/Inc -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-App-2f-Src

clean-App-2f-Src:
	-$(RM) ./App/Src/Display_task.cyclo ./App/Src/Display_task.d ./App/Src/Display_task.o ./App/Src/Display_task.su ./App/Src/EEPROM.cyclo ./App/Src/EEPROM.d ./App/Src/EEPROM.o ./App/Src/EEPROM.su ./App/Src/Fonts.cyclo ./App/Src/Fonts.d ./App/Src/Fonts.o ./App/Src/Fonts.su ./App/Src/Keypad_task.cyclo ./App/Src/Keypad_task.d ./App/Src/Keypad_task.o ./App/Src/Keypad_task.su ./App/Src/Motor_task.cyclo ./App/Src/Motor_task.d ./App/Src/Motor_task.o ./App/Src/Motor_task.su ./App/Src/ProtocolConfig.cyclo ./App/Src/ProtocolConfig.d ./App/Src/ProtocolConfig.o ./App/Src/ProtocolConfig.su ./App/Src/Sensor_task.cyclo ./App/Src/Sensor_task.d ./App/Src/Sensor_task.o ./App/Src/Sensor_task.su ./App/Src/Telemetry_task.cyclo ./App/Src/Telemetry_task.d ./App/Src/Telemetry_task.o ./App/Src/Telemetry_task.su ./App/Src/UartCom_task.cyclo ./App/Src/UartCom_task.d ./App/Src/UartCom_task.o ./App/Src/UartCom_task.su ./App/Src/nv3030b.cyclo ./App/Src/nv3030b.d ./App/Src/nv3030b.o ./App/Src/nv3030b.su ./App/Src/pcf8574.cyclo ./App/Src/pcf8574.d ./App/Src/pcf8574.o ./App/Src/pcf8574.su ./App/Src/ulog.cyclo ./App/Src/ulog.d ./App/Src/ulog.o ./App/Src/ulog.su

.PHONY: clean-App-2f-Src

