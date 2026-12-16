################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (13.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Core/Src/acq_sync.c \
../Core/Src/adc.c \
../Core/Src/button.c \
../Core/Src/dma.c \
../Core/Src/ds1307.c \
../Core/Src/dsp_filters.c \
../Core/Src/gpio.c \
../Core/Src/i2c.c \
../Core/Src/main.c \
../Core/Src/mpu6500.c \
../Core/Src/neurogrip_dsp.c \
../Core/Src/oled_ui.c \
../Core/Src/ssd1306.c \
../Core/Src/ssd1306_fonts.c \
../Core/Src/stm32g4xx_hal_msp.c \
../Core/Src/stm32g4xx_it.c \
../Core/Src/syscalls.c \
../Core/Src/sysmem.c \
../Core/Src/system_stm32g4xx.c \
../Core/Src/test_fsm.c \
../Core/Src/tim.c \
../Core/Src/usart.c \
../Core/Src/visit_log.c 

OBJS += \
./Core/Src/acq_sync.o \
./Core/Src/adc.o \
./Core/Src/button.o \
./Core/Src/dma.o \
./Core/Src/ds1307.o \
./Core/Src/dsp_filters.o \
./Core/Src/gpio.o \
./Core/Src/i2c.o \
./Core/Src/main.o \
./Core/Src/mpu6500.o \
./Core/Src/neurogrip_dsp.o \
./Core/Src/oled_ui.o \
./Core/Src/ssd1306.o \
./Core/Src/ssd1306_fonts.o \
./Core/Src/stm32g4xx_hal_msp.o \
./Core/Src/stm32g4xx_it.o \
./Core/Src/syscalls.o \
./Core/Src/sysmem.o \
./Core/Src/system_stm32g4xx.o \
./Core/Src/test_fsm.o \
./Core/Src/tim.o \
./Core/Src/usart.o \
./Core/Src/visit_log.o 

C_DEPS += \
./Core/Src/acq_sync.d \
./Core/Src/adc.d \
./Core/Src/button.d \
./Core/Src/dma.d \
./Core/Src/ds1307.d \
./Core/Src/dsp_filters.d \
./Core/Src/gpio.d \
./Core/Src/i2c.d \
./Core/Src/main.d \
./Core/Src/mpu6500.d \
./Core/Src/neurogrip_dsp.d \
./Core/Src/oled_ui.d \
./Core/Src/ssd1306.d \
./Core/Src/ssd1306_fonts.d \
./Core/Src/stm32g4xx_hal_msp.d \
./Core/Src/stm32g4xx_it.d \
./Core/Src/syscalls.d \
./Core/Src/sysmem.d \
./Core/Src/system_stm32g4xx.d \
./Core/Src/test_fsm.d \
./Core/Src/tim.d \
./Core/Src/usart.d \
./Core/Src/visit_log.d 


# Each subdirectory must supply rules for building sources it contributes
Core/Src/%.o Core/Src/%.su Core/Src/%.cyclo: ../Core/Src/%.c Core/Src/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DARM_MATH_CM4 -DDEBUG -DUSE_NUCLEO_64 -DUSE_HAL_DRIVER -DSTM32G474xx -c -I"/Users/rita/Documents/GitHub/NeuroGrip/Firmware/Drivers/CMSIS/DSP/Include" -I../Core/Inc -I../Drivers/STM32G4xx_HAL_Driver/Inc -I../Drivers/STM32G4xx_HAL_Driver/Inc/Legacy -I../Drivers/CMSIS/Device/ST/STM32G4xx/Include -I../Drivers/CMSIS/Include -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Core-2f-Src

clean-Core-2f-Src:
	-$(RM) ./Core/Src/acq_sync.cyclo ./Core/Src/acq_sync.d ./Core/Src/acq_sync.o ./Core/Src/acq_sync.su ./Core/Src/adc.cyclo ./Core/Src/adc.d ./Core/Src/adc.o ./Core/Src/adc.su ./Core/Src/button.cyclo ./Core/Src/button.d ./Core/Src/button.o ./Core/Src/button.su ./Core/Src/dma.cyclo ./Core/Src/dma.d ./Core/Src/dma.o ./Core/Src/dma.su ./Core/Src/ds1307.cyclo ./Core/Src/ds1307.d ./Core/Src/ds1307.o ./Core/Src/ds1307.su ./Core/Src/dsp_filters.cyclo ./Core/Src/dsp_filters.d ./Core/Src/dsp_filters.o ./Core/Src/dsp_filters.su ./Core/Src/gpio.cyclo ./Core/Src/gpio.d ./Core/Src/gpio.o ./Core/Src/gpio.su ./Core/Src/i2c.cyclo ./Core/Src/i2c.d ./Core/Src/i2c.o ./Core/Src/i2c.su ./Core/Src/main.cyclo ./Core/Src/main.d ./Core/Src/main.o ./Core/Src/main.su ./Core/Src/mpu6500.cyclo ./Core/Src/mpu6500.d ./Core/Src/mpu6500.o ./Core/Src/mpu6500.su ./Core/Src/neurogrip_dsp.cyclo ./Core/Src/neurogrip_dsp.d ./Core/Src/neurogrip_dsp.o ./Core/Src/neurogrip_dsp.su ./Core/Src/oled_ui.cyclo ./Core/Src/oled_ui.d ./Core/Src/oled_ui.o ./Core/Src/oled_ui.su ./Core/Src/ssd1306.cyclo ./Core/Src/ssd1306.d ./Core/Src/ssd1306.o ./Core/Src/ssd1306.su ./Core/Src/ssd1306_fonts.cyclo ./Core/Src/ssd1306_fonts.d ./Core/Src/ssd1306_fonts.o ./Core/Src/ssd1306_fonts.su ./Core/Src/stm32g4xx_hal_msp.cyclo ./Core/Src/stm32g4xx_hal_msp.d ./Core/Src/stm32g4xx_hal_msp.o ./Core/Src/stm32g4xx_hal_msp.su ./Core/Src/stm32g4xx_it.cyclo ./Core/Src/stm32g4xx_it.d ./Core/Src/stm32g4xx_it.o ./Core/Src/stm32g4xx_it.su ./Core/Src/syscalls.cyclo ./Core/Src/syscalls.d ./Core/Src/syscalls.o ./Core/Src/syscalls.su ./Core/Src/sysmem.cyclo ./Core/Src/sysmem.d ./Core/Src/sysmem.o ./Core/Src/sysmem.su ./Core/Src/system_stm32g4xx.cyclo ./Core/Src/system_stm32g4xx.d ./Core/Src/system_stm32g4xx.o ./Core/Src/system_stm32g4xx.su ./Core/Src/test_fsm.cyclo ./Core/Src/test_fsm.d ./Core/Src/test_fsm.o ./Core/Src/test_fsm.su ./Core/Src/tim.cyclo ./Core/Src/tim.d ./Core/Src/tim.o ./Core/Src/tim.su ./Core/Src/usart.cyclo ./Core/Src/usart.d ./Core/Src/usart.o ./Core/Src/usart.su ./Core/Src/visit_log.cyclo ./Core/Src/visit_log.d ./Core/Src/visit_log.o ./Core/Src/visit_log.su

.PHONY: clean-Core-2f-Src

