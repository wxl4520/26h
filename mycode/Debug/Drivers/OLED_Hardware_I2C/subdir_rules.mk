################################################################################
# Automatically-generated file. Do not edit!
################################################################################

SHELL = cmd.exe

# Each subdirectory must supply rules for building sources it contributes
Drivers/OLED_Hardware_I2C/%.o: ../Drivers/OLED_Hardware_I2C/%.c $(GEN_OPTS) | $(GEN_FILES) $(GEN_MISC_FILES)
	@echo 'Building file: "$<"'
	@echo 'Invoking: Arm Compiler'
	"D:/CCS/ccs/tools/compiler/ti-cgt-armllvm_4.0.4.LTS/bin/tiarmclang.exe" -c @"device.opt"  -march=thumbv6m -mcpu=cortex-m0plus -mfloat-abi=soft -mlittle-endian -mthumb -O0 -I"D:/wuziqi/26_11/26_11/Drivers/IMU660RB/Fusion" -I"D:/wuziqi/26_11/26_11/Drivers/IMU660RB" -I"D:/wuziqi/26_11/26_11/Drivers/LSM6DSV16X" -I"D:/wuziqi/26_11/26_11/Drivers/VL53L0X" -I"D:/wuziqi/26_11/26_11/Drivers/WIT" -I"D:/wuziqi/26_11/26_11/Drivers/BNO08X_UART_RVC" -I"D:/wuziqi/26_11/26_11/Drivers/Ultrasonic_GPIO" -I"D:/wuziqi/26_11/26_11/Drivers/Ultrasonic_Capture" -I"D:/wuziqi/26_11/26_11/Drivers/OLED_Hardware_I2C" -I"D:/wuziqi/26_11/26_11/Drivers/OLED_Hardware_SPI" -I"D:/wuziqi/26_11/26_11/Drivers/OLED_Software_I2C" -I"D:/wuziqi/26_11/26_11/Drivers/OLED_Software_SPI" -I"D:/wuziqi/26_11/26_11" -I"D:/wuziqi/26_11/26_11/Debug" -I"C:/TI/mspm0_sdk_2_08_00_04/source/third_party/CMSIS/Core/Include" -I"C:/TI/mspm0_sdk_2_08_00_04/source" -I"D:/wuziqi/26_11/26_11/Drivers/MSPM0" -D__MSPM0G3507__ -gdwarf-3 -MMD -MP -MF"Drivers/OLED_Hardware_I2C/$(basename $(<F)).d_raw" -MT"$(@)"  $(GEN_OPTS__FLAG) -o"$@" "$<"
	@echo 'Finished building: "$<"'
	@echo ' '


