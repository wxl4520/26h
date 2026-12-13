################################################################################
# Automatically-generated file. Do not edit!
################################################################################

SHELL = cmd.exe

# Each subdirectory must supply rules for building sources it contributes
Drivers/OLED_Software_I2C/%.o: ../Drivers/OLED_Software_I2C/%.c $(GEN_OPTS) | $(GEN_FILES) $(GEN_MISC_FILES)
	@echo 'Building file: "$<"'
	@echo 'Invoking: Arm Compiler'
	"C:/ti/ccs2040/ccs/tools/compiler/ti-cgt-armllvm_4.0.4.LTS/bin/tiarmclang.exe" -c @"device.opt"  -march=thumbv6m -mcpu=cortex-m0plus -mfloat-abi=soft -mlittle-endian -mthumb -O0 -I"D:/WXL_CCS/bottom_code(TI)_2.4G/Drivers/IMU660RB/Fusion" -I"D:/WXL_CCS/bottom_code(TI)_2.4G/Drivers/IMU660RB" -I"D:/WXL_CCS/bottom_code(TI)_2.4G/Drivers/LSM6DSV16X" -I"D:/WXL_CCS/bottom_code(TI)_2.4G/Drivers/VL53L0X" -I"D:/WXL_CCS/bottom_code(TI)_2.4G/Drivers/WIT" -I"D:/WXL_CCS/bottom_code(TI)_2.4G/Drivers/BNO08X_UART_RVC" -I"D:/WXL_CCS/bottom_code(TI)_2.4G/Drivers/Ultrasonic_GPIO" -I"D:/WXL_CCS/bottom_code(TI)_2.4G/Drivers/Ultrasonic_Capture" -I"D:/WXL_CCS/bottom_code(TI)_2.4G/Drivers/OLED_Hardware_I2C" -I"D:/WXL_CCS/bottom_code(TI)_2.4G/Drivers/OLED_Hardware_SPI" -I"D:/WXL_CCS/bottom_code(TI)_2.4G/Drivers/OLED_Software_I2C" -I"D:/WXL_CCS/bottom_code(TI)_2.4G/Drivers/OLED_Software_SPI" -I"D:/WXL_CCS/bottom_code(TI)_2.4G" -I"D:/WXL_CCS/bottom_code(TI)_2.4G/Debug" -I"C:/ti/mspm0_sdk_2_08_00_04/source/third_party/CMSIS/Core/Include" -I"C:/ti/mspm0_sdk_2_08_00_04/source" -I"D:/WXL_CCS/bottom_code(TI)_2.4G/Drivers/MSPM0" -D__MSPM0G3507__ -gdwarf-3 -MMD -MP -MF"Drivers/OLED_Software_I2C/$(basename $(<F)).d_raw" -MT"$(@)"  $(GEN_OPTS__FLAG) -o"$@" "$<"
	@echo 'Finished building: "$<"'
	@echo ' '


