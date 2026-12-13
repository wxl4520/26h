################################################################################
# Automatically-generated file. Do not edit!
################################################################################

SHELL = cmd.exe

# Each subdirectory must supply rules for building sources it contributes
%.o: ../%.c $(GEN_OPTS) | $(GEN_FILES) $(GEN_MISC_FILES)
	@echo 'Building file: "$<"'
	@echo 'Invoking: Arm Compiler'
	"D:/CCS/ccs/tools/compiler/ti-cgt-armllvm_4.0.4.LTS/bin/tiarmclang.exe" -c @"device.opt"  -march=thumbv6m -mcpu=cortex-m0plus -mfloat-abi=soft -mlittle-endian -mthumb -O0 -I"D:/wuziqi/26_11/26_11/Drivers/IMU660RB/Fusion" -I"D:/wuziqi/26_11/26_11/Drivers/IMU660RB" -I"D:/wuziqi/26_11/26_11/Drivers/LSM6DSV16X" -I"D:/wuziqi/26_11/26_11/Drivers/VL53L0X" -I"D:/wuziqi/26_11/26_11/Drivers/WIT" -I"D:/wuziqi/26_11/26_11/Drivers/BNO08X_UART_RVC" -I"D:/wuziqi/26_11/26_11/Drivers/Ultrasonic_GPIO" -I"D:/wuziqi/26_11/26_11/Drivers/Ultrasonic_Capture" -I"D:/wuziqi/26_11/26_11/Drivers/OLED_Hardware_I2C" -I"D:/wuziqi/26_11/26_11/Drivers/OLED_Hardware_SPI" -I"D:/wuziqi/26_11/26_11/Drivers/OLED_Software_I2C" -I"D:/wuziqi/26_11/26_11/Drivers/OLED_Software_SPI" -I"D:/wuziqi/26_11/26_11" -I"D:/wuziqi/26_11/26_11/Debug" -I"C:/TI/mspm0_sdk_2_08_00_04/source/third_party/CMSIS/Core/Include" -I"C:/TI/mspm0_sdk_2_08_00_04/source" -I"D:/wuziqi/26_11/26_11/Drivers/MSPM0" -D__MSPM0G3507__ -gdwarf-3 -MMD -MP -MF"$(basename $(<F)).d_raw" -MT"$(@)"  $(GEN_OPTS__FLAG) -o"$@" "$<"
	@echo 'Finished building: "$<"'
	@echo ' '

build-81872462: ../mspm0-modules.syscfg
	@echo 'Building file: "$<"'
	@echo 'Invoking: SysConfig'
	"D:/CCS/ccs/utils/sysconfig_1.25.0/sysconfig_cli.bat" -s "C:/TI/mspm0_sdk_2_08_00_04/.metadata/product.json" --script "D:/wuziqi/26_11/26_11/mspm0-modules.syscfg" -o "." --compiler ticlang
	@echo 'Finished building: "$<"'
	@echo ' '

device_linker.cmd: build-81872462 ../mspm0-modules.syscfg
device.opt: build-81872462
device.cmd.genlibs: build-81872462
ti_msp_dl_config.c: build-81872462
ti_msp_dl_config.h: build-81872462
Event.dot: build-81872462

%.o: ./%.c $(GEN_OPTS) | $(GEN_FILES) $(GEN_MISC_FILES)
	@echo 'Building file: "$<"'
	@echo 'Invoking: Arm Compiler'
	"D:/CCS/ccs/tools/compiler/ti-cgt-armllvm_4.0.4.LTS/bin/tiarmclang.exe" -c @"device.opt"  -march=thumbv6m -mcpu=cortex-m0plus -mfloat-abi=soft -mlittle-endian -mthumb -O0 -I"D:/wuziqi/26_11/26_11/Drivers/IMU660RB/Fusion" -I"D:/wuziqi/26_11/26_11/Drivers/IMU660RB" -I"D:/wuziqi/26_11/26_11/Drivers/LSM6DSV16X" -I"D:/wuziqi/26_11/26_11/Drivers/VL53L0X" -I"D:/wuziqi/26_11/26_11/Drivers/WIT" -I"D:/wuziqi/26_11/26_11/Drivers/BNO08X_UART_RVC" -I"D:/wuziqi/26_11/26_11/Drivers/Ultrasonic_GPIO" -I"D:/wuziqi/26_11/26_11/Drivers/Ultrasonic_Capture" -I"D:/wuziqi/26_11/26_11/Drivers/OLED_Hardware_I2C" -I"D:/wuziqi/26_11/26_11/Drivers/OLED_Hardware_SPI" -I"D:/wuziqi/26_11/26_11/Drivers/OLED_Software_I2C" -I"D:/wuziqi/26_11/26_11/Drivers/OLED_Software_SPI" -I"D:/wuziqi/26_11/26_11" -I"D:/wuziqi/26_11/26_11/Debug" -I"C:/TI/mspm0_sdk_2_08_00_04/source/third_party/CMSIS/Core/Include" -I"C:/TI/mspm0_sdk_2_08_00_04/source" -I"D:/wuziqi/26_11/26_11/Drivers/MSPM0" -D__MSPM0G3507__ -gdwarf-3 -MMD -MP -MF"$(basename $(<F)).d_raw" -MT"$(@)"  $(GEN_OPTS__FLAG) -o"$@" "$<"
	@echo 'Finished building: "$<"'
	@echo ' '

startup_mspm0g350x_ticlang.o: C:/TI/mspm0_sdk_2_08_00_04/source/ti/devices/msp/m0p/startup_system_files/ticlang/startup_mspm0g350x_ticlang.c $(GEN_OPTS) | $(GEN_FILES) $(GEN_MISC_FILES)
	@echo 'Building file: "$<"'
	@echo 'Invoking: Arm Compiler'
	"D:/CCS/ccs/tools/compiler/ti-cgt-armllvm_4.0.4.LTS/bin/tiarmclang.exe" -c @"device.opt"  -march=thumbv6m -mcpu=cortex-m0plus -mfloat-abi=soft -mlittle-endian -mthumb -O0 -I"D:/wuziqi/26_11/26_11/Drivers/IMU660RB/Fusion" -I"D:/wuziqi/26_11/26_11/Drivers/IMU660RB" -I"D:/wuziqi/26_11/26_11/Drivers/LSM6DSV16X" -I"D:/wuziqi/26_11/26_11/Drivers/VL53L0X" -I"D:/wuziqi/26_11/26_11/Drivers/WIT" -I"D:/wuziqi/26_11/26_11/Drivers/BNO08X_UART_RVC" -I"D:/wuziqi/26_11/26_11/Drivers/Ultrasonic_GPIO" -I"D:/wuziqi/26_11/26_11/Drivers/Ultrasonic_Capture" -I"D:/wuziqi/26_11/26_11/Drivers/OLED_Hardware_I2C" -I"D:/wuziqi/26_11/26_11/Drivers/OLED_Hardware_SPI" -I"D:/wuziqi/26_11/26_11/Drivers/OLED_Software_I2C" -I"D:/wuziqi/26_11/26_11/Drivers/OLED_Software_SPI" -I"D:/wuziqi/26_11/26_11" -I"D:/wuziqi/26_11/26_11/Debug" -I"C:/TI/mspm0_sdk_2_08_00_04/source/third_party/CMSIS/Core/Include" -I"C:/TI/mspm0_sdk_2_08_00_04/source" -I"D:/wuziqi/26_11/26_11/Drivers/MSPM0" -D__MSPM0G3507__ -gdwarf-3 -MMD -MP -MF"$(basename $(<F)).d_raw" -MT"$(@)"  $(GEN_OPTS__FLAG) -o"$@" "$<"
	@echo 'Finished building: "$<"'
	@echo ' '


