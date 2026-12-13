################################################################################
# Automatically-generated file. Do not edit!
################################################################################

SHELL = cmd.exe

# Add inputs and outputs from these tool invocations to the build variables 
SYSCFG_SRCS += \
../mspm0-modules.syscfg 

C_SRCS += \
../Encoder.c \
../Grayscale.c \
../Motor.c \
../Timer.c \
../UART.c \
../bldc_motor.c \
../gyro_huidianzi.c \
../key.c \
../main.c \
./ti_msp_dl_config.c \
C:/TI/mspm0_sdk_2_08_00_04/source/ti/devices/msp/m0p/startup_system_files/ticlang/startup_mspm0g350x_ticlang.c \
../mytask.c \
../pid.c 

GEN_CMDS += \
./device_linker.cmd 

GEN_FILES += \
./device_linker.cmd \
./device.opt \
./ti_msp_dl_config.c 

C_DEPS += \
./Encoder.d \
./Grayscale.d \
./Motor.d \
./Timer.d \
./UART.d \
./bldc_motor.d \
./gyro_huidianzi.d \
./key.d \
./main.d \
./ti_msp_dl_config.d \
./startup_mspm0g350x_ticlang.d \
./mytask.d \
./pid.d 

GEN_OPTS += \
./device.opt 

OBJS += \
./Encoder.o \
./Grayscale.o \
./Motor.o \
./Timer.o \
./UART.o \
./bldc_motor.o \
./gyro_huidianzi.o \
./key.o \
./main.o \
./ti_msp_dl_config.o \
./startup_mspm0g350x_ticlang.o \
./mytask.o \
./pid.o 

GEN_MISC_FILES += \
./device.cmd.genlibs \
./ti_msp_dl_config.h \
./Event.dot 

OBJS__QUOTED += \
"Encoder.o" \
"Grayscale.o" \
"Motor.o" \
"Timer.o" \
"UART.o" \
"bldc_motor.o" \
"gyro_huidianzi.o" \
"key.o" \
"main.o" \
"ti_msp_dl_config.o" \
"startup_mspm0g350x_ticlang.o" \
"mytask.o" \
"pid.o" 

GEN_MISC_FILES__QUOTED += \
"device.cmd.genlibs" \
"ti_msp_dl_config.h" \
"Event.dot" 

C_DEPS__QUOTED += \
"Encoder.d" \
"Grayscale.d" \
"Motor.d" \
"Timer.d" \
"UART.d" \
"bldc_motor.d" \
"gyro_huidianzi.d" \
"key.d" \
"main.d" \
"ti_msp_dl_config.d" \
"startup_mspm0g350x_ticlang.d" \
"mytask.d" \
"pid.d" 

GEN_FILES__QUOTED += \
"device_linker.cmd" \
"device.opt" \
"ti_msp_dl_config.c" 

C_SRCS__QUOTED += \
"../Encoder.c" \
"../Grayscale.c" \
"../Motor.c" \
"../Timer.c" \
"../UART.c" \
"../bldc_motor.c" \
"../gyro_huidianzi.c" \
"../key.c" \
"../main.c" \
"./ti_msp_dl_config.c" \
"C:/TI/mspm0_sdk_2_08_00_04/source/ti/devices/msp/m0p/startup_system_files/ticlang/startup_mspm0g350x_ticlang.c" \
"../mytask.c" \
"../pid.c" 

SYSCFG_SRCS__QUOTED += \
"../mspm0-modules.syscfg" 


