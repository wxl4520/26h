#ifndef __MOTOR_H
#define __MOTOR_H

#include "ti_msp_dl_config.h"

#define AIN1_SET        DL_GPIO_setPins(moto_AIN1_PORT, moto_AIN1_PIN)
#define AIN1_RESET      DL_GPIO_clearPins(moto_AIN1_PORT, moto_AIN1_PIN)

#define AIN2_SET        DL_GPIO_setPins(moto_AIN2_PORT, moto_AIN2_PIN)
#define AIN2_RESET      DL_GPIO_clearPins(moto_AIN2_PORT, moto_AIN2_PIN)

#define BIN1_SET        DL_GPIO_setPins(moto_BIN1_PORT, moto_BIN1_PIN)
#define BIN1_RESET      DL_GPIO_clearPins(moto_BIN1_PORT, moto_BIN1_PIN)

#define BIN2_SET        DL_GPIO_setPins(moto_BIN2_PORT, moto_BIN2_PIN)
#define BIN2_RESET      DL_GPIO_clearPins(moto_BIN2_PORT, moto_BIN2_PIN)

void Motor_Init(void);
void Motor_Set(int motor1, int motor2);
void MotorPidSetSpeed(float Motor1SetSpeed,float Motor2SetSpeed);
void TS_Start(float target1, float target2, float step);
void TS_10ms_Handler(void);
void Angle_Speed_Control(void);

extern uint8_t TS_Flag;
extern float ANGLE_BASE_SPEED;
#endif
