#ifndef __Encoder_H
#define __Encoder_H

#include "ti_msp_dl_config.h"

/* 轮子周长（mm） */                //2*P*34约等于215
#define 				WheelPerimeterMM								215U
/* 一圈对应的脉冲数 */               //减速比*编码线数*倍频数=30*13*2=780
#define 				UnitPulseCount									780U

/* 外部变量声明 */
extern volatile int32_t Encoder1_PulseNum;        // 电机1编码器脉冲数
extern volatile int32_t Encoder2_PulseNum;        // 电机2编码器脉冲数

extern volatile float Encoder1_SpeedMM;                    // 电机1速度 mm/s
extern volatile float Encoder2_SpeedMM;                    // 电机2速度 mm/s

extern volatile  float Encoder1_MileageMM;                  // 电机1里程 dm
extern volatile  float Encoder2_MileageMM;                  // 电机2里程 dm
extern volatile  float MileageAverage;
/* 函数声明 */
void Encoder_Init(void);                          // 编码器初始化
void Encoder_Dispose_IT_10MS(void);
void MotorMileage_Reset(void);

#endif