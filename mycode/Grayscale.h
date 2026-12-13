#ifndef __Grayscale_H__
#define __Grayscale_H__

#include "mytask.h"

/* 外部声明 */
extern volatile uint8_t H[8];
extern float xunji_last_position;   // 上一次有效黑线位置（丢线续流用）

/* 模块函数 */
void GrayState(void);
uint8_t Gray_CalculatePosition(float *position);
void Gray_PID_Fast(void);
void Gray_PID_Medium(void);
void Gray_PID_Slow(void);
uint8_t HD_Getnumber(void);

#endif
