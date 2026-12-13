#include "Grayscale.h"
#include "ti_msp_dl_config.h"

volatile uint8_t H[8];
float xunji_last_position = 4.5f;   // 初始假设黑线在中心，丢线时续流用

void GrayState(void)
{
	H[0] = DL_GPIO_readPins(HD_HD1_PORT, HD_HD1_PIN)? 1 : 0;//获取灰度传感器 1 当前状态
	H[1] = DL_GPIO_readPins(HD_HD2_PORT, HD_HD2_PIN)? 1 : 0;//获取灰度传感器 2 当前状态
	H[2] = DL_GPIO_readPins(HD_HD3_PORT, HD_HD3_PIN)? 1 : 0;//获取灰度传感器 3 当前状态
	H[3] = DL_GPIO_readPins(HD_HD4_PORT, HD_HD4_PIN)? 1 : 0;//获取灰度传感器 4 当前状态
	H[4] = DL_GPIO_readPins(HD_HD5_PORT, HD_HD5_PIN)? 1 : 0;//获取灰度传感器 5 当前状态
	H[5] = DL_GPIO_readPins(HD_HD6_PORT, HD_HD6_PIN)? 1 : 0;//获取灰度传感器 6 当前状态
	H[6] = DL_GPIO_readPins(HD_HD7_PORT, HD_HD7_PIN)? 1 : 0;//获取灰度传感器 7 当前状态
	H[7] = DL_GPIO_readPins(HD_HD8_PORT, HD_HD8_PIN)? 1 : 0;//获取灰度传感器 8 当前状态
}

/*
 * 加权平均计算黑线位置
 *
 * 原理：8个灰度传感器排成一线，权重 1~8
 *       H[i]=0 表示该传感器看到黑线
 *       加权平均 = Σ(权重 × 是否踩黑) / Σ(是否踩黑)
 *
 * 例：H[3]和H[4]踩黑 → (4+5)/2 = 4.5 → 黑线在正中间
 *     H[2]踩黑       → 3/1     = 3.0 → 黑线偏左
 *     H[5]踩黑       → 6/1     = 6.0 → 黑线偏右
 *
 * 丢线处理：若一个黑都没检测到 → 沿用上一次有效位置继续走
 *
 * @param  position 输出参数，指针指向的地址里写入黑线位置(1.0~8.0)
 * @return 1=识别到了黑线  0=丢线中(使用了上一次位置)
 */
uint8_t Gray_CalculatePosition(float *position)
{
	float sum_weight = 0.0f;   // 分子：Σ(权重 × 踩黑)
	float sum_black  = 0.0f;   // 分母：Σ(踩黑) 即检测到黑的传感器个数
	const float weight[8] = {1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f, 7.0f, 8.0f};

	// 遍历 8 个传感器，统计黑线位置
	for(int i = 0; i < 8; i++)
	{
		if(H[i] == 0)  // 0=检测到黑线，1=白/没线
		{
			sum_weight += weight[i];  // 累加权重
			sum_black  += 1.0f;       // 计数+1
		}
	}

	if(sum_black > 0.0f)
	{
		// 识别到了黑线 → 算出位置，并保存供后续丢线时续流
		*position = sum_weight / sum_black;   // 写入调用者的变量
		xunji_last_position = *position;      // 备份到全局变量
		return 1;  // 有效
	}
	else
	{
		// 完全脱离黑线(全白) → 用上一次有效位置继续走
		*position = xunji_last_position;
		return 0;  // 丢线中
	}
}

uint8_t HD_Getnumber(void)
{
	volatile uint8_t number = 0;
	for(int i = 0; i < 8; i++)
	{
		if(H[i] == 0)
		{
			number++;
		}
	}
	return number;
}

/* PID 循迹核心：根据黑线位置计算差速，叠加到基准速度 */
static void Gray_PID_xunji(float base_speed)
{
	float position;
	Gray_CalculatePosition(&position);

	// 位置误差 → PID 输出差速值
	float output = Xunji_PID_realize(&xunji_PID, position);

	// 左轮减差速，右轮加差速 → 差速为正时左转，差速为负时右转
	MotorPidSetSpeed(base_speed - output, base_speed + output);
}

/* 快速循迹 */
void Gray_PID_Fast(void)
{
	Gray_PID_xunji(3.5f);
}
/* 慢速循迹 */
void Gray_PID_Medium(void)
{
	Gray_PID_xunji(3.3f);
}
void Gray_PID_Slow(void)
{
	Gray_PID_xunji(ANGLE_BASE_SPEED);
}
