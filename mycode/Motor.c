#include "Motor.h"
#include "mytask.h"

// 定义全局变量
float TS_Current1 = 0;  // 电机1当前平滑速度
float TS_Current2 = 0;  // 电机2当前平滑速度
uint8_t TS_Flag = 0;    // 平滑运行标志 0=空闲 1=运行中

// 电机初始化（必须调用）
void Motor_Init(void)
{
    // 拉高 STBY，让 TB6612 工作
    DL_GPIO_setPins(moto_STBY_PORT, moto_STBY_PIN);
    // 上电停止电机
    AIN1_RESET;
    AIN2_RESET;
    BIN1_RESET;
    BIN2_RESET;                                                                                                                                                                          
}
void Motor_Set(int motor1, int motor2)
{
	if(motor1 > 0)
	{
        AIN1_SET; AIN2_RESET;//10
		if(motor1 > 999) motor1 = 999;
        DL_TimerG_setCaptureCompareValue(PWM_AB_INST, motor1, GPIO_PWM_AB_C0_IDX);
	}
	else if(motor1 < 0)      //01
	{
        AIN1_RESET; AIN2_SET;
        motor1 = -motor1;   // 取绝对值
        if(motor1 > 999) motor1 = 999;
        DL_TimerG_setCaptureCompareValue(PWM_AB_INST, motor1, GPIO_PWM_AB_C0_IDX);	
	}
	if(motor2 > 0)           //01
	{
        BIN1_SET; BIN2_RESET;
		if(motor2 > 999) motor2 = 999;
        DL_TimerG_setCaptureCompareValue(PWM_AB_INST, motor2, GPIO_PWM_AB_C1_IDX);
	}
	else if(motor2 < 0)      //10
	{
        BIN1_RESET; BIN2_SET;
		motor2 = -motor2;
        if(motor2 > 999) motor2 = 999;
        DL_TimerG_setCaptureCompareValue(PWM_AB_INST, motor2, GPIO_PWM_AB_C1_IDX);	
	}
	if(motor1 == 0)          //00
	{
        AIN1_RESET; AIN2_RESET;
		DL_TimerG_setCaptureCompareValue(PWM_AB_INST, 0, GPIO_PWM_AB_C0_IDX);
	}
	if(motor2 == 0)          //00
	{
		BIN1_RESET; BIN2_RESET;
		DL_TimerG_setCaptureCompareValue(PWM_AB_INST, 0, GPIO_PWM_AB_C1_IDX);
	}
}
void MotorPidSetSpeed(float Motor1SetSpeed,float Motor2SetSpeed)
{
	// 把传入的电机1/2的目标速度 赋值给电机1/2的PID控制器
	Motor1_Speed_PID.target_val=Motor1SetSpeed;
	Motor2_Speed_PID.target_val=Motor2SetSpeed;
}

// ==================== TS 非阻塞平滑调速 ====================
//  利用 10ms 定时器 ISR 逐步调整 PID 目标值，不阻塞主循环
static float TS_Target1 = 0;   // 电机1最终目标速度
static float TS_Target2 = 0;   // 电机2最终目标速度
static float TS_Step    = 0.3f; // 每10ms步进量

// 启动平滑调速：设置目标 + 步进值
void TS_Start(float target1, float target2, float step)
{
    TS_Target1 = target1;
    TS_Target2 = target2;
    TS_Step    = (step > 0.01f) ? step : 0.3f;  // 防止步进为0
    TS_Flag    = 1;   // 通知 ISR：平滑调速进行中
}

// 10ms ISR 中调用：每次步进一点，丝滑过渡
void TS_10ms_Handler(void)
{
    if (TS_Flag == 0) return;

    float cur1 = Motor1_Speed_PID.target_val;
    float cur2 = Motor2_Speed_PID.target_val;

    // 电机1：步进逼近目标
    if (cur1 < TS_Target1)
    {
        cur1 += TS_Step;
        if (cur1 > TS_Target1) cur1 = TS_Target1;
    }
    else if (cur1 > TS_Target1)
    {
        cur1 -= TS_Step;
        if (cur1 < TS_Target1) cur1 = TS_Target1;
    }

    // 电机2：步进逼近目标
    if (cur2 < TS_Target2)
    {
        cur2 += TS_Step;
        if (cur2 > TS_Target2) cur2 = TS_Target2;
    }
    else if (cur2 > TS_Target2)
    {
        cur2 -= TS_Step;
        if (cur2 < TS_Target2) cur2 = TS_Target2;
    }

    // 更新 PID 目标值（下一行 Motor_Set 会算 PWM）
    Motor1_Speed_PID.target_val = cur1;
    Motor2_Speed_PID.target_val = cur2;

    // 两个电机都到达目标 → 停止平滑
    if (cur1 == TS_Target1 && cur2 == TS_Target2)
    {
        TS_Flag = 0;
    }
}

// ==================== 角度环 → 速度环 串级控制 ====================
// 由 10ms ISR 调用（仅当 Flag.Angle == 1 时）
// 读取陀螺仪 yaw 角 → 角度PID → 差速值 → 叠加到两轮速度目标
float ANGLE_BASE_SPEED = 0.0f;   // 转向时的基础前进速度

void Angle_Speed_Control(void)
{
    float diff_output;   // 角度PID输出的差速值

    // 步骤1：角度环PID计算（输入当前yaw角度，输出差速值）
    diff_output = Angle_PID_realize(&gyro_Yaw_PID, gyro_data.yaw);

    // 步骤2：差速值叠加到两轮速度目标（一加一减，实现转向）
    Motor1_Speed_PID.target_val = ANGLE_BASE_SPEED + diff_output;
    Motor2_Speed_PID.target_val = ANGLE_BASE_SPEED - diff_output;
}