#include "pid.h"
#include <math.h>

PID_Struct Motor1_Speed_PID;   //速度环 PID 结构体
PID_Struct Motor2_Speed_PID;
PID_Struct gyro_Yaw_PID;  	   //角度环 PID 结构体
PID_Struct xunji_PID;          //循迹位置环 PID 结构体
PID_Struct Ball_PID;           //钢球位置环 PID 结构体

void PID_Init(void)
{
	Motor1_Speed_PID.actual_val=0.0;
	Motor1_Speed_PID.target_val=0.0;
	Motor1_Speed_PID.err=0.0;
	Motor1_Speed_PID.err_last=0.0;
	Motor1_Speed_PID.err_sum=0.0;
	Motor1_Speed_PID.Kp= 171;	
	Motor1_Speed_PID.Ki=15.2;	       //14
	Motor1_Speed_PID.Kd=1;	
	Motor1_Speed_PID.output=0;
	Motor1_Speed_PID.integral_max=650.0;
	Motor1_Speed_PID.derivative_max=100.0;

	Motor2_Speed_PID.actual_val=0.0;
	Motor2_Speed_PID.target_val=0.0;
	Motor2_Speed_PID.err=0.0;
	Motor2_Speed_PID.err_last=0.0;
	Motor2_Speed_PID.err_sum=0.0;
	Motor2_Speed_PID.Kp= 170;    
	Motor2_Speed_PID.Ki= 12.5;    //18
	Motor2_Speed_PID.Kd= 1;      
	Motor2_Speed_PID.output=0;
	Motor2_Speed_PID.integral_max=650.0;
	Motor2_Speed_PID.derivative_max=100.0;

	gyro_Yaw_PID.actual_val=0.0;
	gyro_Yaw_PID.target_val=0.00;	//设定姿态目标值
	gyro_Yaw_PID.err=0.0;
	gyro_Yaw_PID.err_last=0.0;
	gyro_Yaw_PID.err_sum=0.0;
	gyro_Yaw_PID.Kp=0.07;			
	gyro_Yaw_PID.Ki=0; 									
	gyro_Yaw_PID.Kd=0;
	gyro_Yaw_PID.output=0;
	gyro_Yaw_PID.integral_max=0;
	gyro_Yaw_PID.derivative_max=0;

	// 循迹位置环 PID 初始化（误差=4.5-黑线位置，输出=差速值）
	xunji_PID.actual_val=0.0;
	xunji_PID.target_val=4.5;		// 黑线在中间位置（权重1~8的均值）
	xunji_PID.err=0.0;
	xunji_PID.err_last=0.0;
	xunji_PID.err_sum=0.0;
	xunji_PID.Kp=0.20;				// 0.2
	xunji_PID.Ki=0.001;             // 0.005
	xunji_PID.Kd=0.05;              // 0.05
	xunji_PID.output=0;
	xunji_PID.integral_max=0.8;     // 积分限幅
	xunji_PID.derivative_max=0;

	// 钢球位置环 PID 初始化（输入:ball_x像素, 输出:摆杆角度偏移°）
	Ball_PID.actual_val=0.0;
	Ball_PID.target_val=0.0;		// 由 task 动态设置
	Ball_PID.err=0.0;
	Ball_PID.err_last=0.0;
	Ball_PID.err_sum=0.0;
	Ball_PID.Kp=0.06;				// 像素误差 → 角度偏移，用户自行调
	Ball_PID.Ki=0.00;				// 积分消除静差
	Ball_PID.Kd=0.001;				// 微分抑制震荡
	Ball_PID.output=0;
	Ball_PID.integral_max=3.0;      // 积分限幅 ±3°
	Ball_PID.derivative_max=0;
}

float P_realize(PID_Struct * pid,float actual_val)
{
	pid->actual_val = actual_val;//传递真实值
	pid->err = pid->target_val - pid->actual_val;//当前误差=目标值-真实值
	//比例控制调节 输出=Kp*当前误差
	pid->actual_val = pid->Kp*pid->err;
	return pid->actual_val;
}
float PI_realize(PID_Struct * pid,float actual_val)
{
	pid->actual_val = actual_val;//传递真实值
	pid->err = pid->target_val - pid->actual_val;//当前误差=目标值-真实值
	pid->err_sum += pid->err;//误差累计值 = 当前误差累计和
	//使用PI控制 输出=Kp*当前误差+Ki*误差累计值
	pid->actual_val = pid->Kp*pid->err + pid->Ki*pid->err_sum;
	return pid->actual_val;
}
//速度PID控制函数
float PID_realize(PID_Struct * pid, float actual_val)
{
    // 把外部传进来的【当前测量值】存入PID结构体
    pid->actual_val = actual_val;
	// 当目标速度为0时，重置积分和误差
	if(pid->target_val == 0)
	{
		pid->err_sum = 0;
		pid->err_last = 0;// 当目标速度为0时，重置积分和误差
	}    
	//计算误差：目标值 - 当前值 = 还差多少
    pid->err = pid->target_val - pid->actual_val;

    //误差累加（用来消除静差，让值精准到达目标）
    pid->err_sum += pid->err;
    // 计算积分项
    volatile float I = pid->Ki * pid->err_sum;
    // 积分限幅（输出+累加值同步钳位，防止反向时积分泄洪过慢）
    if(I > pid->integral_max)
		{ 
			I = pid->integral_max;
			pid->err_sum =  pid->integral_max / pid->Ki;
		}
    else if(I < -pid->integral_max) 
		{ 
			I = -pid->integral_max;      
			pid->err_sum = -pid->integral_max / pid->Ki; 
		}
    //输出    
    pid->output = pid->Kp*pid->err                     // 比例项
                + I                        			   // 积分项
                + pid->Kd*(pid->err - pid->err_last);  // 微分项

    //保存本次误差，给下一次计算微分用
    pid->err_last = pid->err;
    // 总PWM限幅 0~1000
    if(pid->output >=999.0f)  pid->output = 999.0f;
    if(pid->output < -999.0f)  pid->output = -999.0f;
    return pid->output;
}

//循迹位置环PID控制函数（灰度位置 → 输出差速值给内环速度PID）
float Xunji_PID_realize(PID_Struct * pid, float actual_val)
{
    // 把当前黑线位置存入PID结构体
    pid->actual_val = actual_val;

    // 计算位置误差：目标值(4.5=中线) - 当前黑线位置
    pid->err = pid->target_val - pid->actual_val;

    // 误差累加（积分项，消除稳态偏差）
    pid->err_sum += pid->err;

    // 计算积分项
    volatile float I = pid->Ki * pid->err_sum;

    // 积分限幅（防止丢线/转弯时积分饱和导致过冲）
    if(pid->integral_max > 0 && pid->Ki > 0.0001f)
    {
        if(I > pid->integral_max)
        {
            I = pid->integral_max;
            pid->err_sum = pid->integral_max / pid->Ki;
        }
        else if(I < -pid->integral_max)
        {
            I = -pid->integral_max;
            pid->err_sum = -pid->integral_max / pid->Ki;
        }
    }

    // PID输出 = Kp×err + Ki×∫err + Kd×(err - err_last)
    pid->output = pid->Kp * pid->err
                + I
                + pid->Kd * (pid->err - pid->err_last);

    // 保存本次误差，供下次计算微分
    pid->err_last = pid->err;

    // 差速输出限幅（≤基准速度，防止一侧电机反转/过冲）
    if(pid->output >= 1.8f)  pid->output = 1.8f;
    if(pid->output < -1.8f)  pid->output = -1.8f;

    return pid->output;
}

//角度环PID控制函数（外环：角度 → 输出差速值给内环速度PID）
float Angle_PID_realize(PID_Struct * pid, float actual_angle)
{
    // 把当前测量角度存入PID结构体
    pid->actual_val = actual_angle;

    // 计算角度误差（目标角度 - 当前角度）
    pid->err = pid->target_val - pid->actual_val;

    // === 角度环绕处理（0°~360°取最短路径）===
    // 例如：目标350°，当前10° → 误差340° → 环绕为-20°（最短路径）
    if(pid->err > 180.0f)       pid->err -= 360.0f;
    else if(pid->err < -180.0f) pid->err += 360.0f;

    // 误差累加（积分项，消除静差）
    pid->err_sum += pid->err;

    // 计算积分项
    volatile float I = pid->Ki * pid->err_sum;

    // 积分限幅（防止转弯时积分饱和导致过冲）
    if(pid->integral_max > 0)  // 仅当限幅值>0时才做限幅
    {
        if(I > pid->integral_max)
        {
            I = pid->integral_max;
            pid->err_sum = pid->integral_max / pid->Ki;
        }
        else if(I < -pid->integral_max)
        {
            I = -pid->integral_max;
            pid->err_sum = -pid->integral_max / pid->Ki;
        }
    }

    // PID输出 = Kp*误差 + Ki*积分 + Kd*微分
    pid->output = pid->Kp * pid->err
                + I
                + pid->Kd * (pid->err - pid->err_last);

    // 保存本次误差，供下次计算微分用
    pid->err_last = pid->err;

    // 输出限幅（角度环输出是差速值，限幅比速度环小）
    if(pid->output >= 500.0f)  pid->output = 500.0f;
    if(pid->output < -500.0f)  pid->output = -500.0f;

    return pid->output;
}

//钢球位置环PID控制函数（外环：球位置cm → 输出摆杆角度偏移量°）
float Ball_PID_realize(PID_Struct * pid, float actual_cm)
{
    // 传入当前球位置（cm，中心O=0）
    pid->actual_val = actual_cm;

    // 计算位置误差：目标cm - 当前cm（正值=球需要往右走）
    pid->err = pid->target_val - pid->actual_val;

    // 误差累加（积分项，消除静差）
    pid->err_sum += pid->err;

    // 计算积分项
    volatile float I = pid->Ki * pid->err_sum;

    // 积分限幅（防止长时间未到达目标时积分饱和）
    if(pid->integral_max > 0)
    {
        if(I > pid->integral_max)
        {
            I = pid->integral_max;
            pid->err_sum = pid->integral_max / pid->Ki;
        }
        else if(I < -pid->integral_max)
        {
            I = -pid->integral_max;
            pid->err_sum = -pid->integral_max / pid->Ki;
        }
    }

    // PID输出 = Kp×误差 + Ki×积分 + Kd×微分（单位：°）
    pid->output = pid->Kp * pid->err
                + I
                + pid->Kd * (pid->err - pid->err_last);

    // 保存本次误差，供下次计算微分
    pid->err_last = pid->err;

    // 输出限幅 ±10°（摆杆倾角安全范围）
    if(pid->output >= 10.0f)   pid->output = 10.0f;
    if(pid->output < -10.0f)   pid->output = -10.0f;

    return pid->output;
}

