#include "Timer.h"

// 定时器0 中断服务函数
void TIMER_0_INST_IRQHandler(void)
{
    switch (DL_TimerG_getPendingInterrupt(TIMER_0_INST))
    {
        case DL_TIMER_IIDX_ZERO: //10ms
            //通知主循环请求BLDC电机反馈    ·
            //读取编码器，更新当前速度 Motor1/2_SpeedMM
            Encoder_Dispose_IT_10MS();
            //平滑调速：逐周期更新PID目标值
            TS_10ms_Handler();
            //角度环串级控制：角度PID → 差速 → 覆盖两轮速度目标
            if (Flag.Angle == 1)
            {
                Angle_Speed_Control();
            }
            //中速循迹
            if (Flag.xunji==1)
            {
                Gray_PID_Medium();
            }
            //慢速循迹
            if (Flag.xunji==2)
            {
                Gray_PID_Slow();
            }
            //钢球位置稳定控制（要求3/4/5/6）
            if (Flag.Ball == 1)
            {
                ball_control_tick = 1U;
            }
            //PID 计算 → 输出 PWM（dt 固定 = 10ms，使用最新目标速度）
            Motor_Set(PID_realize(&Motor1_Speed_PID,Encoder1_SpeedMM),PID_realize(&Motor2_Speed_PID,Encoder2_SpeedMM));

        break;
        // 其他中断不管
        default:
            break;
    }
}
