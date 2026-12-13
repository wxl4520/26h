#ifndef __mytask_H
#define __mytask_H

#include "ti_msp_dl_config.h"
#include "oled_hardware_i2c.h"
#include "main.h"

#include "stdio.h"
#include <stdlib.h>
#include <math.h>
#include "Timer.h"
#include "Motor.h"
#include "key.h"
#include "Encoder.h"
#include "pid.h"
#include "Grayscale.h"
#include "UART.h"
#include "gyro_huidianzi.h"
#include "bldc_motor.h"

#define TASK1_STOP_DISTANCE       63.3f

#define TASK2_TRAVEL_DISTANCE       16.1f
#define TASK2_BRAKE_DISTANCE         3.2f
#define TASK2_CRUISE_SPEED           2.3f
#define TASK2_SPEED_UPDATE_MS       10U
#define TASK2_ACCEL_DURATION_MS   2500U
#define TASK2_DECEL_DURATION_MS   2500U
#define TASK2_BALL_START_ZONE_PX    20.0f
#define TASK2_BALL_SETTLE_SPEED_PX_S 20.0f
#define TASK2_BALL_SETTLE_MS        500U
#define TASK2_WHEEL_STOP_SPEED       0.10f
#define TASK2_WHEEL_STOP_SETTLE_MS  200U
#define TASK2_ACCEL_FILTER_ALPHA      0.20f
#define TASK2_ACCEL_LIMIT_SPEED_S     4.0f
#define TASK2_ACCEL_COMMAND_WEIGHT    0.75f
#define TASK2_ACCEL_FF_DEG_PER_SPEED_S 1.20f
#define TASK2_ACCEL_FF_LIMIT_DEG      3.0f
#define TASK2_POST_ACCEL_COMPENSATION_DEG 0.9f
#define TASK2_DECEL_FF_GAIN_MULTIPLIER 1.60f
#define TASK2_DECEL_FF_LIMIT_DEG      4.0f
#define TASK3_CRUISE_SPEED             2.25f
#define TASK3_ACCEL_DURATION_MS     2500U
#define TASK3_TRAVEL_DISTANCE          63.1f 
#define TASK3_BRAKE_DISTANCE            3.2f
#define TASK3_DECEL_DURATION_MS     2500U
#define TASK_RUNTIME_WHEEL_STOP_SPEED  0.10f
#define TASK_RUNTIME_WHEEL_STOP_SETTLE_MS 200U
/* Change to -1.0f if positive DX points opposite the vehicle's forward axis. */
#define TASK2_ACCEL_FF_DIRECTION      1.0f

/* ===== 钢球控制标定参数（用户填入）===== */
#define PIPE_CENTER_X     655.0f   // 水管中心的像素X坐标
#define PIXEL_POS_5CM     445.0f   // +5cm对应的像素坐标
#define PIXEL_NEG_5CM     875.0f   // -5cm对应的像素坐标
#define BALL_DEAD_ZONE    4.0f     // 死区±4像素
#define BALL_CAMERA_CENTER_X 655.0f
#define BALL_TASK4_NEGATIVE_DX -170.0f
#define BALL_TASK4_POSITIVE_DX 200.0f
#define BALL_TASK4_DX_KP_DEG_PER_PX 0.085f
#define BALL_TASK4_DX_P_TERM_LIMIT_DEG 15.0f
#define BALL_TASK4_OUTBOUND_MIN_P_TERM_DEG 15.0f
#define BALL_TASK4_OUTBOUND_APPROACH_ZONE_PX 90.0f
#define BALL_TASK4_OUTBOUND_APPROACH_MIN_P_TERM_DEG 12.0f
#define BALL_TASK4_DX_KD_DEG_PER_PX_S 0.260f
#define BALL_TASK4_DX_D_TERM_LIMIT_DEG 15.0f
#define BALL_TASK4_RETURN_KP_DEG_PER_PX 0.055f
#define BALL_TASK4_RETURN_P_TERM_LIMIT_DEG 10.0f
#define BALL_TASK4_RETURN_MIN_P_TERM_DEG 10.0f
#define BALL_TASK4_RETURN_APPROACH_ZONE_PX 200.0f
#define BALL_TASK4_RETURN_APPROACH_MIN_P_TERM_DEG 6.0f
#define BALL_TASK4_RETURN_KD_DEG_PER_PX_S 0.130f
#define BALL_TASK4_RETURN_D_TERM_LIMIT_DEG 15.0f
#define BALL_TASK4_RETURN_CONTROL_LIMIT_DEG 10.0f
#define BALL_TASK4_MOVING_SPEED_THRESHOLD_PX_S 10.0f
#define BALL_TASK4_OUTBOUND_MOVING_DRIVE_LIMIT_DEG 6.0f
#define BALL_TASK4_RETURN_MOVING_DRIVE_LIMIT_DEG 5.0f
#define BALL_TASK4_OUTBOUND_MAX_OPPOSING_DEG 1.7f
#define BALL_TASK4_OUTBOUND_BRAKE_COMPENSATION_ZONE_PX 100.0f
#define BALL_TASK4_OUTBOUND_BRAKE_COMPENSATION_MAX_DEG 1.2f
#define BALL_TASK4_RETURN_MAX_OPPOSING_DEG 0.3f
#define BALL_TASK4_RETURN_TRAVEL_COMPENSATION_DEG 3.4f
#define BALL_TASK4_RETURN_COMPENSATION_FADE_ZONE_PX 80.0f
#define BALL_TASK4_RETURN_CAPTURE_MAX_OPPOSING_DEG 1.5f
#define BALL_TASK4_COMMAND_SLEW_DEG_S 100.0f
#define BALL_TASK4_FINAL_SETTLE_SPEED_PX_S 20.0f
#define BALL_TASK4_FINAL_SETTLE_MS 500U
#define BALL_TASK4_OUTBOUND_MAX_SPEED_PX_S 80.0f
#define BALL_TASK4_OUTBOUND_BRAKE_ACCEL_PX_S2 18.0f
#define BALL_TASK4_RETURN_MAX_SPEED_PX_S 240.0f
#define BALL_TASK4_RETURN_BRAKE_ACCEL_PX_S2 120.0f
#define BALL_TASK4_RETURN_CRUISE_ZONE_PX 120.0f
#define BALL_TASK4_RETURN_SPEED_PER_PX 2.4f
#define BALL_TASK4_TERMINAL_PROFILE_ZONE_PX 180.0f
#define BALL_TASK4_TERMINAL_SPEED_BIAS_PX_S 5.0f
#define BALL_TASK4_TERMINAL_SPEED_PER_PX 1.0f
#define BALL_TASK4_SETTLE_ZONE_PX 120.0f
#define BALL_TASK4_SETTLE_SPEED_KP_DEG_PER_PX_S 0.050f
#define BALL_TASK4_ASSIST_SPEED_RATIO 0.70f
#define BALL_TASK4_NEGATIVE_ASSIST_DEG 1.10f
#define BALL_TASK4_POSITIVE_ASSIST_NEGATIVE_SIDE_DEG 1.00f
#define BALL_TASK4_POSITIVE_ASSIST_AFTER_CENTER_DEG 2.50f
#define BALL_TASK4_POSITIVE_CRUISE_DEG 2.50f
#define BALL_TASK4_POSITIVE_CRUISE_BASE_DEG 0.80f
#define BALL_TASK4_FINAL_POSITIVE_BIAS_DEG 0.60f
#define BALL_TASK4_NEGATIVE_REVERSE_LEAD_S 0.35f
#define BALL_TASK4_RETURN_POSITION_KP_DEG_PER_PX 0.018f
#define BALL_TASK4_RETURN_POSITION_TERM_LIMIT_DEG 2.00f
#define BALL_TASK5_CENTER_DEAD_ZONE 20.0f // task5: target X=655, tolerance ±20 pixels
#define BALL_TASK5_APPROACH_GUARD_PX 15.0f
#define BALL_TASK5_MAX_APPROACH_SPEED_PX_S 145.0f
#define BALL_TASK5_BRAKE_ACCEL_PX_S2 45.0f
#define BALL_TASK5_SPEED_KP_DEG_PER_PX_S 0.028f
#define BALL_TASK5_SPEED_TERM_LIMIT_DEG 5.0f
#define BALL_TASK5_INTEGRAL_ZONE_PX 100.0f
#define BALL_TASK5_INTEGRAL_SPEED_MAX_PX_S 60.0f
#define BALL_TASK5_KI_DEG_PER_PX_S 0.020f
#define BALL_TASK5_INTEGRAL_TERM_LIMIT_DEG 1.5f
#define BALL_TASK5_STATIC_SPEED_MAX_PX_S 20.0f
#define BALL_TASK5_STATIC_POSITION_ZONE_PX 800.0f
#define BALL_TASK5_STATIC_CORRECTION_BASE_DEG 1.10f
#define BALL_TASK5_STATIC_CORRECTION_PER_PX 0.012f
#define BALL_TASK5_STATIC_CORRECTION_LIMIT_DEG 1.80f
#define BALL_TASK5_NEGATIVE_BREAKAWAY_MIN_PX 35.0f
#define BALL_TASK5_NEGATIVE_BREAKAWAY_MAX_PX 160.0f
#define BALL_TASK5_NEGATIVE_BREAKAWAY_SPEED_RATIO 0.65f
#define BALL_TASK5_NEGATIVE_BREAKAWAY_DEG 2.20f
#define BALL_PIXEL_POSITIVE_RETURN_ASSIST_MAX_DEG 3.00f
#define BALL_PIXEL_POSITIVE_RETURN_ASSIST_HOLD_DEG 1.20f
#define BALL_PIXEL_POSITIVE_RETURN_FADE_ZONE_PX 70.0f
#define BALL_PIXEL_POSITIVE_RETURN_SPEED_FLOOR_PX_S 20.0f
#define BALL_PIXEL_POSITIVE_RETURN_HOLD_RELEASE_PX_S 30.0f
#define BALL_PIXEL_NEGATIVE_RETURN_ASSIST_MAX_DEG 3.50f
#define BALL_PIXEL_NEGATIVE_RETURN_ASSIST_HOLD_DEG 1.40f
#define BALL_PIXEL_NEGATIVE_RETURN_FADE_ZONE_PX 80.0f
#define BALL_PIXEL_NEGATIVE_RETURN_SPEED_FLOOR_PX_S 20.0f
#define BALL_PIXEL_NEGATIVE_RETURN_HOLD_RELEASE_PX_S 30.0f
#define BALL_TASK5_DX_KP_DEG_PER_PX  0.050f
#define BALL_TASK5_DX_P_TERM_LIMIT_DEG 6.0f
#define BALL_TASK5_DX_KD_DEG_PER_PX_S 0.040f
#define BALL_TASK5_DX_D_TERM_LIMIT_DEG 6.0f
#define BALL_TASK5_STANDALONE_DX_KD_DEG_PER_PX_S 0.060f
#define BALL_TASK5_STANDALONE_CENTER_I_DECAY 0.97f
#define BALL_TASK5_DX_KI_DEG_PER_PX_S 0.006f
#define BALL_TASK5_DX_I_TERM_LIMIT_DEG 4.0f
#define BALL_TASK5_DX_INTEGRAL_ZONE_PX 120.0f
#define BALL_TASK5_DX_INTEGRAL_SPEED_MAX_PX_S 30.0f
#define BALL_TASK5_DX_CENTER_I_DECAY  1.0f
#define BALL_TASK5_DX_OUTSIDE_I_DECAY 0.98f
#define BALL_TASK5_DX_LIMIT_PX        460.0f
#define BALL_TARGET_X_MIN_PX          (BALL_CAMERA_CENTER_X - BALL_TASK5_DX_LIMIT_PX)
#define BALL_TARGET_X_MAX_PX          (BALL_CAMERA_CENTER_X + BALL_TASK5_DX_LIMIT_PX)
#define BALL_TASK5_DX_FILTER_ALPHA    0.50f
#define BALL_TASK5_SPEED_FILTER_ALPHA 0.45f
#define BALL_TASK5_COMMAND_SLEW_DEG_S 35.0f
#define BALL_CONTROL_PERIOD_MS       10U
#define BALL_POSITION_ALPHA          0.45f
#define BALL_SPEED_ALPHA             0.45f
#define BALL_KP_DEG_PER_PX           0.040f
#define BALL_KI_DEG_PER_PX_S         0.008f
#define BALL_POSITION_TERM_LIMIT_DEG 8.0f
#define BALL_SPEED_TERM_LIMIT_DEG    4.0f
#define BALL_SPEED_DEADBAND_PX_S     15.0f
#define BALL_INTEGRAL_TERM_LIMIT_DEG 1.5f
#define BALL_INTEGRAL_ZONE_PX        45.0f
#define BALL_INTEGRAL_SPEED_MAX_PX_S 80.0f
#define BALL_SPEED_LIMIT_PX_S        2500.0f
#define BALL_LEVEL_ANGLE_DEG         135.0f
#define BALL_LEVEL_POSITION_X10      1350U
#define BALL_ANGLE_MIN_DEG           90.0f
#define BALL_ANGLE_MAX_DEG           170.0f
#define BALL_COMMAND_ACCEL_SLEW_DEG_S 50.0f
#define BALL_COMMAND_BRAKE_SLEW_DEG_S 200.0f

extern volatile float k_vel_ff;

typedef struct
{
    float filtered_x;
    float filtered_speed;
    float error;
    float command_angle_deg;
    float p_term;
    float d_term;
    float i_term;
    float approach_speed_limit;
    uint32_t frame_age_ms;
    uint8_t vision_valid;
    uint8_t saturated;
    uint8_t braking;
    uint8_t speed_limited;
    uint8_t initialized;
} BallControlStatus;

typedef struct
{                            
	uint8_t xunji;
	uint8_t didi;
	uint8_t Angle;
	uint8_t Turn_num;	//转弯次数
	uint8_t JG;
	uint8_t RF;
	uint8_t TTS;		//直流电机速度转变函数标志位
	uint8_t gyro_mode;  //陀螺仪模式 1-仅姿态模式 2-全模式
	uint8_t stop;
	uint8_t bldc_fb;      //1=需要请求电机反馈（10ms ISR 置位）
	uint8_t Ball;         //1=开启钢球位置环控制
}Flag_TypedefInit;

typedef struct
{	
	uint32_t TimeCount;
	uint8_t  voicetime;
    uint8_t  Key2num,Key3num,Key4num;    
	uint8_t  Key0num,Key1num;    //选择题号
}Pram_TypedefInit;

extern volatile Pram_TypedefInit Param;
extern volatile Flag_TypedefInit Flag;
extern volatile uint8_t circles;
extern volatile int16_t y_angle_target;
extern volatile float ball_target_x;        // 钢球像素目标值（默认=PIPE_CENTER_X）
extern volatile float pendulum_base_angle;  // 摆杆水平时的BLDC角度(×10)，默认=1350
extern volatile uint8_t ball_control_tick;
extern BallControlStatus ball_control_status;

void task1(void);
void task2(void);
void task3(void);
void task4(void);
void task5(void);
void task6(void);

void Task_ResetState(void);
void Task_StopAll(void);
void Task_RuntimeStart(uint32_t now_ms);
void Task_RuntimeUpdate(uint32_t now_ms);
void Task_RuntimeStop(uint32_t now_ms);
void TaskCar_RequestStart(void);
void Task5_EnterCalibration(void);
void Task5_AdjustLevelAngle(int8_t delta_deg);
void OLED_show(void);
void ParamPage_Enter(void);
void ParamPage_SelectNext(void);
void ParamPage_Adjust(float delta);
void Ball_Controller_Reset(void);
void Ball_ControlToPixel(float target_x);
void Ball_Stabilize_Control(void);
void param_show(void);


#endif
