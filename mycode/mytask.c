#include "mytask.h"
#include <string.h>

volatile Flag_TypedefInit Flag;
volatile Pram_TypedefInit Param;
volatile int step;
volatile float run_time;
volatile unsigned long run_time_start_tick = 0;    // 循迹起始 tick_ms 快照（1ms精度）
volatile uint8_t run_time_started = 0;             // 防止重复记录起始时间
volatile int16_t y_angle_target = (int16_t)BALL_LEVEL_ANGLE_DEG;

volatile float ball_target_x = PIPE_CENTER_X;      // 钢球像素目标值，默认=水管中心
volatile float pendulum_base_angle = (float)BALL_LEVEL_POSITION_X10;
/* Speed feedback is the damping term; +16.7% reduces repeated center overshoot. */
volatile float k_vel_ff = 0.0042f;
volatile uint8_t ball_control_tick;
BallControlStatus ball_control_status;
static uint8_t ball_task5_control;
static uint8_t ball_task4_control;
static uint8_t ball_task4_return_phase;
static uint32_t ball_task4_settle_start_ms;
static uint8_t task5_active;
static float task5_target_dx;
static uint8_t ball_pixel_target_control;
static uint8_t ball_task2_control;
static float task2_speed_command;
static float task2_speed_start;
static float task2_speed_target;
static float task2_command_accel;
static float task2_filtered_wheel_accel;
static float task2_last_wheel_speed;
static float task2_ball_ff_angle_deg;
static uint32_t task2_speed_transition_start_ms;
static uint32_t task2_speed_transition_duration_ms;
static uint32_t task2_accel_sample_ms;
static uint8_t task2_post_accel_compensation_active;
static uint8_t task2_speed_transition_active;
static uint32_t task2_ball_settle_start_ms;
static uint32_t task2_wheel_stop_start_ms;
static uint8_t task_car_force_start_request;
static uint32_t task_runtime_wheel_stop_start_ms;
static float task1_stop_distance_param = TASK1_STOP_DISTANCE;
static float task2_stop_distance_param = TASK2_TRAVEL_DISTANCE;
static float task3_stop_distance_param = TASK3_TRAVEL_DISTANCE;
static uint8_t param_page_selected;

typedef struct
{
    float filtered_x;
    float filtered_speed;
    float last_raw_x;
    float last_error;
    float integral_px_s;
    float command_angle_deg;
    uint32_t last_frame_count;
    uint32_t last_frame_ms;
    uint32_t last_control_ms;
    uint8_t has_measurement;
} BallControllerState;

static BallControllerState ball_controller;

typedef struct
{
    float filtered_dx;
    float filtered_speed;
    float target_angle_deg;
    float command_angle_deg;
    float integral_px_s;
    int16_t last_dx;
    uint32_t last_frame_count;
    uint32_t last_frame_ms;
    uint32_t last_control_ms;
    uint8_t initialized;
} Task5ControllerState;

static Task5ControllerState task5_controller;

static float Ball_Clamp(float value, float minimum, float maximum)
{
    if (value < minimum) return minimum;
    if (value > maximum) return maximum;
    return value;
}

static float Ball_Slew(float current, float target, float max_step, uint8_t *limited)
{
    float delta = target - current;

    if (delta > max_step)
    {
        *limited = 1U;
        return current + max_step;
    }
    if (delta < -max_step)
    {
        *limited = 1U;
        return current - max_step;
    }
    return target;
}

static float Task5_PositionTerm(float dx)
{
    float kp = BALL_TASK5_DX_KP_DEG_PER_PX;
    float limit = BALL_TASK5_DX_P_TERM_LIMIT_DEG;
    float position_term;
    float minimum_term;
    float approach_ratio;

    if (fabsf(dx) <= BALL_TASK5_CENTER_DEAD_ZONE) return 0.0f;

    if ((ball_task4_control != 0U) &&
        ((ball_task4_return_phase == 0U) || (step < 4)))
    {
        if (ball_task4_return_phase != 0U)
        {
            kp = BALL_TASK4_RETURN_KP_DEG_PER_PX;
            limit = BALL_TASK4_RETURN_P_TERM_LIMIT_DEG;
        }
        else
        {
            kp = BALL_TASK4_DX_KP_DEG_PER_PX;
            limit = BALL_TASK4_DX_P_TERM_LIMIT_DEG;
        }
    }

    position_term = Ball_Clamp(kp * dx, -limit, limit);
    if ((ball_task4_control != 0U) &&
        ((ball_task4_return_phase == 0U) || (step < 4)))
    {
        if (ball_task4_return_phase != 0U)
        {
            minimum_term = BALL_TASK4_RETURN_MIN_P_TERM_DEG;
            if (fabsf(dx) < BALL_TASK4_RETURN_APPROACH_ZONE_PX)
            {
                approach_ratio = (fabsf(dx) - BALL_TASK5_CENTER_DEAD_ZONE) /
                                 (BALL_TASK4_RETURN_APPROACH_ZONE_PX -
                                  BALL_TASK5_CENTER_DEAD_ZONE);
                approach_ratio = Ball_Clamp(approach_ratio, 0.0f, 1.0f);
                minimum_term = BALL_TASK4_RETURN_APPROACH_MIN_P_TERM_DEG +
                               approach_ratio *
                               (BALL_TASK4_RETURN_MIN_P_TERM_DEG -
                                BALL_TASK4_RETURN_APPROACH_MIN_P_TERM_DEG);
            }
        }
        else
        {
            minimum_term = BALL_TASK4_OUTBOUND_MIN_P_TERM_DEG;
            if (fabsf(dx) < BALL_TASK4_OUTBOUND_APPROACH_ZONE_PX)
            {
                approach_ratio = (fabsf(dx) - BALL_TASK5_CENTER_DEAD_ZONE) /
                                 (BALL_TASK4_OUTBOUND_APPROACH_ZONE_PX -
                                  BALL_TASK5_CENTER_DEAD_ZONE);
                approach_ratio = Ball_Clamp(approach_ratio, 0.0f, 1.0f);
                minimum_term = BALL_TASK4_OUTBOUND_APPROACH_MIN_P_TERM_DEG +
                               approach_ratio *
                               (BALL_TASK4_OUTBOUND_MIN_P_TERM_DEG -
                                BALL_TASK4_OUTBOUND_APPROACH_MIN_P_TERM_DEG);
            }
        }

        if (fabsf(position_term) < minimum_term)
        {
            position_term = (dx > 0.0f) ? minimum_term : -minimum_term;
        }
    }

    return position_term;
}

static float Task5_SpeedTerm(float speed)
{
    float kd = BALL_TASK5_DX_KD_DEG_PER_PX_S;
    float limit = BALL_TASK5_DX_D_TERM_LIMIT_DEG;

    if (ball_task4_control != 0U)
    {
        if (ball_task4_return_phase != 0U)
        {
            kd = BALL_TASK4_RETURN_KD_DEG_PER_PX_S;
            limit = BALL_TASK4_RETURN_D_TERM_LIMIT_DEG;
        }
        else
        {
            kd = BALL_TASK4_DX_KD_DEG_PER_PX_S;
            limit = BALL_TASK4_DX_D_TERM_LIMIT_DEG;
        }
    }
    else if (ball_task5_control != 0U)
    {
        kd = BALL_TASK5_STANDALONE_DX_KD_DEG_PER_PX_S;
    }

    return Ball_Clamp(kd * speed, -limit, limit);
}

static void Task5_Controller_Reset(void)
{
    float level_angle_deg = pendulum_base_angle * 0.1f;

    memset(&task5_controller, 0, sizeof(task5_controller));
    task5_controller.target_angle_deg = level_angle_deg;
    task5_controller.command_angle_deg = level_angle_deg;
}

static void Task5_SetTargetDx(float target_dx, uint8_t reset_controller)
{
    task5_target_dx = Ball_Clamp(target_dx,
                                -BALL_TASK5_DX_LIMIT_PX,
                                 BALL_TASK5_DX_LIMIT_PX);

    if (reset_controller != 0U)
    {
        Task5_Controller_Reset();
    }
    else
    {
        /* Keep ball speed and motor command continuous across a waypoint. */
        task5_controller.integral_px_s = 0.0f;
    }
}

static void Task2_StartSpeedSCurve(float target_speed, uint32_t duration_ms)
{
    task2_speed_start = task2_speed_command;
    task2_speed_target = target_speed;
    task2_speed_transition_start_ms = (uint32_t)tick_ms;
    task2_speed_transition_duration_ms = duration_ms;
    task2_command_accel = 0.0f;
    task2_speed_transition_active = 1U;
    if (target_speed <= 0.0f)
    {
        task2_post_accel_compensation_active = 0U;
    }

    if ((duration_ms == 0U) ||
        (fabsf(task2_speed_target - task2_speed_start) < 0.0001f))
    {
        task2_speed_command = task2_speed_target;
        ANGLE_BASE_SPEED = task2_speed_command;
        task2_speed_transition_active = 0U;
    }
}

static void Task2_UpdateSpeedSCurve(void)
{
    uint32_t elapsed_ms;
    float u;
    float blend;
    float blend_derivative;
    float duration_s;
    float speed_delta;

    if (task2_speed_transition_active == 0U)
    {
        task2_command_accel = 0.0f;
        ANGLE_BASE_SPEED = task2_speed_command;
        return;
    }

    elapsed_ms = (uint32_t)((uint32_t)tick_ms -
                            task2_speed_transition_start_ms);
    if (elapsed_ms >= task2_speed_transition_duration_ms)
    {
        task2_speed_command = task2_speed_target;
        task2_command_accel = 0.0f;
        task2_speed_transition_active = 0U;
        if ((task2_speed_target > 0.0f) &&
            (task2_speed_target > task2_speed_start))
        {
            task2_post_accel_compensation_active = 1U;
        }
        ANGLE_BASE_SPEED = task2_speed_command;
        return;
    }

    u = (float)elapsed_ms / (float)task2_speed_transition_duration_ms;
    blend = u * u * u * (10.0f + u * (-15.0f + 6.0f * u));
    blend_derivative = 30.0f * u * u * (1.0f - u) * (1.0f - u);
    duration_s = (float)task2_speed_transition_duration_ms * 0.001f;
    speed_delta = task2_speed_target - task2_speed_start;

    task2_speed_command = task2_speed_start + speed_delta * blend;
    task2_command_accel = speed_delta * blend_derivative / duration_s;

    ANGLE_BASE_SPEED = task2_speed_command;
}

static void Task2_UpdateAccelerationFeedforward(void)
{
    uint32_t now_ms = (uint32_t)tick_ms;
    uint32_t elapsed_ms;
    float wheel_speed;
    float raw_accel;
    float effective_accel;
    float feedforward_angle;
    float feedforward_limit = TASK2_ACCEL_FF_LIMIT_DEG;

    if (task2_accel_sample_ms == 0U)
    {
        task2_accel_sample_ms = now_ms;
        task2_last_wheel_speed = (Encoder1_SpeedMM + Encoder2_SpeedMM) * 0.5f;
        task2_filtered_wheel_accel = 0.0f;
    }

    elapsed_ms = (uint32_t)(now_ms - task2_accel_sample_ms);
    if (elapsed_ms >= TASK2_SPEED_UPDATE_MS)
    {
        wheel_speed = (Encoder1_SpeedMM + Encoder2_SpeedMM) * 0.5f;
        raw_accel = (wheel_speed - task2_last_wheel_speed) /
                    ((float)elapsed_ms * 0.001f);
        raw_accel = Ball_Clamp(raw_accel,
                               -TASK2_ACCEL_LIMIT_SPEED_S,
                                TASK2_ACCEL_LIMIT_SPEED_S);
        task2_filtered_wheel_accel += TASK2_ACCEL_FILTER_ALPHA *
                                      (raw_accel - task2_filtered_wheel_accel);
        task2_last_wheel_speed = wheel_speed;
        task2_accel_sample_ms = now_ms;
    }

    if (task2_speed_transition_active == 0U)
    {
        /* The wheels can keep accelerating after the S-curve command reaches
         * cruise speed. Keep compensating that measured acceleration tail. */
        effective_accel = task2_filtered_wheel_accel;
    }
    else
    {
        effective_accel = TASK2_ACCEL_COMMAND_WEIGHT * task2_command_accel +
                          (1.0f - TASK2_ACCEL_COMMAND_WEIGHT) *
                          task2_filtered_wheel_accel;
    }
    feedforward_angle = TASK2_ACCEL_FF_DIRECTION *
                        TASK2_ACCEL_FF_DEG_PER_SPEED_S * effective_accel;
    if (effective_accel < 0.0f)
    {
        feedforward_angle *= TASK2_DECEL_FF_GAIN_MULTIPLIER;
        feedforward_limit = TASK2_DECEL_FF_LIMIT_DEG;
    }
    if ((task2_speed_transition_active == 0U) &&
        (task2_speed_command > 0.0f) &&
        (task2_post_accel_compensation_active != 0U))
    {
        feedforward_angle += TASK2_ACCEL_FF_DIRECTION *
                             TASK2_POST_ACCEL_COMPENSATION_DEG;
    }
    task2_ball_ff_angle_deg = Ball_Clamp(feedforward_angle,
                                         -feedforward_limit,
                                          feedforward_limit);
}

void Ball_Controller_Reset(void)
{
    memset(&ball_controller, 0, sizeof(ball_controller));
    memset(&ball_control_status, 0, sizeof(ball_control_status));
    ball_controller.command_angle_deg = pendulum_base_angle * 0.1f;
    ball_control_status.command_angle_deg = ball_controller.command_angle_deg;
    ball_control_tick = 0U;

    Ball_PID.target_val = ball_target_x;
    Ball_PID.actual_val = 0.0f;
    Ball_PID.err = 0.0f;
    Ball_PID.err_last = 0.0f;
    Ball_PID.err_sum = 0.0f;
    Ball_PID.output = 0.0f;
}

void Ball_ControlToPixel(float target_x)
{
    float level_angle_deg = pendulum_base_angle * 0.1f;

    /* Pause scheduling while the target and controller state are replaced. */
    Flag.Ball = 0U;
    ball_target_x = Ball_Clamp(target_x,
                               BALL_TARGET_X_MIN_PX,
                               BALL_TARGET_X_MAX_PX);
    task5_active = 0U;
    task5_target_dx = 0.0f;
    ball_pixel_target_control = 1U;
    ball_task5_control = 1U;
    ball_task4_control = 0U;
    ball_task4_return_phase = 0U;
    ball_task4_settle_start_ms = 0U;
    ball_task2_control = 0U;
    task2_ball_ff_angle_deg = 0.0f;
    Ball_Controller_Reset();

    BLDC_Enable(BLDC_ADDR_Y);
    BLDC_SetMode(BLDC_ADDR_Y, BLDC_MODE_SINGLE_DIRECT);
    BLDC_SetSpeed(BLDC_ADDR_Y, 35);
    BLDC_SetAccel(BLDC_ADDR_Y, 120);
    BLDC_SetSingleTurnPos(BLDC_ADDR_Y,
                          (uint16_t)(level_angle_deg * 10.0f + 0.5f));
    Flag.Ball = 1U;
}

static void Task_RuntimeClear(void)
{
    run_time = 0.0f;
    run_time_start_tick = 0U;
    run_time_started = 0U;
}

static void Task_RuntimeStartIfCarMoving(uint32_t now_ms)
{
    if ((run_time_started == 0U) &&
        ((fabsf(Encoder1_SpeedMM) > TASK_RUNTIME_WHEEL_STOP_SPEED) &&
         (fabsf(Encoder2_SpeedMM) > TASK_RUNTIME_WHEEL_STOP_SPEED)))
    {
        Task_RuntimeStart(now_ms);
    }
}

void Task_RuntimeStart(uint32_t now_ms)
{
    Task_RuntimeClear();
    run_time_start_tick = now_ms;
    run_time_started = 1U;
}

void Task_RuntimeUpdate(uint32_t now_ms)
{
    if (run_time_started != 0U)
    {
        run_time = (float)(now_ms - (uint32_t)run_time_start_tick) * 0.001f;
    }
}

void Task_RuntimeStop(uint32_t now_ms)
{
    Task_RuntimeUpdate(now_ms);
    run_time_started = 0U;
}

void TaskCar_RequestStart(void)
{
    if (step == 1)
    {
        task_car_force_start_request = 1U;
    }
}

void Task_ResetState(void)
{
    step = 0;
    ball_task5_control = 0U;
    ball_task4_control = 0U;
    ball_task4_return_phase = 0U;
    ball_task4_settle_start_ms = 0U;
    task5_active = 0U;
    task5_target_dx = 0.0f;
    ball_pixel_target_control = 0U;
    ball_task2_control = 0U;
    task2_speed_command = 0.0f;
    task2_speed_start = 0.0f;
    task2_speed_target = 0.0f;
    task2_command_accel = 0.0f;
    task2_filtered_wheel_accel = 0.0f;
    task2_last_wheel_speed = 0.0f;
    task2_ball_ff_angle_deg = 0.0f;
    task2_speed_transition_start_ms = 0U;
    task2_speed_transition_duration_ms = 0U;
    task2_accel_sample_ms = 0U;
    task2_post_accel_compensation_active = 0U;
    task2_speed_transition_active = 0U;
    task2_ball_settle_start_ms = 0U;
    task2_wheel_stop_start_ms = 0U;
    task_car_force_start_request = 0U;
    task_runtime_wheel_stop_start_ms = 0U;
    ANGLE_BASE_SPEED = 0.0f;
    Task5_Controller_Reset();
    MotorMileage_Reset();

    gyro_Yaw_PID.err = 0.0f;
    gyro_Yaw_PID.err_last = 0.0f;
    gyro_Yaw_PID.err_sum = 0.0f;
    xunji_PID.err = 0.0f;
    xunji_PID.err_last = 0.0f;
    xunji_PID.err_sum = 0.0f;
    Ball_Controller_Reset();
}

void Task_StopAll(void)
{
    uint8_t ball_was_active = Flag.Ball;

    Task_RuntimeStop((uint32_t)tick_ms);
    Flag.Angle = 0U;
    Flag.xunji = 0U;
    Flag.Ball = 0U;
    Flag.bldc_fb = 0U;
    TS_Flag = 0U;
    MotorPidSetSpeed(0.0f, 0.0f);
    Motor_Set(0, 0);
    Task_ResetState();

    if (ball_was_active)
    {
        BLDC_SetSingleTurnPos(BLDC_ADDR_Y, (uint16_t)pendulum_base_angle);
    }
}

void Task5_EnterCalibration(void)
{
    float level_angle_deg = pendulum_base_angle * 0.1f;

    Task5_Controller_Reset();
    ball_control_status.command_angle_deg = level_angle_deg;
    y_angle_target = (int16_t)(level_angle_deg + 0.5f);

    BLDC_Enable(BLDC_ADDR_Y);
    BLDC_SetMode(BLDC_ADDR_Y, BLDC_MODE_SINGLE_DIRECT);
    BLDC_SetSpeed(BLDC_ADDR_Y, 35);
    BLDC_SetAccel(BLDC_ADDR_Y, 120);
    BLDC_SetSingleTurnPos(BLDC_ADDR_Y, (uint16_t)(pendulum_base_angle + 0.5f));
}

void Task5_AdjustLevelAngle(int8_t delta_deg)
{
    int32_t position_x10 = (int32_t)pendulum_base_angle + ((int32_t)delta_deg * 10);
    const int32_t minimum_x10 = (int32_t)(BALL_ANGLE_MIN_DEG * 10.0f);
    const int32_t maximum_x10 = (int32_t)(BALL_ANGLE_MAX_DEG * 10.0f);

    if (position_x10 < minimum_x10) position_x10 = minimum_x10;
    if (position_x10 > maximum_x10) position_x10 = maximum_x10;

    pendulum_base_angle = (float)position_x10;
    Task5_EnterCalibration();
}

void task1(void)//A——>A (20s内)
{
    if ((step >= 1) && (step <= 4))
    {
        Task_RuntimeStartIfCarMoving((uint32_t)tick_ms);
    }

    switch(step)
    {
        case 0:
            Task_RuntimeClear();
            TS_Start(3.3f, 3.3f, 0.1f);  // 两轮同步平滑加速
            step = 1;
            break;
        case 1:
            // 实时更新运行时间
            if (TS_Flag == 0)             // 等待平滑调速完成
            {
                ANGLE_BASE_SPEED = 3.3f;
                gyro_Yaw_PID.target_val = 0.2;// 保持0.2度直行
                Flag.Angle = 1;
                step = 2;
            }
            break;
        case 2:
            // 实时更新运行时间
            if (MileageAverage>=16)
            {
                Flag.Angle =0;//关闭角度pid
                Flag.xunji =1;//同时开启循迹
                step=3;
            }
            break;
        case 3:
            // 实时更新运行时间
            if(MileageAverage>=task1_stop_distance_param)
            {
                // 最终冻结时间
                Flag.xunji = 0;
                MotorPidSetSpeed(0,0);
                task_runtime_wheel_stop_start_ms = 0U;
                step = 4;
            }
            break;
        case 4:
            MotorPidSetSpeed(0.0f, 0.0f);
            if ((fabsf(Encoder1_SpeedMM) <= TASK_RUNTIME_WHEEL_STOP_SPEED) &&
                (fabsf(Encoder2_SpeedMM) <= TASK_RUNTIME_WHEEL_STOP_SPEED))
            {
                if (task_runtime_wheel_stop_start_ms == 0U)
                {
                    task_runtime_wheel_stop_start_ms = (uint32_t)tick_ms;
                }
                else if ((uint32_t)((uint32_t)tick_ms -
                                    task_runtime_wheel_stop_start_ms) >=
                         TASK_RUNTIME_WHEEL_STOP_SETTLE_MS)
                {
                    Motor_Set(0, 0);
                    Task_RuntimeStop(task_runtime_wheel_stop_start_ms);
                    step = 5;
                }
            }
            else
            {
                task_runtime_wheel_stop_start_ms = 0U;
            }
            break;
        case 5:
            break;
    }
}

void task2(void)//A——>B
{
    BallVisionSnapshot vision;
    uint32_t now_ms = (uint32_t)tick_ms;

    if ((step >= 2) && (step <= 4))
    {
        Task_RuntimeStartIfCarMoving(now_ms);
    }

    switch(step)
    {
        case 0:
            Task_RuntimeClear();
            MotorPidSetSpeed(0.0f, 0.0f);
            Flag.Angle = 0U;
            Flag.xunji = 0U;

            task2_speed_command = 0.0f;
            task2_speed_start = 0.0f;
            task2_speed_target = 0.0f;
            task2_command_accel = 0.0f;
            task2_filtered_wheel_accel = 0.0f;
            task2_last_wheel_speed = 0.0f;
            task2_ball_ff_angle_deg = 0.0f;
            task2_speed_transition_start_ms = now_ms;
            task2_speed_transition_duration_ms = 0U;
            task2_speed_transition_active = 0U;
            task2_accel_sample_ms = now_ms;
            task2_post_accel_compensation_active = 0U;
            task2_ball_settle_start_ms = 0U;
            task2_wheel_stop_start_ms = 0U;
            task_car_force_start_request = 0U;
            ANGLE_BASE_SPEED = 0.0f;

            Ball_ControlToPixel(BALL_CAMERA_CENTER_X);
            /* Keep task2's acceleration/deceleration feedforward active on
             * top of the absolute-pixel ball controller. */
            ball_task2_control = 1U;
            step = 1;
            break;

        case 1:
            /* Start automatically when ready, or manually with physical key 5. */
            if ((task_car_force_start_request != 0U) ||
                (Ball_Vision_GetSnapshot(&vision, now_ms) &&
                 (gyro_data.updated != 0U) &&
                 (fabsf((float)vision.dx) <= TASK2_BALL_START_ZONE_PX)))
            {
                task_car_force_start_request = 0U;
                MotorMileage_Reset();
                gyro_Yaw_PID.target_val = gyro_data.yaw;
                gyro_Yaw_PID.err = 0.0f;
                gyro_Yaw_PID.err_last = 0.0f;
                gyro_Yaw_PID.err_sum = 0.0f;
                task2_speed_command = 0.0f;
                task2_filtered_wheel_accel = 0.0f;
                task2_last_wheel_speed =
                    (Encoder1_SpeedMM + Encoder2_SpeedMM) * 0.5f;
                task2_accel_sample_ms = now_ms;
                ANGLE_BASE_SPEED = 0.0f;
                Flag.Angle = 1U;
                Task2_StartSpeedSCurve(TASK2_CRUISE_SPEED,
                                       TASK2_ACCEL_DURATION_MS);
                step = 2;
            }
            break;

        case 2:
            Task2_UpdateSpeedSCurve();
            Task2_UpdateAccelerationFeedforward();
            /* A transient camera dropout must not end the drive early. */
            if (MileageAverage >=
                (task2_stop_distance_param - TASK2_BRAKE_DISTANCE))
            {
                Task2_StartSpeedSCurve(0.0f, TASK2_DECEL_DURATION_MS);
                step = 3;
            }
            break;

        case 3:
            Task2_UpdateSpeedSCurve();
            Task2_UpdateAccelerationFeedforward();
            if ((task2_speed_transition_active == 0U) &&
                (task2_speed_command <= 0.0f))
            {
                task2_speed_command = 0.0f;
                ANGLE_BASE_SPEED = 0.0f;
                Flag.Angle = 0U;
                MotorPidSetSpeed(0.0f, 0.0f);
                task2_wheel_stop_start_ms = 0U;
                step = 4;
            }
            break;

        case 4:
            Task2_UpdateAccelerationFeedforward();
            MotorPidSetSpeed(0.0f, 0.0f);
            if ((fabsf(Encoder1_SpeedMM) <= TASK2_WHEEL_STOP_SPEED) &&
                (fabsf(Encoder2_SpeedMM) <= TASK2_WHEEL_STOP_SPEED))
            {
                if (task2_wheel_stop_start_ms == 0U)
                {
                    task2_wheel_stop_start_ms = now_ms;
                }
                else if ((uint32_t)(now_ms - task2_wheel_stop_start_ms) >=
                         TASK2_WHEEL_STOP_SETTLE_MS)
                {
                    Motor_Set(0, 0);
                    Task_RuntimeStop(task2_wheel_stop_start_ms);
                    step = 5;
                }
            }
            else
            {
                task2_wheel_stop_start_ms = 0U;
            }
            break;

        case 5:
            Task2_UpdateAccelerationFeedforward();
            /* Vehicle stopped; keep the ball controller holding DX=0. */
            break;
    }
}
void task3(void)//A——>A (30s内)
{
    BallVisionSnapshot vision;
    uint32_t now_ms = (uint32_t)tick_ms;

    if ((step >= 2) && (step <= 5))
    {
        Task_RuntimeStartIfCarMoving(now_ms);
    }

    switch(step)
    {
        case 0:
            Task_RuntimeClear();
            MotorPidSetSpeed(0.0f, 0.0f);
            Flag.Angle = 0U;
            Flag.xunji = 0U;

            task2_speed_command = 0.0f;
            task2_speed_start = 0.0f;
            task2_speed_target = 0.0f;
            task2_command_accel = 0.0f;
            task2_filtered_wheel_accel = 0.0f;
            task2_last_wheel_speed = 0.0f;
            task2_ball_ff_angle_deg = 0.0f;
            task2_speed_transition_start_ms = now_ms;
            task2_speed_transition_duration_ms = 0U;
            task2_speed_transition_active = 0U;
            task2_accel_sample_ms = now_ms;
            task2_post_accel_compensation_active = 0U;
            task2_wheel_stop_start_ms = 0U;
            task_car_force_start_request = 0U;
            ANGLE_BASE_SPEED = 0.0f;

            Ball_ControlToPixel(BALL_CAMERA_CENTER_X);
            /* Task3 shares task2's vehicle-acceleration feedforward while
             * using the absolute-pixel ball controller. */
            ball_task2_control = 1U;
            step = 1;
            break;

        case 1:
            /* Use task2's ready check, with physical key 5 as a fallback. */
            if ((task_car_force_start_request != 0U) ||
                (Ball_Vision_GetSnapshot(&vision, now_ms) &&
                 (gyro_data.updated != 0U) &&
                 (fabsf((float)vision.dx) <= TASK2_BALL_START_ZONE_PX)))
            {
                task_car_force_start_request = 0U;
                MotorMileage_Reset();
                gyro_Yaw_PID.target_val = 0.3f;
                gyro_Yaw_PID.err = 0.0f;
                gyro_Yaw_PID.err_last = 0.0f;
                gyro_Yaw_PID.err_sum = 0.0f;
                task2_last_wheel_speed =
                    (Encoder1_SpeedMM + Encoder2_SpeedMM) * 0.5f;
                task2_accel_sample_ms = now_ms;
                Flag.Angle = 1U;
                Task2_StartSpeedSCurve(TASK3_CRUISE_SPEED,
                                       TASK3_ACCEL_DURATION_MS);
                step = 2;
            }
            break;

        case 2:
            Task2_UpdateSpeedSCurve();
            Task2_UpdateAccelerationFeedforward();
            if (MileageAverage >= 16.2f)
            {
                Flag.Angle = 0U;
                Flag.xunji = 2U;
                step = 3;
            }
            break;

        case 3:
            Task2_UpdateSpeedSCurve();
            Task2_UpdateAccelerationFeedforward();
            if (MileageAverage >=
                (task3_stop_distance_param - TASK3_BRAKE_DISTANCE))
            {
                Task2_StartSpeedSCurve(0.0f, TASK3_DECEL_DURATION_MS);
                step = 4;
            }
            break;

        case 4:
            Task2_UpdateSpeedSCurve();
            Task2_UpdateAccelerationFeedforward();
            if ((task2_speed_transition_active == 0U) &&
                (task2_speed_command <= 0.0f))
            {
                Flag.xunji = 0U;
                MotorPidSetSpeed(0.0f, 0.0f);
                task_runtime_wheel_stop_start_ms = 0U;
                step = 5;
            }
            break;

        case 5:
            Task2_UpdateAccelerationFeedforward();
            MotorPidSetSpeed(0.0f, 0.0f);
            if ((fabsf(Encoder1_SpeedMM) <= TASK_RUNTIME_WHEEL_STOP_SPEED) &&
                (fabsf(Encoder2_SpeedMM) <= TASK_RUNTIME_WHEEL_STOP_SPEED))
            {
                if (task_runtime_wheel_stop_start_ms == 0U)
                {
                    task_runtime_wheel_stop_start_ms = now_ms;
                }
                else if ((uint32_t)(now_ms -
                                    task_runtime_wheel_stop_start_ms) >=
                         TASK_RUNTIME_WHEEL_STOP_SETTLE_MS)
                {
                    Motor_Set(0, 0);
                    Task_RuntimeStop(task_runtime_wheel_stop_start_ms);
                    step = 6;
                }
            }
            else
            {
                task_runtime_wheel_stop_start_ms = 0U;
            }
            break;

        case 6:
            Task2_UpdateAccelerationFeedforward();
            /* Keep the rail controller holding DX=0 after the car stops. */
            break;
    }
}
// 要求3：小车静止，摆杆先到标定水平角，球从O→+5cm（像素280）→折返→-5cm（像素540）并稳定，总时间≤5s
void task4(void)
{
    BallVisionSnapshot vision;

    switch(step)
    {
        case 0:
            Task_RuntimeClear();
            /* Task4 uses task5's controller with stronger gains during travel. */
            MotorPidSetSpeed(0, 0);
            Flag.Angle = 0;
            Flag.xunji = 0;
            Flag.Ball = 0U;
            ball_task5_control = 0U;
            ball_task4_control = 1U;
            ball_task4_return_phase = 0U;
            ball_task4_settle_start_ms = 0U;
            task5_active = 1U;
            ball_target_x = 0.0f;
            Ball_Controller_Reset();
            Task5_SetTargetDx(BALL_TASK4_NEGATIVE_DX, 1U);

            BLDC_Enable(BLDC_ADDR_Y);
            BLDC_SetMode(BLDC_ADDR_Y, BLDC_MODE_SINGLE_DIRECT);
            BLDC_SetSpeed(BLDC_ADDR_Y, 35);
            BLDC_SetAccel(BLDC_ADDR_Y, 120);
            BLDC_SetSingleTurnPos(BLDC_ADDR_Y, (uint16_t)pendulum_base_angle);
            step = 1;
            break;

        case 1:
            /* Start as soon as a valid ball position is available. */
            if (Ball_Vision_GetSnapshot(&vision, (uint32_t)tick_ms))
            {
                Task5_SetTargetDx(BALL_TASK4_NEGATIVE_DX, 1U);
                Flag.Ball = 1U;
                step = 2;
            }
            break;

        case 2:
            /* Reverse immediately after reaching DX=-170 +/-20. */
            if (Ball_Vision_GetSnapshot(&vision, (uint32_t)tick_ms) &&
                ((float)vision.dx >= (BALL_TASK4_NEGATIVE_DX - BALL_TASK5_CENTER_DEAD_ZONE)) &&
                ((float)vision.dx <= (BALL_TASK4_NEGATIVE_DX + BALL_TASK5_CENTER_DEAD_ZONE)))
            {
                ball_task4_return_phase = 1U;
                Task5_SetTargetDx(BALL_TASK4_POSITIVE_DX, 0U);
                step = 3;
            }
            break;

        case 3:
            /* The controller is already holding DX=+200 while approaching it. */
            if (Ball_Vision_GetSnapshot(&vision, (uint32_t)tick_ms) &&
                ((float)vision.dx >= (BALL_TASK4_POSITIVE_DX - BALL_TASK5_CENTER_DEAD_ZONE)) &&
                ((float)vision.dx <= (BALL_TASK4_POSITIVE_DX + BALL_TASK5_CENTER_DEAD_ZONE)))
            {
                /* Keep return damping active until the ball is truly settled. */
                Task5_SetTargetDx(BALL_TASK4_POSITIVE_DX, 0U);
                ball_task4_settle_start_ms = 0U;
                step = 4;
            }
            break;

        case 4:
            if (Ball_Vision_GetSnapshot(&vision, (uint32_t)tick_ms) &&
                ((float)vision.dx >= (BALL_TASK4_POSITIVE_DX - BALL_TASK5_CENTER_DEAD_ZONE)) &&
                ((float)vision.dx <= (BALL_TASK4_POSITIVE_DX + BALL_TASK5_CENTER_DEAD_ZONE)) &&
                (fabsf(ball_control_status.filtered_speed) <=
                 BALL_TASK4_FINAL_SETTLE_SPEED_PX_S))
            {
                if (ball_task4_settle_start_ms == 0U)
                {
                    ball_task4_settle_start_ms = (uint32_t)tick_ms;
                }
                else if ((uint32_t)((uint32_t)tick_ms - ball_task4_settle_start_ms) >=
                         BALL_TASK4_FINAL_SETTLE_MS)
                {
                    ball_task4_control = 0U;
                    ball_task4_return_phase = 0U;
                    Task5_SetTargetDx(BALL_TASK4_POSITIVE_DX, 0U);
                    step = 5;
                }
            }
            else
            {
                ball_task4_settle_start_ms = 0U;
            }
            break;

        case 5:
            /* Hold DX=+200 +/-20 with task5's normal steady-state gains. */
            break;
    }
}
void task5(void)
{
    switch(step)
    {
        case 0:
            Task_RuntimeClear();
            // Task5 uses camera dx to move the rail around the calibrated level position.
            MotorPidSetSpeed(0, 0);
            Flag.Angle = 0;
            Flag.xunji = 0;
            Flag.Ball = 0U;
            ball_task5_control = 1U;
            ball_task4_control = 0U;
            ball_task4_return_phase = 0U;
            ball_task2_control = 0U;
            task2_ball_ff_angle_deg = 0.0f;
            task5_active = 1U;
            ball_target_x = 0.0f;
            Ball_Controller_Reset();
            Task5_SetTargetDx(0.0f, 1U);

            BLDC_Enable(BLDC_ADDR_Y);
            BLDC_SetMode(BLDC_ADDR_Y, BLDC_MODE_SINGLE_DIRECT);
            BLDC_SetSpeed(BLDC_ADDR_Y, 35);
            BLDC_SetAccel(BLDC_ADDR_Y, 120);
            BLDC_SetSingleTurnPos(BLDC_ADDR_Y, (uint16_t)(pendulum_base_angle + 0.5f));
            Flag.Ball = 1U;
            step = 1;
            break;

        case 1:
            // The 10 ms timer drives Task5_Control through Ball_Stabilize_Control.
            break;
    }
}
void task6(void)
{
    switch (step)
    {
        case 0:
            Task_RuntimeClear();
            Ball_ControlToPixel(BALL_CAMERA_CENTER_X);
            step = 1;
            break;

        case 1:
            /* The 10 ms control cycle keeps the ball at the pipe center. */
            break;
    }
}

void OLED_show(void)
{
    BallVisionSnapshot vision;
    uint32_t now_ms = (uint32_t)tick_ms;
    uint32_t age_ms;

    Ball_Vision_GetSnapshot(&vision, now_ms);
    age_ms = (vision.frame_count == 0U) ? 9999U : (uint32_t)(now_ms - vision.rx_ms);
    if (age_ms > 9999U) age_ms = 9999U;

    OLED_Printf(0, 0, "T:%d R:%d S:%d    ", Param.Key0num, Param.Key1num, step);
    if (vision.valid)
        OLED_Printf(1, 0, "V:1 X:%4.0f DX:%+5d", vision.x, (int)vision.dx);
    else
        OLED_Printf(1, 0, "V:0 X:---- DX:--- ");
    // OLED_Printf(2, 0, "E:%5.0f Sp:%5.0f ", ball_control_status.error,
    //             ball_control_status.filtered_speed);
    OLED_Printf(3, 0, "Tgt:%5.1f Pos:%5.1f", ball_control_status.command_angle_deg,
                bldc_motor_y.mech_angle * 0.1f);
    // if ((Param.Key0num == 2U) && (Param.Key1num == 1U))
    // {
    //     OLED_Printf(4, 0, "Car:%4.2f M:%5.1f ", task2_speed_command,
    //                 MileageAverage);
    //     OLED_Printf(5, 0, "A:%+4.1f FF:%+3.1f ", task2_command_accel,
    //                 task2_ball_ff_angle_deg);
    // }
    // else if ((Param.Key1num == 0U) ||
    //     (Param.Key0num == 4U) ||
    //     (Param.Key0num == 5U))
    // {
    //     OLED_Printf(4, 0, "Lvl:%5.1f P:%4.1f ", pendulum_base_angle * 0.1f,
    //                 ball_control_status.p_term);
    //     OLED_Printf(5, 0, "D:%4.1f I:%4.1f   ", ball_control_status.d_term,
    //                 ball_control_status.i_term);
    // }
    // else
    // {
    //     OLED_Printf(4, 0, "P:%4.1f D:%4.1f   ", ball_control_status.p_term,
    //                 ball_control_status.d_term);
    //     OLED_Printf(5, 0, "I:%4.1f S:%u B:%u ", ball_control_status.i_term,
    //                 ball_control_status.saturated, ball_control_status.braking);
    // }
    // OLED_Printf(6, 0, "Age:%4lu F:%5lu ", (unsigned long)age_ms,
    //             (unsigned long)vision.frame_count);
    OLED_Printf(7, 0, "Time:%6.2fs      ", run_time);
}
void param_show(void)
{
    OLED_Printf(0, 0, "%cT1 Stop:%6.1f     ",
                (param_page_selected == 0U) ? '>' : ' ',
                task1_stop_distance_param);
    OLED_Printf(1, 0, "%cT2 Stop:%6.1f     ",
                (param_page_selected == 1U) ? '>' : ' ',
                task2_stop_distance_param);
    OLED_Printf(2, 0, "%cT3 Stop:%6.1f     ",
                (param_page_selected == 2U) ? '>' : ' ',
                task3_stop_distance_param);
    OLED_Printf(3, 0, "                    ");
    OLED_Printf(4, 0, "                    ");
    OLED_Printf(5, 0, "                    ");
    OLED_Printf(6, 0, "                    ");
    OLED_Printf(7, 0, "                    ");
}

void ParamPage_Enter(void)
{
    param_page_selected = 0U;
}

void ParamPage_SelectNext(void)
{
    param_page_selected++;
    if (param_page_selected >= 3U) param_page_selected = 0U;
}

void ParamPage_Adjust(float delta)
{
    if (param_page_selected == 0U)
    {
        task1_stop_distance_param += delta;
        if (task1_stop_distance_param < 0.2f) task1_stop_distance_param = 0.2f;
        if (task1_stop_distance_param > 999.8f) task1_stop_distance_param = 999.8f;
    }
    else if (param_page_selected == 1U)
    {
        task2_stop_distance_param += delta;
        if (task2_stop_distance_param < 0.2f) task2_stop_distance_param = 0.2f;
        if (task2_stop_distance_param > 999.8f) task2_stop_distance_param = 999.8f;
    }
    else
    {
        task3_stop_distance_param += delta;
        if (task3_stop_distance_param < 0.2f) task3_stop_distance_param = 0.2f;
        if (task3_stop_distance_param > 999.8f) task3_stop_distance_param = 999.8f;
    }
}

// ==================== 钢球稳定控制 ====================

static void Task5_Control(void)
{
    BallVisionSnapshot vision;
    uint32_t now_ms = (uint32_t)tick_ms;
    uint32_t control_dt_ms;
    float control_dt_s;
    float max_step;
    float p_term = 0.0f;
    float d_term = 0.0f;
    float i_term = 0.0f;
    float control_term;
    float level_angle_deg = pendulum_base_angle * 0.1f;
    float measured_dx;
    float error_dx;
    uint8_t saturation = 0U;

    if ((task5_controller.last_control_ms != 0U) &&
        ((uint32_t)(now_ms - task5_controller.last_control_ms) < BALL_CONTROL_PERIOD_MS))
    {
        return;
    }

    control_dt_ms = (task5_controller.last_control_ms == 0U) ? BALL_CONTROL_PERIOD_MS :
                    (uint32_t)(now_ms - task5_controller.last_control_ms);
    if (control_dt_ms > 50U) control_dt_ms = 50U;
    control_dt_s = control_dt_ms * 0.001f;
    task5_controller.last_control_ms = now_ms;

    Ball_Vision_GetSnapshot(&vision, now_ms);
    ball_control_status.vision_valid = vision.valid;
    ball_control_status.frame_age_ms = (vision.frame_count == 0U) ? 0xFFFFFFFFU :
                                       (uint32_t)(now_ms - vision.rx_ms);

    if (!vision.valid)
    {
        task5_controller.filtered_dx = 0.0f;
        task5_controller.filtered_speed = 0.0f;
        task5_controller.integral_px_s = 0.0f;
        task5_controller.target_angle_deg = level_angle_deg;
        task5_controller.command_angle_deg = level_angle_deg;
        task5_controller.last_frame_count = vision.frame_count;
        task5_controller.last_frame_ms = vision.rx_ms;
        task5_controller.initialized = 0U;

        ball_control_status.filtered_x = 0.0f;
        ball_control_status.filtered_speed = 0.0f;
        ball_control_status.error = 0.0f;
        ball_control_status.command_angle_deg = level_angle_deg;
        ball_control_status.p_term = 0.0f;
        ball_control_status.d_term = 0.0f;
        ball_control_status.i_term = 0.0f;
        ball_control_status.approach_speed_limit = 0.0f;
        ball_control_status.saturated = 0U;
        ball_control_status.braking = 0U;
        ball_control_status.speed_limited = 0U;
        ball_control_status.initialized = 0U;

        Ball_PID.target_val = task5_target_dx;
        Ball_PID.actual_val = 0.0f;
        Ball_PID.err = 0.0f;
        Ball_PID.output = 0.0f;
        BLDC_SetSingleTurnPos(BLDC_ADDR_Y, (uint16_t)(pendulum_base_angle + 0.5f));
        return;
    }

    if ((!task5_controller.initialized) ||
        (task5_controller.last_frame_count == 0U))
    {
        measured_dx = Ball_Clamp((float)vision.dx,
                                 -BALL_TASK5_DX_LIMIT_PX,
                                  BALL_TASK5_DX_LIMIT_PX);
        task5_controller.filtered_dx = measured_dx;
        task5_controller.filtered_speed = 0.0f;
        task5_controller.last_dx = (int16_t)measured_dx;
        task5_controller.last_frame_count = vision.frame_count;
        task5_controller.last_frame_ms = vision.rx_ms;
        task5_controller.initialized = 1U;
    }
    else if (vision.frame_count != task5_controller.last_frame_count)
    {
        uint32_t frame_dt_ms = (uint32_t)(vision.rx_ms - task5_controller.last_frame_ms);
        float frame_dt_s;
        float raw_speed;
        float previous_integral = task5_controller.integral_px_s;
        float integral_limit = BALL_TASK5_DX_I_TERM_LIMIT_DEG /
                               BALL_TASK5_DX_KI_DEG_PER_PX_S;

        if (frame_dt_ms < 5U) frame_dt_ms = 5U;
        if (frame_dt_ms > 200U) frame_dt_ms = 200U;
        frame_dt_s = frame_dt_ms * 0.001f;
        measured_dx = Ball_Clamp((float)vision.dx,
                                 -BALL_TASK5_DX_LIMIT_PX,
                                  BALL_TASK5_DX_LIMIT_PX);
        raw_speed = (measured_dx - (float)task5_controller.last_dx) / frame_dt_s;
        raw_speed = Ball_Clamp(raw_speed, -BALL_SPEED_LIMIT_PX_S, BALL_SPEED_LIMIT_PX_S);

        task5_controller.filtered_dx += BALL_TASK5_DX_FILTER_ALPHA *
                                        (measured_dx - task5_controller.filtered_dx);
        task5_controller.filtered_speed += BALL_TASK5_SPEED_FILTER_ALPHA *
                                           (raw_speed - task5_controller.filtered_speed);
        task5_controller.last_dx = (int16_t)measured_dx;
        task5_controller.last_frame_count = vision.frame_count;
        task5_controller.last_frame_ms = vision.rx_ms;
        error_dx = task5_controller.filtered_dx - task5_target_dx;

        if (fabsf(error_dx) <= BALL_TASK5_CENTER_DEAD_ZONE)
        {
            task5_controller.integral_px_s *=
                (ball_task5_control != 0U) ?
                BALL_TASK5_STANDALONE_CENTER_I_DECAY :
                BALL_TASK5_DX_CENTER_I_DECAY;
        }
        else if ((fabsf(error_dx) <= BALL_TASK5_DX_INTEGRAL_ZONE_PX) &&
                 ((fabsf(task5_controller.filtered_speed) <=
                   BALL_TASK5_DX_INTEGRAL_SPEED_MAX_PX_S) ||
                  ((task5_controller.integral_px_s * error_dx) < 0.0f)))
        {
            task5_controller.integral_px_s += error_dx * frame_dt_s;
            task5_controller.integral_px_s = Ball_Clamp(task5_controller.integral_px_s,
                                                        -integral_limit,
                                                         integral_limit);
        }
        else
        {
            task5_controller.integral_px_s *= BALL_TASK5_DX_OUTSIDE_I_DECAY;
        }

        i_term = BALL_TASK5_DX_KI_DEG_PER_PX_S * task5_controller.integral_px_s;
        p_term = Task5_PositionTerm(error_dx);
        d_term = Task5_SpeedTerm(task5_controller.filtered_speed);

        /* Do not accumulate farther into an angle limit. */
        if (((level_angle_deg - p_term - d_term - i_term) > BALL_ANGLE_MAX_DEG &&
             (error_dx < 0.0f)) ||
            ((level_angle_deg - p_term - d_term - i_term) < BALL_ANGLE_MIN_DEG &&
             (error_dx > 0.0f)))
        {
            task5_controller.integral_px_s = previous_integral;
        }
    }

    error_dx = task5_controller.filtered_dx - task5_target_dx;
    p_term = Task5_PositionTerm(error_dx);
    d_term = Task5_SpeedTerm(task5_controller.filtered_speed);
    i_term = Ball_Clamp(BALL_TASK5_DX_KI_DEG_PER_PX_S *
                       task5_controller.integral_px_s,
                       -BALL_TASK5_DX_I_TERM_LIMIT_DEG,
                        BALL_TASK5_DX_I_TERM_LIMIT_DEG);
    control_term = p_term + d_term + i_term;
    if ((ball_task4_control != 0U) && (step < 4) &&
        (fabsf(error_dx) > BALL_TASK5_CENTER_DEAD_ZONE))
    {
        /* Reduce drive after breakaway, then limit reverse braking by phase. */
        if ((error_dx > 0.0f) &&
            (task5_controller.filtered_speed <
             -BALL_TASK4_MOVING_SPEED_THRESHOLD_PX_S) &&
            (control_term > BALL_TASK4_OUTBOUND_MOVING_DRIVE_LIMIT_DEG))
        {
            control_term = BALL_TASK4_OUTBOUND_MOVING_DRIVE_LIMIT_DEG;
        }
        else if ((error_dx < 0.0f) &&
                 (task5_controller.filtered_speed >
                  BALL_TASK4_MOVING_SPEED_THRESHOLD_PX_S) &&
                 (control_term < -BALL_TASK4_RETURN_MOVING_DRIVE_LIMIT_DEG))
        {
            control_term = -BALL_TASK4_RETURN_MOVING_DRIVE_LIMIT_DEG;
        }

        if ((error_dx > 0.0f) &&
            (control_term < -BALL_TASK4_OUTBOUND_MAX_OPPOSING_DEG))
        {
            control_term = -BALL_TASK4_OUTBOUND_MAX_OPPOSING_DEG;
        }
        else if ((error_dx < 0.0f) &&
                 (control_term > BALL_TASK4_RETURN_MAX_OPPOSING_DEG))
        {
            control_term = BALL_TASK4_RETURN_MAX_OPPOSING_DEG;
        }
    }
    if ((ball_task4_control != 0U) && (ball_task4_return_phase != 0U))
    {
        control_term = Ball_Clamp(control_term,
                                  -BALL_TASK4_RETURN_CONTROL_LIMIT_DEG,
                                   BALL_TASK4_RETURN_CONTROL_LIMIT_DEG);
        if (((step == 4) ||
             (fabsf(error_dx) <= BALL_TASK5_CENTER_DEAD_ZONE)) &&
            (control_term > BALL_TASK4_RETURN_CAPTURE_MAX_OPPOSING_DEG))
        {
            control_term = BALL_TASK4_RETURN_CAPTURE_MAX_OPPOSING_DEG;
        }
    }
    task5_controller.target_angle_deg = level_angle_deg - control_term;
    if ((ball_task4_control != 0U) &&
        (ball_task4_return_phase == 0U) &&
        (step == 2) &&
        (error_dx > BALL_TASK5_CENTER_DEAD_ZONE) &&
        (error_dx < BALL_TASK4_OUTBOUND_BRAKE_COMPENSATION_ZONE_PX))
    {
        float brake_compensation_ratio =
            (BALL_TASK4_OUTBOUND_BRAKE_COMPENSATION_ZONE_PX - error_dx) /
            (BALL_TASK4_OUTBOUND_BRAKE_COMPENSATION_ZONE_PX -
             BALL_TASK5_CENTER_DEAD_ZONE);

        task5_controller.target_angle_deg +=
            BALL_TASK4_OUTBOUND_BRAKE_COMPENSATION_MAX_DEG *
            Ball_Clamp(brake_compensation_ratio, 0.0f, 1.0f);
    }
    if ((ball_task4_control != 0U) &&
        (ball_task4_return_phase != 0U) &&
        (step == 3) &&
        (error_dx < -BALL_TASK5_CENTER_DEAD_ZONE))
    {
        float return_compensation_ratio =
            (fabsf(error_dx) - BALL_TASK5_CENTER_DEAD_ZONE) /
            (BALL_TASK4_RETURN_COMPENSATION_FADE_ZONE_PX -
             BALL_TASK5_CENTER_DEAD_ZONE);

        task5_controller.target_angle_deg +=
            BALL_TASK4_RETURN_TRAVEL_COMPENSATION_DEG *
            Ball_Clamp(return_compensation_ratio, 0.0f, 1.0f);
    }
    if (ball_task2_control != 0U)
    {
        task5_controller.target_angle_deg += task2_ball_ff_angle_deg;
    }
    if ((task5_controller.target_angle_deg < BALL_ANGLE_MIN_DEG) ||
        (task5_controller.target_angle_deg > BALL_ANGLE_MAX_DEG))
    {
        saturation = 1U;
    }
    task5_controller.target_angle_deg = Ball_Clamp(task5_controller.target_angle_deg,
                                                   BALL_ANGLE_MIN_DEG,
                                                   BALL_ANGLE_MAX_DEG);

    max_step = ((ball_task4_control != 0U) ?
                BALL_TASK4_COMMAND_SLEW_DEG_S :
                BALL_TASK5_COMMAND_SLEW_DEG_S) * control_dt_s;
    task5_controller.command_angle_deg = Ball_Slew(task5_controller.command_angle_deg,
                                                    task5_controller.target_angle_deg,
                                                    max_step,
                                                    &saturation);

    ball_control_status.filtered_x = task5_controller.filtered_dx;
    ball_control_status.filtered_speed = task5_controller.filtered_speed;
    ball_control_status.error = error_dx;
    ball_control_status.command_angle_deg = task5_controller.command_angle_deg;
    ball_control_status.p_term = p_term;
    ball_control_status.d_term = d_term;
    ball_control_status.i_term = i_term;
    ball_control_status.approach_speed_limit = 0.0f;
    ball_control_status.saturated = saturation;
    ball_control_status.braking = 0U;
    ball_control_status.speed_limited = 0U;
    ball_control_status.initialized = 1U;

    Ball_PID.target_val = task5_target_dx;
    Ball_PID.actual_val = task5_controller.filtered_dx;
    Ball_PID.err = task5_target_dx - task5_controller.filtered_dx;
    Ball_PID.output = level_angle_deg - task5_controller.command_angle_deg;

    BLDC_SetSingleTurnPos(BLDC_ADDR_Y,
                          (uint16_t)(task5_controller.command_angle_deg * 10.0f + 0.5f));
}

void Ball_Stabilize_Control(void)
{
    BallVisionSnapshot vision;
    uint32_t now_ms = (uint32_t)tick_ms;
    uint32_t control_dt_ms;
    float control_dt_s;
    float level_angle_deg = pendulum_base_angle * 0.1f;
    float desired_angle_deg;
    float max_step;
    float measurement;
    float dead_zone;
    uint8_t saturation = 0U;

    if (task5_active != 0U)
    {
        Task5_Control();
        return;
    }

    if ((ball_controller.last_control_ms != 0U) &&
        ((uint32_t)(now_ms - ball_controller.last_control_ms) < BALL_CONTROL_PERIOD_MS))
    {
        return;
    }

    control_dt_ms = (ball_controller.last_control_ms == 0U) ? BALL_CONTROL_PERIOD_MS :
                    (uint32_t)(now_ms - ball_controller.last_control_ms);
    if (control_dt_ms > 50U) control_dt_ms = 50U;
    control_dt_s = control_dt_ms * 0.001f;
    ball_controller.last_control_ms = now_ms;
    max_step = BALL_COMMAND_ACCEL_SLEW_DEG_S * control_dt_s;

    Ball_Vision_GetSnapshot(&vision, now_ms);
    measurement = vision.x;
    dead_zone = ball_task5_control ? BALL_TASK5_CENTER_DEAD_ZONE : BALL_DEAD_ZONE;
    ball_control_status.vision_valid = vision.valid;
    ball_control_status.frame_age_ms = (vision.frame_count == 0U) ? 0xFFFFFFFFU :
                                       (uint32_t)(now_ms - vision.rx_ms);

    if (!vision.valid)
    {
        ball_controller.has_measurement = 0U;
        ball_controller.filtered_x = 0.0f;
        ball_controller.filtered_speed = 0.0f;
        ball_controller.integral_px_s = 0.0f;
        ball_controller.last_frame_count = vision.frame_count;
        ball_controller.last_frame_ms = vision.rx_ms;
        desired_angle_deg = level_angle_deg;
        ball_controller.command_angle_deg = Ball_Slew(ball_controller.command_angle_deg,
                                                       desired_angle_deg, max_step, &saturation);

        ball_control_status.filtered_x = 0.0f;
        ball_control_status.filtered_speed = 0.0f;
        ball_control_status.error = 0.0f;
        ball_control_status.p_term = 0.0f;
        ball_control_status.d_term = 0.0f;
        ball_control_status.i_term = 0.0f;
        ball_control_status.approach_speed_limit = 0.0f;
        ball_control_status.command_angle_deg = ball_controller.command_angle_deg;
        ball_control_status.saturated = saturation;
        ball_control_status.braking = 0U;
        ball_control_status.speed_limited = 0U;
        ball_control_status.initialized = 0U;

        BLDC_SetSingleTurnPos(BLDC_ADDR_Y,
                              (uint16_t)(ball_controller.command_angle_deg * 10.0f + 0.5f));
        return;
    }

    if ((!ball_controller.has_measurement) ||
        (ball_controller.last_frame_count == 0U))
    {
        ball_controller.filtered_x = measurement;
        ball_controller.filtered_speed = 0.0f;
        ball_controller.last_raw_x = measurement;
        ball_controller.last_frame_count = vision.frame_count;
        ball_controller.last_frame_ms = vision.rx_ms;
        ball_controller.has_measurement = 1U;
    }
    else if (vision.frame_count != ball_controller.last_frame_count)
    {
        uint32_t frame_dt_ms = (uint32_t)(vision.rx_ms - ball_controller.last_frame_ms);
        float frame_dt_s;
        float raw_speed;

        if (frame_dt_ms < 5U) frame_dt_ms = 5U;
        if (frame_dt_ms > 200U) frame_dt_ms = 200U;
        frame_dt_s = frame_dt_ms * 0.001f;
        raw_speed = (measurement - ball_controller.last_raw_x) / frame_dt_s;
        raw_speed = Ball_Clamp(raw_speed, -BALL_SPEED_LIMIT_PX_S, BALL_SPEED_LIMIT_PX_S);

        ball_controller.filtered_x += BALL_POSITION_ALPHA *
                                      (measurement - ball_controller.filtered_x);
        ball_controller.filtered_speed += BALL_SPEED_ALPHA *
                                          (raw_speed - ball_controller.filtered_speed);
        ball_controller.last_raw_x = measurement;
        ball_controller.last_frame_count = vision.frame_count;
        ball_controller.last_frame_ms = vision.rx_ms;
    }

    {
        float error = ball_controller.filtered_x - ball_target_x;
        float abs_error = fabsf(error);
        float abs_speed = fabsf(ball_controller.filtered_speed);
        float p_error = (abs_error <= dead_zone) ? 0.0f : error;
        float p_term;
        float d_term;
        float i_term;
        float desired_speed = 0.0f;
        float speed_error;
        float static_correction = 0.0f;
        float trajectory_error;
        float approach_speed_max;
        float brake_accel;
        float speed_kp;
        float correction;
        float current_correction;
        uint8_t braking = 0U;
        uint8_t speed_limited = 0U;

        if ((ball_controller.last_error * error < 0.0f) &&
            (abs_speed > BALL_INTEGRAL_SPEED_MAX_PX_S))
        {
            ball_controller.integral_px_s *= 0.25f;
        }

        if ((abs_error > dead_zone) &&
            (abs_error <= (ball_task5_control ? BALL_TASK5_INTEGRAL_ZONE_PX :
                                               BALL_INTEGRAL_ZONE_PX)) &&
            (abs_speed <= (ball_task5_control ? BALL_TASK5_INTEGRAL_SPEED_MAX_PX_S :
                                             BALL_INTEGRAL_SPEED_MAX_PX_S)))
        {
            ball_controller.integral_px_s += error * control_dt_s;
        }
        else if ((abs_error > (ball_task5_control ? BALL_TASK5_INTEGRAL_ZONE_PX :
                                                  BALL_INTEGRAL_ZONE_PX)) ||
                 (abs_speed > (ball_task5_control ? BALL_TASK5_INTEGRAL_SPEED_MAX_PX_S :
                                                BALL_INTEGRAL_SPEED_MAX_PX_S)))
        {
            ball_controller.integral_px_s *= 0.98f;
        }
        ball_controller.last_error = error;

        if (ball_task5_control)
        {
            if (ball_task4_control)
            {
                approach_speed_max = ball_task4_return_phase ?
                                     BALL_TASK4_RETURN_MAX_SPEED_PX_S :
                                     BALL_TASK4_OUTBOUND_MAX_SPEED_PX_S;
                brake_accel = ball_task4_return_phase ?
                              BALL_TASK4_RETURN_BRAKE_ACCEL_PX_S2 :
                              BALL_TASK4_OUTBOUND_BRAKE_ACCEL_PX_S2;
            }
            else
            {
                approach_speed_max = BALL_TASK5_MAX_APPROACH_SPEED_PX_S;
                brake_accel = BALL_TASK5_BRAKE_ACCEL_PX_S2;
            }
            speed_kp = BALL_TASK5_SPEED_KP_DEG_PER_PX_S;
            if (abs_error <= dead_zone)
            {
                /* Do not let the approach integral push the ball through the target. */
                ball_controller.integral_px_s *= 0.90f;
            }
            if (abs_error > dead_zone)
            {
                float guard_target = ball_target_x +
                                     ((error > 0.0f) ? BALL_TASK5_APPROACH_GUARD_PX :
                                                       -BALL_TASK5_APPROACH_GUARD_PX);
                float desired_speed_magnitude = sqrtf(2.0f * brake_accel *
                                                      fabsf(ball_controller.filtered_x - guard_target));

                desired_speed_magnitude = Ball_Clamp(desired_speed_magnitude,
                                                     0.0f,
                                                     approach_speed_max);
                if (ball_task4_control &&
                    (abs_error <= BALL_TASK4_TERMINAL_PROFILE_ZONE_PX))
                {
                    float terminal_speed_limit =
                        BALL_TASK4_TERMINAL_SPEED_BIAS_PX_S +
                        BALL_TASK4_TERMINAL_SPEED_PER_PX * abs_error;

                    desired_speed_magnitude = Ball_Clamp(desired_speed_magnitude,
                                                         0.0f,
                                                         terminal_speed_limit);
                }
                trajectory_error = ball_controller.filtered_x - guard_target;
                desired_speed = (trajectory_error > 0.0f) ? -desired_speed_magnitude :
                                                             desired_speed_magnitude;

                if (ball_task4_control && ball_task4_return_phase &&
                    (desired_speed > 0.0f))
                {
                    if (abs_error > BALL_TASK4_RETURN_CRUISE_ZONE_PX)
                    {
                        desired_speed = BALL_TASK4_RETURN_MAX_SPEED_PX_S;
                    }
                    else
                    {
                        desired_speed = BALL_TASK4_RETURN_SPEED_PER_PX *
                                        (abs_error - dead_zone);
                    }
                }
            }
            speed_error = ball_controller.filtered_speed - desired_speed;
            if (ball_task4_control && (abs_error <= BALL_TASK4_SETTLE_ZONE_PX))
            {
                speed_kp = BALL_TASK4_SETTLE_SPEED_KP_DEG_PER_PX_S;
            }
            p_term = Ball_Clamp(speed_kp * speed_error,
                                -BALL_TASK5_SPEED_TERM_LIMIT_DEG,
                                 BALL_TASK5_SPEED_TERM_LIMIT_DEG);
            d_term = 0.0f;
            ball_controller.integral_px_s = Ball_Clamp(
                ball_controller.integral_px_s,
                -BALL_TASK5_INTEGRAL_TERM_LIMIT_DEG / BALL_TASK5_KI_DEG_PER_PX_S,
                 BALL_TASK5_INTEGRAL_TERM_LIMIT_DEG / BALL_TASK5_KI_DEG_PER_PX_S);
            i_term = Ball_Clamp(BALL_TASK5_KI_DEG_PER_PX_S * ball_controller.integral_px_s,
                                -BALL_TASK5_INTEGRAL_TERM_LIMIT_DEG,
                                 BALL_TASK5_INTEGRAL_TERM_LIMIT_DEG);
            if ((abs_error > dead_zone) &&
                (abs_error <= BALL_TASK5_STATIC_POSITION_ZONE_PX) &&
                (abs_speed < BALL_TASK5_STATIC_SPEED_MAX_PX_S))
            {
                float static_magnitude = BALL_TASK5_STATIC_CORRECTION_BASE_DEG +
                                         BALL_TASK5_STATIC_CORRECTION_PER_PX *
                                         (abs_error - dead_zone);

                static_magnitude = Ball_Clamp(static_magnitude,
                                               BALL_TASK5_STATIC_CORRECTION_BASE_DEG,
                                               BALL_TASK5_STATIC_CORRECTION_LIMIT_DEG);
                static_correction = (error > 0.0f) ? static_magnitude : -static_magnitude;

            }

            /* On the hinged (-X) side, only release this extra tilt after the
             * ball has reached most of its planned return speed.  A pure
             * absolute-speed check lets camera noise disable it while stuck. */
            if ((ball_pixel_target_control == 0U) &&
                ((ball_controller.filtered_x - BALL_CAMERA_CENTER_X) < 0.0f) &&
                ((BALL_CAMERA_CENTER_X - ball_controller.filtered_x) >=
                 BALL_TASK5_NEGATIVE_BREAKAWAY_MIN_PX) &&
                ((BALL_CAMERA_CENTER_X - ball_controller.filtered_x) <=
                 BALL_TASK5_NEGATIVE_BREAKAWAY_MAX_PX) &&
                (desired_speed > 0.0f) &&
                (ball_controller.filtered_speed <
                 (desired_speed * BALL_TASK5_NEGATIVE_BREAKAWAY_SPEED_RATIO)))
            {
                static_correction -= BALL_TASK5_NEGATIVE_BREAKAWAY_DEG;
            }

            /* Retain enough +X drive to overcome rolling friction, increase
             * it while below planned speed, and fade it before capture. */
            if ((ball_pixel_target_control != 0U) &&
                (error < -dead_zone) &&
                (desired_speed > 0.0f))
            {
                float assist_magnitude;
                float assist_hold_ratio;
                float assist_position_ratio;
                float assist_speed_ratio;
                float assist_speed_reference = desired_speed;

                if (assist_speed_reference <
                    BALL_PIXEL_POSITIVE_RETURN_SPEED_FLOOR_PX_S)
                {
                    assist_speed_reference =
                        BALL_PIXEL_POSITIVE_RETURN_SPEED_FLOOR_PX_S;
                }
                assist_position_ratio = Ball_Clamp(
                    (abs_error - dead_zone) /
                    (BALL_PIXEL_POSITIVE_RETURN_FADE_ZONE_PX - dead_zone),
                    0.0f,
                    1.0f);
                assist_speed_ratio = Ball_Clamp(
                    (desired_speed - ball_controller.filtered_speed) /
                    assist_speed_reference,
                    0.0f,
                    1.0f);
                assist_hold_ratio = Ball_Clamp(
                    (desired_speed +
                     BALL_PIXEL_POSITIVE_RETURN_HOLD_RELEASE_PX_S -
                     ball_controller.filtered_speed) /
                    BALL_PIXEL_POSITIVE_RETURN_HOLD_RELEASE_PX_S,
                    0.0f,
                    1.0f);
                assist_magnitude =
                    BALL_PIXEL_POSITIVE_RETURN_ASSIST_HOLD_DEG *
                    assist_hold_ratio +
                    (BALL_PIXEL_POSITIVE_RETURN_ASSIST_MAX_DEG -
                     BALL_PIXEL_POSITIVE_RETURN_ASSIST_HOLD_DEG) *
                    assist_speed_ratio;
                static_correction -= assist_position_ratio * assist_magnitude;
            }

            /* Apply a smaller continuous drive while returning in -X. */
            if ((ball_pixel_target_control != 0U) &&
                (error > dead_zone) &&
                (desired_speed < 0.0f))
            {
                float assist_magnitude;
                float assist_hold_ratio;
                float assist_position_ratio;
                float assist_speed_ratio;
                float desired_speed_magnitude = -desired_speed;
                float return_speed = -ball_controller.filtered_speed;
                float assist_speed_reference = desired_speed_magnitude;

                if (assist_speed_reference <
                    BALL_PIXEL_NEGATIVE_RETURN_SPEED_FLOOR_PX_S)
                {
                    assist_speed_reference =
                        BALL_PIXEL_NEGATIVE_RETURN_SPEED_FLOOR_PX_S;
                }
                assist_position_ratio = Ball_Clamp(
                    (abs_error - dead_zone) /
                    (BALL_PIXEL_NEGATIVE_RETURN_FADE_ZONE_PX - dead_zone),
                    0.0f,
                    1.0f);
                assist_speed_ratio = Ball_Clamp(
                    (ball_controller.filtered_speed - desired_speed) /
                    assist_speed_reference,
                    0.0f,
                    1.0f);
                assist_hold_ratio = Ball_Clamp(
                    (desired_speed_magnitude +
                     BALL_PIXEL_NEGATIVE_RETURN_HOLD_RELEASE_PX_S +
                     ball_controller.filtered_speed) /
                    BALL_PIXEL_NEGATIVE_RETURN_HOLD_RELEASE_PX_S,
                    0.0f,
                    1.0f);
                assist_magnitude =
                    BALL_PIXEL_NEGATIVE_RETURN_ASSIST_HOLD_DEG *
                    assist_hold_ratio +
                    (BALL_PIXEL_NEGATIVE_RETURN_ASSIST_MAX_DEG -
                     BALL_PIXEL_NEGATIVE_RETURN_ASSIST_HOLD_DEG) *
                    assist_speed_ratio;
                static_correction += assist_position_ratio * assist_magnitude;

                /* The generic static-friction term stops at 20 px/s.  Carry
                 * it forward continuously until planned speed is reached so
                 * the rail does not toggle while breaking away near X=770. */
                if ((return_speed >= BALL_TASK5_STATIC_SPEED_MAX_PX_S) &&
                    (desired_speed_magnitude > BALL_TASK5_STATIC_SPEED_MAX_PX_S))
                {
                    float released_static_magnitude =
                        BALL_TASK5_STATIC_CORRECTION_BASE_DEG +
                        BALL_TASK5_STATIC_CORRECTION_PER_PX *
                        (abs_error - dead_zone);
                    float released_static_ratio = Ball_Clamp(
                        (desired_speed_magnitude - return_speed) /
                        (desired_speed_magnitude -
                         BALL_TASK5_STATIC_SPEED_MAX_PX_S),
                        0.0f,
                        1.0f);

                    released_static_magnitude = Ball_Clamp(
                        released_static_magnitude,
                        BALL_TASK5_STATIC_CORRECTION_BASE_DEG,
                        BALL_TASK5_STATIC_CORRECTION_LIMIT_DEG);
                    static_correction +=
                        released_static_magnitude * released_static_ratio;
                }
            }

            /* Task4 has two immediate waypoints.  Keep the rail tilted until
             * the ball actually reaches its planned speed in either direction. */
            if (ball_task4_control &&
                (abs_error > BALL_TASK4_SETTLE_ZONE_PX) &&
                (((desired_speed > 0.0f) &&
                  (ball_controller.filtered_speed <
                   (desired_speed * BALL_TASK4_ASSIST_SPEED_RATIO))) ||
                 ((desired_speed < 0.0f) &&
                  (ball_controller.filtered_speed >
                   (desired_speed * BALL_TASK4_ASSIST_SPEED_RATIO)))))
            {
                if (desired_speed > 0.0f)
                {
                    /* Returning toward +X needs more tilt after crossing center. */
                    static_correction -=
                        ((ball_controller.filtered_x >=
                          (BALL_CAMERA_CENTER_X - BALL_TASK5_NEGATIVE_BREAKAWAY_MIN_PX)) ?
                         BALL_TASK4_POSITIVE_ASSIST_AFTER_CENTER_DEG :
                         BALL_TASK4_POSITIVE_ASSIST_NEGATIVE_SIDE_DEG);
                }
                else
                {
                    /* The first, center-to--210 leg was slightly too fast. */
                    static_correction += BALL_TASK4_NEGATIVE_ASSIST_DEG;
                }
            }

            /* Keep the difficult +X return continuous until terminal capture starts. */
            if (ball_task4_control && (desired_speed > 0.0f) &&
                (abs_error > BALL_TASK4_SETTLE_ZONE_PX) &&
                (ball_controller.filtered_x >=
                 (BALL_CAMERA_CENTER_X - BALL_TASK5_NEGATIVE_BREAKAWAY_MIN_PX)) &&
                (ball_controller.filtered_speed < desired_speed))
            {
                static_correction -= BALL_TASK4_POSITIVE_CRUISE_DEG;
            }

            if (ball_task4_control && (desired_speed > 0.0f) &&
                (abs_error > BALL_TASK4_SETTLE_ZONE_PX) &&
                (ball_controller.filtered_x >=
                 (BALL_CAMERA_CENTER_X - BALL_TASK5_NEGATIVE_BREAKAWAY_MIN_PX)))
            {
                static_correction -= BALL_TASK4_POSITIVE_CRUISE_BASE_DEG;
            }

            /* Final +210 capture: retain a small forward bias even when the
             * camera reports a slow, nonzero speed that masks static friction. */
            if (ball_task4_control && (desired_speed > 0.0f) &&
                (abs_error > dead_zone) &&
                (abs_error <= BALL_TASK4_SETTLE_ZONE_PX) &&
                (ball_controller.filtered_speed < desired_speed))
            {
                static_correction -= BALL_TASK4_FINAL_POSITIVE_BIAS_DEG;
            }

            /* Prevent a slow or noisy speed estimate from making the return
             * phase stop short of +210.  This term fades to zero at target. */
            if (ball_task4_control && ball_task4_return_phase &&
                (abs_error > dead_zone) &&
                (abs_error <= BALL_TASK4_SETTLE_ZONE_PX))
            {
                static_correction += Ball_Clamp(
                    BALL_TASK4_RETURN_POSITION_KP_DEG_PER_PX * error,
                    -BALL_TASK4_RETURN_POSITION_TERM_LIMIT_DEG,
                     BALL_TASK4_RETURN_POSITION_TERM_LIMIT_DEG);
            }
            speed_limited = (abs_speed > fabsf(desired_speed)) ? 1U : 0U;
        }
        else
        {
            ball_controller.integral_px_s = Ball_Clamp(
                ball_controller.integral_px_s,
                -BALL_INTEGRAL_TERM_LIMIT_DEG / BALL_KI_DEG_PER_PX_S,
                 BALL_INTEGRAL_TERM_LIMIT_DEG / BALL_KI_DEG_PER_PX_S);
            p_term = Ball_Clamp(BALL_KP_DEG_PER_PX * p_error,
                                -BALL_POSITION_TERM_LIMIT_DEG,
                                 BALL_POSITION_TERM_LIMIT_DEG);
            if (abs_speed < BALL_SPEED_DEADBAND_PX_S)
            {
                d_term = 0.0f;
            }
            else
            {
                d_term = Ball_Clamp(k_vel_ff * ball_controller.filtered_speed,
                                    -BALL_SPEED_TERM_LIMIT_DEG,
                                     BALL_SPEED_TERM_LIMIT_DEG);
            }
            i_term = Ball_Clamp(BALL_KI_DEG_PER_PX_S * ball_controller.integral_px_s,
                                -BALL_INTEGRAL_TERM_LIMIT_DEG,
                                 BALL_INTEGRAL_TERM_LIMIT_DEG);
        }
        correction = p_term + d_term + i_term + static_correction;

        // Angle up moves X up, so positive position or speed correction lowers angle.
        desired_angle_deg = level_angle_deg - correction;
        if (ball_task2_control != 0U)
        {
            desired_angle_deg += task2_ball_ff_angle_deg;
        }
        if ((desired_angle_deg < BALL_ANGLE_MIN_DEG) ||
            (desired_angle_deg > BALL_ANGLE_MAX_DEG))
        {
            saturation |= 1U;
        }
        desired_angle_deg = Ball_Clamp(desired_angle_deg,
                                       BALL_ANGLE_MIN_DEG, BALL_ANGLE_MAX_DEG);

        current_correction = level_angle_deg - ball_controller.command_angle_deg;
        if ((fabsf(current_correction) > 0.2f) &&
            ((ball_task4_control && ((current_correction * correction) <= 0.0f)) ||
             ((error * ball_controller.filtered_speed < 0.0f) &&
              (((current_correction * correction) <= 0.0f) ||
               (fabsf(correction) < fabsf(current_correction))))))
        {
            braking = 1U;
        }
        max_step = (braking ? BALL_COMMAND_BRAKE_SLEW_DEG_S :
                               BALL_COMMAND_ACCEL_SLEW_DEG_S) * control_dt_s;
        ball_controller.command_angle_deg = Ball_Slew(ball_controller.command_angle_deg,
                                                       desired_angle_deg, max_step, &saturation);

        ball_control_status.filtered_x = ball_controller.filtered_x;
        ball_control_status.filtered_speed = ball_controller.filtered_speed;
        ball_control_status.error = error;
        ball_control_status.p_term = p_term;
        ball_control_status.d_term = d_term;
        ball_control_status.i_term = i_term;
        ball_control_status.approach_speed_limit = fabsf(desired_speed);
        ball_control_status.command_angle_deg = ball_controller.command_angle_deg;
        ball_control_status.saturated = saturation;
        ball_control_status.braking = braking;
        ball_control_status.speed_limited = speed_limited;
        ball_control_status.initialized = 1U;

        Ball_PID.target_val = ball_target_x;
        Ball_PID.actual_val = ball_controller.filtered_x;
        Ball_PID.err = -error;
        Ball_PID.output = level_angle_deg - ball_controller.command_angle_deg;
    }

    BLDC_SetSingleTurnPos(BLDC_ADDR_Y,
                          (uint16_t)(ball_controller.command_angle_deg * 10.0f + 0.5f));
}
