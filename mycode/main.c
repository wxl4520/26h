/*
 * Copyright (c) 2021, Texas Instruments Incorporated
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * *  Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *
 * *  Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * *  Neither the name of Texas Instruments Incorporated nor the names of
 *    its contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS;
 * OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR
 * OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
 * EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */
#include "ti_msp_dl_config.h"
#include "main.h"

#include "oled_hardware_i2c.h"
#include "mytask.h"

int main(void)
{
    uint32_t next_key_ms;
    uint32_t next_feedback_ms;
    uint32_t next_oled_ms;
    uint8_t oled_page = 0U;

    SYSCFG_DL_init();
    SysTick_Init();
    OLED_Init();
    Interrupt_Init();
    Encoder_Init();
    PID_Init();
    Motor_Init();
    UART_IDLE_Init();
    Flag.gyro_mode = 1U;
    Gyro_Init();
    
    BLDC_Init();
    BLDC_Enable(BLDC_ADDR_Y);
    BLDC_SetMode(BLDC_ADDR_Y, BLDC_MODE_SINGLE_DIRECT);
    BLDC_SetSpeed(BLDC_ADDR_Y, 35);
    BLDC_SetAccel(BLDC_ADDR_Y, 120);
    BLDC_SetSingleTurnPos(BLDC_ADDR_Y, BALL_LEVEL_POSITION_X10);
    Task_ResetState();

    NVIC_EnableIRQ(TIMER_0_INST_INT_IRQN);
    DL_TimerG_startCounter(TIMER_0_INST);

    next_key_ms = (uint32_t)tick_ms;
    next_feedback_ms = (uint32_t)tick_ms;
    next_oled_ms = (uint32_t)tick_ms;

    while (1)
    {
        uint32_t now_ms = (uint32_t)tick_ms;

        if ((int32_t)(now_ms - next_key_ms) >= 0)
        {
            next_key_ms = now_ms + 10U;
            KEY_Scan();
            GrayState();

            if (KEY_GetFlag(KEY4))
            {
                oled_page ^= 1U;
                if (oled_page != 0U)
                {
                    ParamPage_Enter();
                }
                OLED_Clear();
            }

            if (oled_page == 0U)
            {
                if (KEY_GetFlag(KEY0))
                {
                    Task_StopAll();
                    if (++Param.Key0num > 6U) Param.Key0num = 0U;
                    if ((Param.Key0num == 5U) && (Param.Key1num == 0U))
                    {
                        Task5_EnterCalibration();
                    }
                }
                if (KEY_GetFlag(KEY1))
                {
                    Task_StopAll();
                    if (++Param.Key1num >= 2U) Param.Key1num = 0U;
                }
                if (KEY_GetFlag(KEY2))
                {
                    Param.Key1num = 0U;
                    Task_StopAll();
                    y_angle_target += 2;
                    if (y_angle_target > 359) y_angle_target = 0;

                    if (Param.Key2num == 0U)
                    {
                        BLDC_Enable(BLDC_ADDR_Y);
                        BLDC_SetMode(BLDC_ADDR_Y, BLDC_MODE_SINGLE_DIRECT);
                        BLDC_SetSpeed(BLDC_ADDR_Y, 80);
                    }
                    BLDC_SetSingleTurnPos(BLDC_ADDR_Y,
                                          (uint16_t)y_angle_target * 10U);
                    Param.Key2num++;
                }
                if (KEY_GetFlag(KEY3))
                {
                    if (Param.Key1num == 0U)
                    {
                        Task5_AdjustLevelAngle(-1);
                    }
                    else
                    {
                        k_vel_ff += 0.0002f;
                        if (k_vel_ff > 0.0200f) k_vel_ff = 0.0200f;
                    }
                }
            }
            else
            {
                if (KEY_GetFlag(KEY0))
                {
                    ParamPage_SelectNext();
                }
                if (KEY_GetFlag(KEY1))
                {
                    ParamPage_Adjust(0.2f);
                }
                if (KEY_GetFlag(KEY2))
                {
                    ParamPage_Adjust(-0.2f);
                }
                if (KEY_GetFlag(KEY3))
                {
                    if ((Param.Key1num == 1U) &&
                        ((Param.Key0num == 2U) ||
                         (Param.Key0num == 3U)))
                    {
                        TaskCar_RequestStart();
                    }
                }
            }
        }

        Task_RuntimeUpdate(now_ms);

        if (Param.Key1num == 1U)
        {
            switch (Param.Key0num)
            {
                case 1: task1(); break;
                case 2: task2(); break;
                case 3: task3(); break;
                case 4: task4(); break;
                case 5: task5(); break;
                case 6: task6(); break;
                default: break;
            }
        }

        if (ball_control_tick != 0U)
        {
            uint32_t primask = __get_PRIMASK();
            uint8_t run_ball;

            __disable_irq();
            run_ball = ball_control_tick;
            ball_control_tick = 0U;
            if (primask == 0U) __enable_irq();

            if ((run_ball != 0U) && (Flag.Ball != 0U))
            {
                Ball_Stabilize_Control();
            }
        }

        if ((int32_t)(now_ms - next_feedback_ms) >= 0)
        {
            next_feedback_ms = now_ms + 50U;
            BLDC_RequestFeedback(BLDC_ADDR_Y, BLDC_FB_MECH_ANGLE);
        }

        if ((int32_t)(now_ms - next_oled_ms) >= 0)
        {
            next_oled_ms = now_ms + 100U;
            if (oled_page == 0U)
            {
                OLED_show();
            }
            else
            {
                param_show();
            }
        }
    }
}
