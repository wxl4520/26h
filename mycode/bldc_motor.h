/**
 * @file    bldc_motor.h
 * @brief   轮趣 F32C 无刷电机 UART 通信驱动（二自由度云台）
 * @note    使用 UART2 (BLDC_motor_INST): PB15(TX) / PB16(RX), 115200 8N1
 *          协议帧格式: 7A Addr Func DATA[N] BCC 7B
 *          BCC = 0x7A ^ Addr ^ Func ^ DATA[0] ^ ... ^ DATA[N]
 *
 *          云台电机地址: X轴=1, Y轴=2
 *          控制流程: 使能 → 选择模式 → 发送速度 → (位置模式)发送目标角度
 */

#ifndef __BLDC_MOTOR_H
#define __BLDC_MOTOR_H

#include "ti_msp_dl_config.h"
#include <stdint.h>

/* ==================== 帧协议常量 ==================== */
#define BLDC_FRAME_HEADER       0x7AU   /* 帧头 */
#define BLDC_FRAME_TAIL         0x7BU   /* 帧尾 */

/* 电机地址 */
#define BLDC_ADDR_X             0x0BU   /* X轴电机 = 11 */
#define BLDC_ADDR_Y             0x02U   /* Y轴电机 = 2 */
#define BLDC_ADDR_BROADCAST     0xFFU   /* 广播地址 */

/* ==================== 功能码 ==================== */
#define BLDC_FUNC_SET_MODE      0x00U   /* 选择控制模式 */
#define BLDC_FUNC_SET_SPEED     0x01U   /* 速度控制 */
#define BLDC_FUNC_MULTI_POS     0x02U   /* 多圈绝对角度控制 */
#define BLDC_FUNC_SINGLE_POS    0x03U   /* 单圈绝对角度控制 */
#define BLDC_FUNC_DISABLE       0x05U   /* 失能电机 */
#define BLDC_FUNC_ENABLE        0x06U   /* 使能电机 */
#define BLDC_FUNC_SET_ACCEL     0x07U   /* 加速度控制 */
#define BLDC_FUNC_SAVE_PARAMS   0x08U   /* 保存参数（掉电保存） */
#define BLDC_FUNC_CLEAR_ANGLE   0x09U   /* 多圈角度清零 */
#define BLDC_FUNC_SET_ZERO      0x0AU   /* 单圈绝对角度设零点 */
#define BLDC_FUNC_FACTORY_RST   0x0BU   /* 恢复出厂设置 */
#define BLDC_FUNC_SET_ADDR      0x0DU   /* 地址设置 */
#define BLDC_FUNC_GET_FEEDBACK  0x0EU   /* 数据反馈请求 */

/* ==================== 控制模式 ==================== */
#define BLDC_MODE_SPEED             0x0000U  /* 速度模式 */
#define BLDC_MODE_MULTI_T           0x0001U  /* 多圈位置（T型轨迹规划） */
#define BLDC_MODE_SINGLE_T          0x0002U  /* 单圈绝对位置（T型轨迹规划） */
#define BLDC_MODE_MULTI_DIRECT      0x0003U  /* 多圈位置（直通模式） */
#define BLDC_MODE_SINGLE_DIRECT     0x0004U  /* 单圈绝对位置（直通模式） */

/* ==================== 反馈数据类型 ==================== */
#define BLDC_FB_SPEED           0x00U   /* 速度反馈 */
#define BLDC_FB_TOTAL_ANGLE     0x01U   /* 电机转过总角度 */
#define BLDC_FB_MECH_ANGLE      0x02U   /* 机械角度 */
#define BLDC_FB_ACCEL           0x03U   /* 加速度 */
#define BLDC_FB_VOLTAGE         0x04U   /* 母线电压 */

/* ==================== 接收缓冲区 ==================== */
#define BLDC_RX_BUF_SIZE        16U     /* 接收缓冲区（最大帧约9字节） */

/* ==================== 接收状态机 ==================== */
typedef enum {
    BLDC_STATE_WAIT_HEADER = 0,   /* 等待帧头 0x7A */
    BLDC_STATE_WAIT_ADDR,         /* 等待地址 */
    BLDC_STATE_WAIT_FUNC,         /* 等待功能码 */
    BLDC_STATE_WAIT_DATA,         /* 接收数据区 */
    BLDC_STATE_WAIT_BCC,          /* 等待 BCC 校验 */
    BLDC_STATE_WAIT_TAIL          /* 等待帧尾 0x7B */
} BLDC_RxState_t;

/* ==================== 电机数据结构 ==================== */
typedef struct {
    int16_t  speed;         /* 实时转速 RPM（有符号） */
    int32_t  total_angle;   /* 转过总角度 ×10 */
    int16_t  mech_angle;    /* 机械角度 ×10 (0~3599) */
    int16_t  accel;         /* 加速度 转/s² */
    uint16_t voltage;       /* 母线电压 ×100（如 1200 = 12.00V） */
    uint8_t  updated;       /* 数据更新标志: 0=无新数据, 1=有新数据 */
} BLDC_MotorData_t;

/* ==================== 全局变量 ==================== */
extern BLDC_MotorData_t bldc_motor_x;   /* X轴电机数据 */
extern BLDC_MotorData_t bldc_motor_y;   /* Y轴电机数据 */

/* ==================== 函数声明 ==================== */

/**
 * @brief  BLDC 驱动初始化：清中断、排空 RX FIFO、使能 NVIC 中断
 * @note   必须在 SYSCFG_DL_init() 之后调用，不发送电机指令
 */
void BLDC_Init(void);

/* ---------- 底层发送 ---------- */

/**
 * @brief  计算 BCC 校验值
 * @param  addr    电机地址
 * @param  func    功能码
 * @param  data    数据区指针
 * @param  len     数据区长度（字节数）
 * @return BCC 值 (XOR 结果)
 */
uint8_t BLDC_CalcBCC(uint8_t addr, uint8_t func, const uint8_t *data, uint8_t len);

/**
 * @brief  发送一帧数据到电机（阻塞发送）
 * @param  addr    电机地址
 * @param  func    功能码
 * @param  data    数据区指针（无数据传 NULL）
 * @param  len     数据区长度（无数据传 0）
 */
void BLDC_SendFrame(uint8_t addr, uint8_t func, const uint8_t *data, uint8_t len);

/* ---------- 高层控制指令 ---------- */

void BLDC_Enable(uint8_t addr);
void BLDC_Disable(uint8_t addr);
void BLDC_SetMode(uint8_t addr, uint16_t mode);                                    
void BLDC_SetSpeed(uint8_t addr, int16_t rpm);
void BLDC_SetMultiTurnPos(uint8_t addr, int32_t angle_x10);
void BLDC_SetSingleTurnPos(uint8_t addr, uint16_t angle_x10);
void BLDC_SetAccel(uint8_t addr, uint16_t accel);
void BLDC_SaveParams(uint8_t addr);
void BLDC_ClearAngle(uint8_t addr);
void BLDC_SetZero(uint8_t addr);
void BLDC_FactoryReset(uint8_t addr);
void BLDC_SetAddress(uint8_t addr, uint8_t new_addr);

/**
 * @brief  请求电机数据反馈
 * @param  addr   电机地址
 * @param  fb_type 反馈类型: 00=速度,01=总角度,02=机械角,03=加速度,04=电压
 */
void BLDC_RequestFeedback(uint8_t addr, uint8_t fb_type);

#endif /* __BLDC_MOTOR_H */
