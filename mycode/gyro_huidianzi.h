/**
 * @file    gyro_huidianzi.h
 * @brief   汇电籽-601 陀螺仪模块 UART 通信驱动
 * @note    使用 UART1 (gyro_INST): PB6(TX) / PB7(RX), 115200 8N1
 *          协议帧格式: AA 55 DevID CMD LEN DATA[LEN] CS
 */

#ifndef GYRO_HUIDIANZI_H
#define GYRO_HUIDIANZI_H

#include "ti_msp_dl_config.h"
#include <stdint.h>

/* ==================== 帧协议常量 ==================== */
#define GYRO_FRAME_HEADER1      0xAAU   /* 帧头1 */
#define GYRO_FRAME_HEADER2      0x55U   /* 帧头2 */
#define GYRO_DEVICE_ID          0x60U   /* 默认设备ID */
#define GYRO_BROADCAST_ID       0xFFU   /* 广播地址(不可作为设备ID) */

/* 指令码 */
#define GYRO_CMD_REPORT_DATA    0x01U   /* 传感器主动上报数据 */
#define GYRO_CMD_REPORT_CTRL    0x0AU   /* 启动/停止数据上报 */
#define GYRO_CMD_SET_MODE       0x0BU   /* 设置输出模式 */
#define GYRO_CMD_CALIB          0x10U   /* 触发重新校准 */
#define GYRO_CMD_SOFT_RESET     0x12U   /* 软复位 MCU */
#define GYRO_CMD_YAW_SCALE      0x14U   /* Yaw 单圈比例校准 */
#define GYRO_CMD_ACK            0xF0U   /* 通用指令应答 */

/* 工作模式 */
#define GYRO_MODE_FULL          0x00U   /* 全数据模式 (LEN=18) */
#define GYRO_MODE_ATTITUDE      0x01U   /* 仅姿态模式 (LEN=6) */

/* 上报控制 */
#define GYRO_REPORT_START       0x01U   /* 启动上报 */
#define GYRO_REPORT_STOP        0x00U   /* 停止上报 */

/* 帧缓冲区 */
#define GYRO_RX_BUF_SIZE        32U     /* 接收缓冲区(最大帧约23字节) */
#define GYRO_ATTITUDE_DATA_LEN  6U      /* 仅姿态模式数据长度 */
#define GYRO_FULL_DATA_LEN      18U     /* 全数据模式数据长度 */

/* Yaw 单圈比例校准值：陀螺仪转一圈实际报出的角度 */
#define GYRO_YAW_CALIB_VALUE    361.9f

/* ==================== 接收状态机 ==================== */
typedef enum {
    GYRO_STATE_WAIT_HEADER1 = 0,  /* 等待帧头 0xAA */
    GYRO_STATE_WAIT_HEADER2,      /* 等待帧头 0x55 */
    GYRO_STATE_WAIT_DEVID,        /* 等待设备ID */
    GYRO_STATE_WAIT_CMD,          /* 等待指令码 */
    GYRO_STATE_WAIT_LEN,          /* 等待数据长度 */
    GYRO_STATE_WAIT_DATA,         /* 接收数据区 */
    GYRO_STATE_WAIT_CHECKSUM      /* 等待校验和 */
} Gyro_RxState_t;

/* ==================== 姿态角数据结构 ==================== */
typedef struct {
    float pitch;        /* 俯仰角 -180.00° ~ +180.00° */
    float roll;         /* 横滚角 -180.00° ~ +180.00° */
    float yaw;          /* 航向角 0.00° ~ 360.00° */
    int16_t acc_x;      /* 加速度 X 原始值（全数据模式有效） */
    int16_t acc_y;      /* 加速度 Y 原始值（全数据模式有效） */
    int16_t acc_z;      /* 加速度 Z 原始值（全数据模式有效） */
    int16_t gyro_x;     /* 陀螺仪 X 原始值（全数据模式有效） */
    int16_t gyro_y;     /* 陀螺仪 Y 原始值（全数据模式有效） */
    int16_t gyro_z;     /* 陀螺仪 Z 原始值（全数据模式有效） */
    uint8_t updated;    /* 数据更新标志: 0=无新数据, 1=有新数据 */
} Gyro_Data_t;

/* ==================== 全局变量 ==================== */
extern Gyro_Data_t gyro_data;

/* ==================== 函数声明 ==================== */

/**
 * @brief  陀螺仪初始化：使能 UART1 中断，根据 Flag.gyro_mode 选择模式并启动上报
 *         Flag.gyro_mode=1 → 仅姿态模式, Flag.gyro_mode=2 → 全数据模式
 * @note   必须在 SYSCFG_DL_init() 之后调用
 */
void Gyro_Init(void);

/**
 * @brief  发送控制指令到陀螺仪模块
 * @param  cmd   指令码 (0x0A/0x0B/0x10/0x12/0x14...)
 * @param  data  数据区指针 (无数据时传 NULL)
 * @param  len   数据区长度 (无数据时传 0)
 */
void Gyro_SendCommand(uint8_t cmd, const uint8_t *data, uint8_t len);

/**
 * @brief  设置输出模式并启动数据上报
 * @param  mode  工作模式: 0=全数据模式, 1=仅姿态模式
 */
void Gyro_StartReport(uint8_t mode);

/**
 * @brief  停止陀螺仪数据上报
 */
void Gyro_StopReport(void);

/**
 * @brief  发送 Yaw 单圈比例校准指令
 * @param  reported_value  陀螺仪实际转一圈报出的 Yaw 值（如 361.9）
 * @note   模块收到后自动计算修正系数 = 360.0 / reported_value
 */
void Gyro_CalibrateYaw(float reported_value);

#endif /* GYRO_HUIDIANZI_H */
