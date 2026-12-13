/**
 * @file    gyro_huidianzi.c
 * @brief   汇电籽-601 陀螺仪模块 UART 通信驱动实现
 * @note    使用 UART1 (gyro_INST): PB6(TX) / PB7(RX), 115200 8N1
 *
 *          接收采用状态机方案，不依赖空闲定时器（TIMG12 已被 UART0 占用），
 *          通过帧头 (AA 55) 锁定帧边界，根据 LEN 字段确定数据长度，
 *          收到完整帧后校验 Checksum，校验通过则解析姿态角。
 */

#include "gyro_huidianzi.h"
#include "mytask.h"
#include <string.h>

/* ==================== 全局变量 ==================== */
Gyro_Data_t gyro_data = {0.0f, 0.0f, 0.0f, 0,0,0,0,0,0, 0};

/* ==================== 静态变量（模块内部） ==================== */
static uint8_t  rx_buf[GYRO_RX_BUF_SIZE];   /* 接收缓冲区 */
static uint8_t  rx_state = GYRO_STATE_WAIT_HEADER1;  /* 当前状态机状态 */
static uint8_t  rx_devid;                   /* 暂存：设备ID */
static uint8_t  rx_cmd;                     /* 暂存：指令码 */
static uint8_t  rx_len;                     /* 暂存：数据长度 */
static uint8_t  rx_data_idx;                /* 当前已接收数据字节数 */

/* ==================== 内部辅助函数 ==================== */

/**
 * @brief  计算校验和
 * @return (DevID + CMD + LEN + sum(DATA)) & 0xFF
 */
static uint8_t Gyro_CalcChecksum(uint8_t devid, uint8_t cmd,
                                  uint8_t len, const uint8_t *data)
{
    uint16_t sum = (uint16_t)devid + (uint16_t)cmd + (uint16_t)len;
    for (uint8_t i = 0; i < len; i++)
    {
        sum += data[i];
    }
    return (uint8_t)(sum & 0xFF);
}

/**
 * @brief  重置接收状态机（帧错误时调用）
 */
static void Gyro_ResetRxState(void)
{
    rx_state     = GYRO_STATE_WAIT_HEADER1;
    rx_data_idx  = 0;
    rx_len       = 0;
}

/**
 * @brief  解析接收到的完整数据帧
 * @note   校验和已通过检查，在此解析数据并更新 gyro_data
 */
static void Gyro_ParseFrame(uint8_t cmd, uint8_t len, const uint8_t *data)
{
    /* 数据上报帧 CMD=0x01 */
    if (cmd == GYRO_CMD_REPORT_DATA)
    {
        int16_t  raw_pitch, raw_roll;
        uint16_t raw_yaw;  /* Yaw为uint16, 范围0~360.00° */

        if (len == GYRO_ATTITUDE_DATA_LEN)  /* 仅姿态模式: Yaw, Pitch, Roll */
        {
            /* 小端模式：低字节在前 */
            raw_yaw   = (uint16_t)((uint16_t)data[1] << 8 | data[0]);
            raw_pitch = (int16_t)((uint16_t)data[3] << 8 | data[2]);
            raw_roll  = (int16_t)((uint16_t)data[5] << 8 | data[4]);

            /* 换算：整数值 / 100.0 = 真实角度 */
            gyro_data.yaw   = (float)raw_yaw   / 100.0f;
            gyro_data.pitch = (float)raw_pitch / 100.0f;
            gyro_data.roll  = (float)raw_roll  / 100.0f;
            gyro_data.updated = 1;
        }
        else if (len == GYRO_FULL_DATA_LEN)  /* 全数据模式: AccX,AccY,AccZ,GyroX,GyroY,GyroZ,Pitch,Roll,Yaw */
        {
            /* 各数据均为 int16 小端模式，2字节一组，共9组 */
            gyro_data.acc_x  = (int16_t)((uint16_t)data[1]  << 8 | data[0]);
            gyro_data.acc_y  = (int16_t)((uint16_t)data[3]  << 8 | data[2]);
            gyro_data.acc_z  = (int16_t)((uint16_t)data[5]  << 8 | data[4]);
            gyro_data.gyro_x = (int16_t)((uint16_t)data[7]  << 8 | data[6]);
            gyro_data.gyro_y = (int16_t)((uint16_t)data[9]  << 8 | data[8]);
            gyro_data.gyro_z = (int16_t)((uint16_t)data[11] << 8 | data[10]);

            /* 姿态角位于偏移 12,14,16 处 */
            raw_pitch = (int16_t)((uint16_t)data[13] << 8 | data[12]);
            raw_roll  = (int16_t)((uint16_t)data[15] << 8 | data[14]);
            raw_yaw   = (uint16_t)((uint16_t)data[17] << 8 | data[16]);

            gyro_data.pitch = (float)raw_pitch / 100.0f;
            gyro_data.roll  = (float)raw_roll  / 100.0f;
            gyro_data.yaw   = (float)raw_yaw   / 100.0f;
            gyro_data.updated = 1;
        }
    }
    /* 应答帧 CMD=0xF0 暂不处理，可根据需要扩展 */
}

/* ==================== 对外接口 ==================== */

/**
 * @brief  发送控制指令到陀螺仪模块
 *
 *         帧格式: AA 55 DevID CMD LEN [DATA...] CS
 *         校验和 = (DevID + CMD + LEN + sum(DATA)) & 0xFF
 */
void Gyro_SendCommand(uint8_t cmd, const uint8_t *data, uint8_t len)
{
    uint8_t cs;

    /* 防御：不允许 data==NULL 但 len>0 */
    if (data == NULL && len > 0) return;

    /* 计算校验和 */
    cs = Gyro_CalcChecksum(GYRO_DEVICE_ID, cmd, len, data);

    /* 发送帧头 */
    DL_UART_Main_transmitData(gyro_INST, GYRO_FRAME_HEADER1);
    while (DL_UART_isBusy(gyro_INST) == true);

    DL_UART_Main_transmitData(gyro_INST, GYRO_FRAME_HEADER2);
    while (DL_UART_isBusy(gyro_INST) == true);

    /* 发送设备ID */
    DL_UART_Main_transmitData(gyro_INST, GYRO_DEVICE_ID);
    while (DL_UART_isBusy(gyro_INST) == true);

    /* 发送指令码 */
    DL_UART_Main_transmitData(gyro_INST, cmd);
    while (DL_UART_isBusy(gyro_INST) == true);

    /* 发送数据长度 */
    DL_UART_Main_transmitData(gyro_INST, len);
    while (DL_UART_isBusy(gyro_INST) == true);

    /* 发送数据区 */
    for (uint8_t i = 0; i < len; i++)
    {
        DL_UART_Main_transmitData(gyro_INST, data[i]);
        while (DL_UART_isBusy(gyro_INST) == true);
    }

    /* 发送校验和 */
    DL_UART_Main_transmitData(gyro_INST, cs);
    while (DL_UART_isBusy(gyro_INST) == true);
}

/**
 * @brief  设置输出模式并启动数据上报
 * @param  mode  工作模式: 0=全数据模式, 1=仅姿态模式
 *
 *         指令示例:
 *         仅姿态: AA 55 60 0B 01 01 6D → AA 55 60 0A 01 01 6C
 *         全数据: AA 55 60 0B 01 00 6C → AA 55 60 0A 01 01 6C
 */
void Gyro_StartReport(uint8_t mode)
{
    uint8_t stop_data  = GYRO_REPORT_STOP;
    uint8_t start_data = GYRO_REPORT_START;

    /* 先停止上报，确保模块处于已知状态（复位后尤其重要） */
    Gyro_SendCommand(GYRO_CMD_REPORT_CTRL, &stop_data, 1);
    delay_cycles(CPUCLK_FREQ / 100);  /* ~10ms */

    /* 设置输出模式 */
    Gyro_SendCommand(GYRO_CMD_SET_MODE, &mode, 1);
    delay_cycles(CPUCLK_FREQ / 100);  /* ~10ms */

    /* 启动数据上报 */
    Gyro_SendCommand(GYRO_CMD_REPORT_CTRL, &start_data, 1);
}

/**
 * @brief  停止陀螺仪数据上报
 */
void Gyro_StopReport(void)
{
    uint8_t stop_data = GYRO_REPORT_STOP;
    Gyro_SendCommand(GYRO_CMD_REPORT_CTRL, &stop_data, 1);
}

/**
 * @brief  发送 Yaw 单圈比例校准指令
 * @param  reported_value  陀螺仪实际转一圈报出的 Yaw 值（如 361.9）
 * @note   模块收到后自动计算修正系数 = 360.0 / reported_value
 */
void Gyro_CalibrateYaw(float reported_value)
{
    uint8_t data[4];
    memcpy(data, &reported_value, 4);  /* 小端 float32 */
    Gyro_SendCommand(GYRO_CMD_YAW_SCALE, data, 4);
}

/**
 * @brief  陀螺仪初始化
 *         使能 UART1 NVIC 中断，根据 Flag.gyro_mode 选择模式并启动上报
 *         Flag.gyro_mode=0 → 不启动（上电默认）
 *         Flag.gyro_mode=1 → 仅姿态模式
 *         Flag.gyro_mode=2 → 全数据模式
 */
void Gyro_Init(void)
{
    /* 清中断挂起标志 */
    NVIC_ClearPendingIRQ(gyro_INST_INT_IRQN);

    /* RX加内部上拉：未接模块时保持高电平，防止浮空噪声触发中断 */
    DL_GPIO_initPeripheralInputFunctionFeatures(GPIO_gyro_IOMUX_RX,
        GPIO_gyro_IOMUX_RX_FUNC, DL_GPIO_INVERSION_DISABLE,
        DL_GPIO_RESISTOR_PULL_UP, DL_GPIO_HYSTERESIS_DISABLE,
        DL_GPIO_WAKEUP_DISABLE);

    /* 排空 RX FIFO */
    {
        uint8_t dummy[8];
        DL_UART_drainRXFIFO(gyro_INST, dummy, 8);
    }

    /* 重置状态机 */
    Gyro_ResetRxState();

    /* 使能 UART1 接收中断（NVIC 侧），始终开启以便后续按键启动 */
    NVIC_EnableIRQ(gyro_INST_INT_IRQN);

    /* 上电默认 gyro_mode=0，不启动上报，等待按键切换 */
    if (Flag.gyro_mode == 0)
    {
        return;
    }

    uint8_t mode = (Flag.gyro_mode == 2) ? GYRO_MODE_FULL : GYRO_MODE_ATTITUDE;

    /* 发送设置指令：选择模式 + 启动上报 */
    Gyro_CalibrateYaw(GYRO_YAW_CALIB_VALUE);
    delay_cycles(CPUCLK_FREQ / 100);  /* ~10ms */
    Gyro_StartReport(mode);
}

/* ==================== UART1 中断服务程序 ==================== */

/**
 * @brief  UART1 中断服务函数（由 gyro_INST_IRQHandler 宏映射）
 *
 *         状态机逐字节解析：
 *         WAIT_HEADER1 -> WAIT_HEADER2 -> WAIT_DEVID -> WAIT_CMD
 *         -> WAIT_LEN -> WAIT_DATA -> WAIT_CHECKSUM -> 解析数据
 */
void UART1_IRQHandler(void)
{
    uint8_t byte;

    switch (DL_UART_getPendingInterrupt(gyro_INST))
    {
        case DL_UART_IIDX_RX:  /* 接收中断 */
        {
            /* 读取收到的字节 */
            byte = DL_UART_Main_receiveData(gyro_INST);

            switch (rx_state)
            {
                case GYRO_STATE_WAIT_HEADER1:
                    if (byte == GYRO_FRAME_HEADER1)
                    {
                        rx_buf[0] = byte;
                        rx_state = GYRO_STATE_WAIT_HEADER2;
                    }
                    /* 不是 0xAA 就继续等，不丢弃 */
                    break;

                case GYRO_STATE_WAIT_HEADER2:
                    if (byte == GYRO_FRAME_HEADER2)
                    {
                        rx_buf[1] = byte;
                        rx_state = GYRO_STATE_WAIT_DEVID;
                    }
                    else if (byte == GYRO_FRAME_HEADER1)
                    {
                        /* 遇到连续 0xAA，当作新帧头，保持在当前状态 */
                        rx_buf[0] = byte;
                    }
                    else
                    {
                        /* 帧格式错误，回到等待帧头1 */
                        Gyro_ResetRxState();
                    }
                    break;

                case GYRO_STATE_WAIT_DEVID:
                    rx_devid = byte;
                    rx_state = GYRO_STATE_WAIT_CMD;
                    break;

                case GYRO_STATE_WAIT_CMD:
                    rx_cmd = byte;
                    rx_state = GYRO_STATE_WAIT_LEN;
                    break;

                case GYRO_STATE_WAIT_LEN:
                    rx_len = byte;
                    rx_data_idx = 0;

                    if (rx_len == 0)
                    {
                        /* 无数据区，直接跳到校验和 */
                        rx_state = GYRO_STATE_WAIT_CHECKSUM;
                    }
                    else if (rx_len <= GYRO_RX_BUF_SIZE)
                    {
                        rx_state = GYRO_STATE_WAIT_DATA;
                    }
                    else
                    {
                        /* 长度异常，丢弃 */
                        Gyro_ResetRxState();
                    }
                    break;

                case GYRO_STATE_WAIT_DATA:
                    rx_buf[rx_data_idx++] = byte;

                    if (rx_data_idx >= rx_len)
                    {
                        rx_state = GYRO_STATE_WAIT_CHECKSUM;
                    }
                    break;

                case GYRO_STATE_WAIT_CHECKSUM:
                {
                    /* 校验和检查 */
                    uint8_t calc_cs = Gyro_CalcChecksum(rx_devid, rx_cmd,
                                                         rx_len, rx_buf);

                    if (byte == calc_cs)
                    {
                        /* 校验通过，解析帧数据 */
                        Gyro_ParseFrame(rx_cmd, rx_len, rx_buf);
                    }
                    /* 校验失败则静默丢弃 */

                    /* 无论成功失败，重置状态机，准备接收下一帧 */
                    Gyro_ResetRxState();
                }
                break;

                default:
                    Gyro_ResetRxState();
                    break;
            }
        }
        break;

        default:
            break;
    }
}
