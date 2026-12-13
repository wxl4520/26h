/**
 * @file    bldc_motor.c
 * @brief   轮趣 F32C 无刷电机 UART 通信驱动实现
 * @note    使用 UART2 (BLDC_motor_INST): PB15(TX) / PB16(RX), 115200 8N1
 *          协议帧格式: 7A Addr Func DATA[N] BCC 7B
 *          BCC = 0x7A ^ Addr ^ Func ^ DATA[0] ^ ... ^ DATA[N]
 *
 *          接收采用状态机方案，逐字节解析反馈帧。
 *          控制流程: 使能 → 选择模式 → 发送速度 → (位置模式)发目标角度
 */

#include "bldc_motor.h"
#include "mytask.h"

/* ==================== 全局变量 ==================== */
BLDC_MotorData_t bldc_motor_x = {0, 0, 0, 0, 0, 0};  /* X轴电机数据 */
BLDC_MotorData_t bldc_motor_y = {0, 0, 0, 0, 0, 0};  /* Y轴电机数据 */

/* ==================== 静态变量（模块内部） ==================== */
static uint8_t  rx_buf[BLDC_RX_BUF_SIZE];        /* 接收缓冲区 */
static uint8_t  rx_state = BLDC_STATE_WAIT_HEADER; /* 当前状态机状态 */
static uint8_t  rx_addr;                          /* 暂存：电机地址 */
static uint8_t  rx_func;                          /* 暂存：功能码 */
static uint8_t  rx_data_len;                      /* 暂存：预期数据长度 */
static uint8_t  rx_data_idx;                      /* 当前已接收数据字节数 */

/* ==================== 内部辅助函数 ==================== */

/**
 * @brief  根据功能码返回数据区长度
 *
 *         反馈响应帧的 func 为反馈类型 (0x00~0x04)，数据区固定 4 字节。
 *         其他指令帧（正常情况下不会收到响应）仅作防御性处理。
 */
static uint8_t BLDC_GetDataLen(uint8_t func)
{
    switch (func)
    {
        /* 反馈响应：4 字节 (高16位 + 低16位) */
        case 0x00:  /* 速度反馈 */
        case 0x01:  /* 总角度反馈 */
        case 0x02:  /* 机械角度反馈 */
        case 0x03:  /* 加速度反馈 */
        case 0x04:  /* 电压反馈 */
            return 4;

        /* 地址响应 */
        case 0x0D:
            return 1;

        /* 指令帧（正常情况下不会主动回报），防御性处理 */
        default:
            return 0;
    }
}

/**
 * @brief  重置接收状态机（帧错误时调用）
 */
static void BLDC_ResetRxState(void)
{
    rx_state    = BLDC_STATE_WAIT_HEADER;
    rx_data_idx = 0;
    rx_data_len = 0;
}

/**
 * @brief  解析接收到的反馈数据帧
 *
 *         反馈帧格式: 7A Addr Func(反馈类型) DATA[4] BCC 7B
 *         BCC 已通过校验，在此解析数据并更新对应电机的数据结构。
 */
static void BLDC_ParseFeedback(uint8_t addr, uint8_t func, const uint8_t *data)
{
    BLDC_MotorData_t *motor;

    /* 根据地址选择目标数据结构 */
    if (addr == BLDC_ADDR_X)
    {
        motor = &bldc_motor_x;
    }
    else if (addr == BLDC_ADDR_Y)
    {
        motor = &bldc_motor_y;
    }
    else
    {
        return;  /* 非法地址，丢弃 */
    }

    /*
     * 反馈数据区为 4 字节大端格式: H16_high, H16_low, L16_high, L16_low
     * data[0]=H16高, data[1]=H16低, data[2]=L16高, data[3]=L16低
     * 多数类型有效值在低16位 (data[2:3])，总角度需 32 位合成
     */
    switch (func)
    {
        case BLDC_FB_SPEED:  /* 速度 RPM（有符号，取低16位）*/
        {
            motor->speed = (int16_t)((uint16_t)data[2] << 8 | data[3]);
            motor->updated = 1;
            break;
        }
        case BLDC_FB_TOTAL_ANGLE:  /* 转过总角度 ×10（32位有符号）*/
        {
            motor->total_angle = (int32_t)(
                (uint32_t)data[0] << 24 |
                (uint32_t)data[1] << 16 |
                (uint32_t)data[2] << 8  |
                (uint32_t)data[3]);
            motor->updated = 1;
            break;
        }
        case BLDC_FB_MECH_ANGLE:  /* 机械角度 ×10 (0~3599，无符号低16位) */
        {
            motor->mech_angle = (int16_t)((uint16_t)data[2] << 8 | data[3]);
            motor->updated = 1;
            break;
        }
        case BLDC_FB_ACCEL:  /* 加速度 转/s²（取低16位）*/
        {
            motor->accel = (int16_t)((uint16_t)data[2] << 8 | data[3]);
            motor->updated = 1;
            break;
        }
        case BLDC_FB_VOLTAGE:  /* 母线电压（取低16位，如1200=12.00V）*/
        {
            motor->voltage = (uint16_t)((uint16_t)data[2] << 8 | data[3]);
            motor->updated = 1;
            break;
        }
        default:
            break;
    }
}

/* ==================== 底层发送 ==================== */

/**
 * @brief  计算 BCC 校验值
 * @return 0x7A ^ Addr ^ Func ^ DATA[0] ^ ... ^ DATA[len-1]
 */
uint8_t BLDC_CalcBCC(uint8_t addr, uint8_t func, const uint8_t *data, uint8_t len)
{
    uint8_t bcc = (uint8_t)(BLDC_FRAME_HEADER ^ addr ^ func);
    for (uint8_t i = 0; i < len; i++)
    {
        bcc ^= data[i];
    }
    return bcc;
}

/**
 * @brief  发送一帧数据到电机（阻塞发送，逐字节等待完成）
 */
void BLDC_SendFrame(uint8_t addr, uint8_t func, const uint8_t *data, uint8_t len)
{
    uint8_t bcc;

    /* 计算校验和 */
    bcc = BLDC_CalcBCC(addr, func, data, len);

    /* 发送帧头 */
    DL_UART_Main_transmitData(BLDC_motor_INST, BLDC_FRAME_HEADER);
    while (DL_UART_isBusy(BLDC_motor_INST) == true);

    /* 发送地址 */
    DL_UART_Main_transmitData(BLDC_motor_INST, addr);
    while (DL_UART_isBusy(BLDC_motor_INST) == true);

    /* 发送功能码 */
    DL_UART_Main_transmitData(BLDC_motor_INST, func);
    while (DL_UART_isBusy(BLDC_motor_INST) == true);

    /* 发送数据区 */
    for (uint8_t i = 0; i < len; i++)
    {
        DL_UART_Main_transmitData(BLDC_motor_INST, data[i]);
        while (DL_UART_isBusy(BLDC_motor_INST) == true);
    }

    /* 发送 BCC 校验 */
    DL_UART_Main_transmitData(BLDC_motor_INST, bcc);
    while (DL_UART_isBusy(BLDC_motor_INST) == true);

    /* 发送帧尾 */
    DL_UART_Main_transmitData(BLDC_motor_INST, BLDC_FRAME_TAIL);
    while (DL_UART_isBusy(BLDC_motor_INST) == true);

    /* 帧间隔 ≥1ms，否则电机 DMA 空闲中断无法区分帧边界（手册要求） */
    delay_cycles(160000);  /* 2ms @ 80MHz */
}

/* ==================== 高层控制指令 ==================== */

void BLDC_Enable(uint8_t addr)
{
    BLDC_SendFrame(addr, BLDC_FUNC_ENABLE, NULL, 0);
}

void BLDC_Disable(uint8_t addr)
{
    BLDC_SendFrame(addr, BLDC_FUNC_DISABLE, NULL, 0);
}

void BLDC_SetMode(uint8_t addr, uint16_t mode)
{
    uint8_t data[2];
    data[0] = (uint8_t)(mode >> 8);    /* 高八位 */
    data[1] = (uint8_t)(mode & 0xFF);  /* 低八位 */
    BLDC_SendFrame(addr, BLDC_FUNC_SET_MODE, data, 2);
}

/**
 * @brief  速度控制
 * @param  rpm  目标转速 RPM，正数为正转，负数为反转（补码）
 */
void BLDC_SetSpeed(uint8_t addr, int16_t rpm)
{
    uint8_t data[2];
    data[0] = (uint8_t)((uint16_t)rpm >> 8);     /* 高八位 */
    data[1] = (uint8_t)((uint16_t)rpm & 0xFF);   /* 低八位 */
    BLDC_SendFrame(addr, BLDC_FUNC_SET_SPEED, data, 2);
}

/**
 * @brief  多圈绝对角度控制
 * @param  angle_x10  目标角度×10，正数为正转，负数为反转（补码）
 * @note   数据位为 4 字节，放大十倍发送
 *         如转动到 360 度 → angle_x10 = 3600
 */
void BLDC_SetMultiTurnPos(uint8_t addr, int32_t angle_x10)
{
    uint8_t data[4];
    uint32_t val = (uint32_t)angle_x10;
    data[0] = (uint8_t)(val >> 24);          /* 最高字节 */
    data[1] = (uint8_t)((val >> 16) & 0xFF);
    data[2] = (uint8_t)((val >> 8) & 0xFF);
    data[3] = (uint8_t)(val & 0xFF);         /* 最低字节 */
    BLDC_SendFrame(addr, BLDC_FUNC_MULTI_POS, data, 4);
}

/**
 * @brief  单圈绝对角度控制
 * @param  angle_x10  目标角度×10 (0~3599)，放大十倍发送
 *         如转动到 100 度 → angle_x10 = 1000 (0x03E8)
 */
void BLDC_SetSingleTurnPos(uint8_t addr, uint16_t angle_x10)
{
    uint8_t data[2];
    data[0] = (uint8_t)(angle_x10 >> 8);     /* 高八位 */
    data[1] = (uint8_t)(angle_x10 & 0xFF);   /* 低八位 */
    BLDC_SendFrame(addr, BLDC_FUNC_SINGLE_POS, data, 2);
}

void BLDC_SetAccel(uint8_t addr, uint16_t accel)
{
    uint8_t data[2];
    data[0] = (uint8_t)(accel >> 8);
    data[1] = (uint8_t)(accel & 0xFF);
    BLDC_SendFrame(addr, BLDC_FUNC_SET_ACCEL, data, 2);
}

void BLDC_SaveParams(uint8_t addr)
{
    BLDC_SendFrame(addr, BLDC_FUNC_SAVE_PARAMS, NULL, 0);
}

void BLDC_ClearAngle(uint8_t addr)
{
    BLDC_SendFrame(addr, BLDC_FUNC_CLEAR_ANGLE, NULL, 0);
}

void BLDC_SetZero(uint8_t addr)
{
    BLDC_SendFrame(addr, BLDC_FUNC_SET_ZERO, NULL, 0);
}

void BLDC_FactoryReset(uint8_t addr)
{
    BLDC_SendFrame(addr, BLDC_FUNC_FACTORY_RST, NULL, 0);
}

void BLDC_SetAddress(uint8_t addr, uint8_t new_addr)
{
    BLDC_SendFrame(addr, BLDC_FUNC_SET_ADDR, &new_addr, 1);
}

void BLDC_RequestFeedback(uint8_t addr, uint8_t fb_type)
{
    BLDC_SendFrame(addr, BLDC_FUNC_GET_FEEDBACK, &fb_type, 1);
}

/* ==================== BLDC 初始化 ==================== */

/**
 * @brief  BLDC 驱动初始化
 *         清中断、排空 FIFO、重置状态机、使能 NVIC 中断
 * @note   仅初始化 UART2 接收通道，不发送任何电机指令。
 *         电机使能/模式选择由上层按键任务按需调用。
 */
void BLDC_Init(void)
{
    /* 清中断挂起标志 */
    NVIC_ClearPendingIRQ(BLDC_motor_INST_INT_IRQN);

    /* 排空 RX FIFO，清除复位后残留的旧数据 */
    {
        uint8_t dummy[8];
        DL_UART_drainRXFIFO(BLDC_motor_INST, dummy, 8);
    }

    /* 重置状态机 */
    BLDC_ResetRxState();

    /* 使能 UART2 接收中断（NVIC 侧） */
    NVIC_EnableIRQ(BLDC_motor_INST_INT_IRQN);

    /* 上电时失能两个电机，防止按键初始化后意外转动 */
    BLDC_Disable(BLDC_ADDR_X);
    BLDC_Disable(BLDC_ADDR_Y);
}

/* ==================== UART2 中断服务程序 ==================== */

/**
 * @brief  UART2 中断服务函数（由 BLDC_motor_INST_IRQHandler 宏映射）
 *
 *         状态机逐字节解析：
 *         WAIT_HEADER(7A) → WAIT_ADDR → WAIT_FUNC → WAIT_DATA
 *         → WAIT_BCC → WAIT_TAIL(7B) → 解析数据
 */
void UART2_IRQHandler(void)
{
    uint8_t byte;

    switch (DL_UART_getPendingInterrupt(BLDC_motor_INST))
    {
        case DL_UART_IIDX_RX:  /* 接收中断 */
        {
            /* 读取收到的字节 */
            byte = DL_UART_Main_receiveData(BLDC_motor_INST);

            switch (rx_state)
            {
                case BLDC_STATE_WAIT_HEADER:
                    if (byte == BLDC_FRAME_HEADER)
                    {
                        rx_buf[0] = byte;
                        rx_state = BLDC_STATE_WAIT_ADDR;
                    }
                    /* 不是 0x7A 就继续等 */
                    break;

                case BLDC_STATE_WAIT_ADDR:
                    rx_addr = byte;
                    rx_state = BLDC_STATE_WAIT_FUNC;
                    break;

                case BLDC_STATE_WAIT_FUNC:
                    rx_func = byte;
                    rx_data_len = BLDC_GetDataLen(rx_func);
                    rx_data_idx = 0;

                    if (rx_data_len == 0)
                    {
                        /* 无数据区，直接跳到 BCC */
                        rx_state = BLDC_STATE_WAIT_BCC;
                    }
                    else if (rx_data_len <= BLDC_RX_BUF_SIZE)
                    {
                        rx_state = BLDC_STATE_WAIT_DATA;
                    }
                    else
                    {
                        /* 长度异常，丢弃 */
                        BLDC_ResetRxState();
                    }
                    break;

                case BLDC_STATE_WAIT_DATA:
                    rx_buf[rx_data_idx++] = byte;

                    if (rx_data_idx >= rx_data_len)
                    {
                        rx_state = BLDC_STATE_WAIT_BCC;
                    }
                    break;

                case BLDC_STATE_WAIT_BCC:
                {
                    /* 校验和检查 */
                    uint8_t calc_bcc = BLDC_CalcBCC(rx_addr, rx_func,
                                                     rx_buf, rx_data_len);

                    if (byte == calc_bcc)
                    {
                        /* BCC 通过，等待帧尾确认 */
                        rx_state = BLDC_STATE_WAIT_TAIL;
                    }
                    else
                    {
                        /* BCC 错误，丢弃 */
                        BLDC_ResetRxState();
                    }
                }
                break;

                case BLDC_STATE_WAIT_TAIL:
                    if (byte == BLDC_FRAME_TAIL)
                    {
                        /* 完整帧接收成功，解析反馈数据 */
                        BLDC_ParseFeedback(rx_addr, rx_func, rx_buf);
                    }
                    /* 帧尾错误则静默丢弃 */

                    /* 无论成功失败，重置状态机，准备接收下一帧 */
                    BLDC_ResetRxState();
                    break;

                default:
                    BLDC_ResetRxState();
                    break;
            }
        }
        break;

        default:
            break;
    }
}

