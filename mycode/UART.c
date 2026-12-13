#include "UART.h"
#include "clock.h"

volatile float actual_x;         // K230摄像头传回的钢珠中心X坐标（1280x720图像坐标）
volatile float actual_y;         // K230摄像头传回的钢珠中心Y坐标（1280x720图像坐标）
volatile int16_t actual_dx;      // K230计算的钢珠相对图像中心的有符号X偏差
volatile uint8_t ball_frame_valid; // 1=收到有效钢珠坐标帧
volatile uint32_t ball_frame_count;
volatile uint32_t ball_last_rx_ms;
volatile uint32_t ball_frame_error_count;
volatile uint32_t ball_uart_error_count;

typedef enum
{
    BALL_RX_WAIT_HEADER = 0,
    BALL_RX_WAIT_X_HIGH,
    BALL_RX_WAIT_X_LOW,
    BALL_RX_WAIT_Y_HIGH,
    BALL_RX_WAIT_Y_LOW,
    BALL_RX_WAIT_DX_HIGH,
    BALL_RX_WAIT_DX_LOW,
    BALL_RX_WAIT_TAIL
} BallRxState;

static BallRxState ball_rx_state = BALL_RX_WAIT_HEADER;
static uint8_t ball_rx_x_high;
static uint8_t ball_rx_x_low;
static uint8_t ball_rx_y_high;
static uint8_t ball_rx_y_low;
static uint8_t ball_rx_dx_high;
static uint8_t ball_rx_dx_low;

static void Ball_Rx_Reset(uint8_t byte)
{
    ball_rx_state = (byte == 0xA5U) ? BALL_RX_WAIT_X_HIGH : BALL_RX_WAIT_HEADER;
}

static void Ball_Rx_Byte(uint8_t byte)
{
    switch (ball_rx_state)
    {
        case BALL_RX_WAIT_HEADER:
            if (byte == 0xA5U)
            {
                ball_rx_state = BALL_RX_WAIT_X_HIGH;
            }
            break;

        case BALL_RX_WAIT_X_HIGH:
            ball_rx_x_high = byte;
            ball_rx_state = BALL_RX_WAIT_X_LOW;
            break;

        case BALL_RX_WAIT_X_LOW:
            ball_rx_x_low = byte;
            ball_rx_state = BALL_RX_WAIT_Y_HIGH;
            break;

        case BALL_RX_WAIT_Y_HIGH:
            ball_rx_y_high = byte;
            ball_rx_state = BALL_RX_WAIT_Y_LOW;
            break;

        case BALL_RX_WAIT_Y_LOW:
            ball_rx_y_low = byte;
            ball_rx_state = BALL_RX_WAIT_DX_HIGH;
            break;

        case BALL_RX_WAIT_DX_HIGH:
            ball_rx_dx_high = byte;
            ball_rx_state = BALL_RX_WAIT_DX_LOW;
            break;

        case BALL_RX_WAIT_DX_LOW:
            ball_rx_dx_low = byte;
            ball_rx_state = BALL_RX_WAIT_TAIL;
            break;

        case BALL_RX_WAIT_TAIL:
            if (byte == 0x5BU)
            {
                actual_x = (float)(((uint16_t)ball_rx_x_high << 8) | ball_rx_x_low);
                actual_y = (float)(((uint16_t)ball_rx_y_high << 8) | ball_rx_y_low);
                actual_dx = (int16_t)(((uint16_t)ball_rx_dx_high << 8) | ball_rx_dx_low);
                ball_last_rx_ms = (uint32_t)tick_ms;
                ball_frame_count++;
                ball_frame_valid = 1U;
                ball_rx_state = BALL_RX_WAIT_HEADER;
            }
            else
            {
                ball_frame_error_count++;
                Ball_Rx_Reset(byte);
            }
            break;

        default:
            ball_rx_state = BALL_RX_WAIT_HEADER;
            break;
    }
}

/**
 * @brief  串口格式化打印函数（类似C语言printf），支持变量输出
 * @param  uart: 串口号（UART0/UART1等）
 * @param  format: 格式化字符串，如"num:%d\r\n"
 * @return 无
 */
void UART_Printf(UART_Regs *uart, char *format, ...)
{
    char String[64] = {0};  // 临时字符串缓冲区，存放拼接后的打印内容
    va_list arg;            // 可变参数列表

    va_start(arg, format);          // 初始化可变参数
    vsprintf(String, format, arg);   // 将可变参数拼接成完整字符串
    va_end(arg);                    // 结束可变参数处理

    uint8_t Length = strlen(String); // 获取要发送的字符串长度
    // 循环逐个字节发送
    for(uint8_t i = 0; i < Length; i++)
    {
        // 发送单个字符
        DL_UART_Main_transmitData(uart, String[i]);
        // 等待当前字节发送完成，再发送下一个（保证发送不乱码）
        while (DL_UART_isBusy(uart) == true);
    }
}

/**
 * @brief  兼容原 SysConfig 的空闲定时器中断
 * @note   K230 数据已由逐字节状态机解析，此中断只负责清标志。
 */
void TIMG12_IRQHandler(void)
{
    // 判断定时器中断类型
    switch( DL_TimerG_getPendingInterrupt(TIMG12) )
    {
        // 定时器溢出中断（10ms时间到）
        case DL_TIMER_IIDX_ZERO:
        {
            // ★ 必须先清除中断标志，否则 ISR 会反复触发导致死循环
            DL_TimerG_clearInterruptStatus(TIMG12, DL_TIMERG_INTERRUPT_ZERO_EVENT);
        } break;

        default: break;
    }
}

/** UART 错误中断掩码：帧错误 + 溢出 + 断线 + 校验 + 噪声 + 超时 */
#define UART_ERROR_IMASK ( \
    DL_UART_INTERRUPT_FRAMING_ERROR   | \
    DL_UART_INTERRUPT_OVERRUN_ERROR   | \
    DL_UART_INTERRUPT_BREAK_ERROR     | \
    DL_UART_INTERRUPT_PARITY_ERROR    | \
    DL_UART_INTERRUPT_NOISE_ERROR     | \
    DL_UART_INTERRUPT_RX_TIMEOUT_ERROR )

/**
 * @brief  串口0中断服务函数（每收到1个字节触发一次）
 * @note   同步处理 K230 上电噪声引起的帧错误/溢出/断线等异常标志，
 *         防止错误标志阻塞后续 RX 中断。
 */
void UART0_IRQHandler(void)
{
    uint8_t RecvDATA = 0;

    // 判断串口中断类型
    switch( DL_UART_getPendingInterrupt(UART0) )
    {
        // 串口接收中断（收到了1个字节数据）
        case DL_UART_IIDX_RX:
        {
            // 读取硬件接收到的数据
            RecvDATA = DL_UART_Main_receiveData(UART0);

            Ball_Rx_Byte(RecvDATA);
        }
        break;

        /*
         * K230 同时上电时其 TX 脚电平不确定，可能产生：
         *   - 帧错误（低电平被误读为起始位，无有效停止位）
         *   - 断线错误（TX 持续低电平 > 1 帧）
         *   - 溢出错误（噪声字节填满 FIFO）
         * 这些错误标志若不清除，可能阻塞 UART 接收状态机。
         */
        case DL_UART_IIDX_FRAMING_ERROR:
        case DL_UART_IIDX_OVERRUN_ERROR:
        case DL_UART_IIDX_BREAK_ERROR:
        case DL_UART_IIDX_PARITY_ERROR:
        case DL_UART_IIDX_NOISE_ERROR:
        case DL_UART_IIDX_RX_TIMEOUT_ERROR:
        {
            // 读走错误字节（释放 RX FIFO）
            (void)DL_UART_Main_receiveData(UART0);
            // 清除所有错误中断标志
            DL_UART_Main_clearInterruptStatus(UART0, UART_ERROR_IMASK);
            ball_uart_error_count++;
            ball_rx_state = BALL_RX_WAIT_HEADER;
        }
        break;

        // 其他中断类型不处理
        default:
        break;
    }
}

/**
 * @brief  初始化 K230 串口接收功能（开启中断）
 * @note   ★ 先清除所有 UART 错误标志并清空 RX FIFO 噪声数据，
 *         再使能 NVIC 中断，解决 K230 同时上电时接收不到数据的问题。
 */
void UART_IDLE_Init(void)
{
    // ★ 第1步：清除所有 UART 硬件中断标志（帧错误/溢出/断线/校验/噪声/超时）
    //    防止 K230 同时上电噪声产生的残留标志阻塞后续 RX 中断
    DL_UART_Main_clearInterruptStatus(UART0, UART_ERROR_IMASK);

    // ★ 第2步：如果 RX FIFO 中有 K230 上电噪声数据，全部读走清空
    //    避免垃圾数据伪装成正常帧触发误判
    while (DL_UART_getPendingInterrupt(UART0) == DL_UART_IIDX_RX)
    {
        (void)DL_UART_Main_receiveData(UART0);
    }
    // 再清一次 RX 标志，确保干净
    DL_UART_Main_clearInterruptStatus(UART0, DL_UART_INTERRUPT_RX);

    ball_rx_state = BALL_RX_WAIT_HEADER;
    ball_frame_valid = 0U;
    ball_frame_count = 0U;
    ball_last_rx_ms = 0U;
    ball_frame_error_count = 0U;
    ball_uart_error_count = 0U;

    // 第3步：清除 NVIC 挂起标志 + 使能中断
    NVIC_ClearPendingIRQ(UART0_INT_IRQn);
    NVIC_EnableIRQ(UART0_INT_IRQn);

    // 第4步：清除定时器中断挂起 + 使能
    NVIC_ClearPendingIRQ(TIMG12_INT_IRQn);
    NVIC_EnableIRQ(TIMG12_INT_IRQn);
}

uint8_t Ball_Vision_GetSnapshot(BallVisionSnapshot *snapshot, uint32_t now_ms)
{
    uint32_t primask = __get_PRIMASK();
    uint8_t fresh;

    __disable_irq();
    fresh = (uint8_t)((ball_frame_valid != 0U) &&
                      (ball_frame_count != 0U) &&
                      ((uint32_t)(now_ms - ball_last_rx_ms) <= BALL_FRAME_TIMEOUT_MS));
    if (!fresh)
    {
        ball_frame_valid = 0U;
    }

    if (snapshot != NULL)
    {
        snapshot->x = actual_x;
        snapshot->y = actual_y;
        snapshot->dx = actual_dx;
        snapshot->frame_count = ball_frame_count;
        snapshot->rx_ms = ball_last_rx_ms;
        snapshot->valid = fresh;
    }

    if (primask == 0U)
    {
        __enable_irq();
    }
    return fresh;
}
