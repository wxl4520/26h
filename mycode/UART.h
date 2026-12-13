#ifndef __UART_H
#define __UART_H

#include "ti_msp_dl_config.h"
#include <string.h>
#include <stdio.h>
#include <stdarg.h>
#include "stdint.h"

#define BALL_FRAME_TIMEOUT_MS 150U

typedef struct
{
    float x;
    float y;
    int16_t dx;
    uint32_t frame_count;
    uint32_t rx_ms;
    uint8_t valid;
} BallVisionSnapshot;

extern volatile float actual_x;
extern volatile float actual_y;
extern volatile int16_t actual_dx;
extern volatile uint8_t ball_frame_valid;
extern volatile uint32_t ball_frame_count;
extern volatile uint32_t ball_last_rx_ms;
extern volatile uint32_t ball_frame_error_count;
extern volatile uint32_t ball_uart_error_count;

void UART_Printf(UART_Regs *uart, char *format, ...);
void UART_IDLE_Init(void);
uint8_t Ball_Vision_GetSnapshot(BallVisionSnapshot *snapshot, uint32_t now_ms);

#endif
