/*
 * Copyright (c) 2023, Texas Instruments Incorporated - http://www.ti.com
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

/*
 *  ============ ti_msp_dl_config.h =============
 *  Configured MSPM0 DriverLib module declarations
 *
 *  DO NOT EDIT - This file is generated for the MSPM0G350X
 *  by the SysConfig tool.
 */
#ifndef ti_msp_dl_config_h
#define ti_msp_dl_config_h

#define CONFIG_MSPM0G350X
#define CONFIG_MSPM0G3507

#if defined(__ti_version__) || defined(__TI_COMPILER_VERSION__)
#define SYSCONFIG_WEAK __attribute__((weak))
#elif defined(__IAR_SYSTEMS_ICC__)
#define SYSCONFIG_WEAK __weak
#elif defined(__GNUC__)
#define SYSCONFIG_WEAK __attribute__((weak))
#endif

#include <ti/devices/msp/msp.h>
#include <ti/driverlib/driverlib.h>
#include <ti/driverlib/m0p/dl_core.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 *  ======== SYSCFG_DL_init ========
 *  Perform all required MSP DL initialization
 *
 *  This function should be called once at a point before any use of
 *  MSP DL.
 */


/* clang-format off */

#define POWER_STARTUP_DELAY                                                (16)



#define CPUCLK_FREQ                                                     80000000



/* Defines for PWM_AB */
#define PWM_AB_INST                                                        TIMG6
#define PWM_AB_INST_IRQHandler                                  TIMG6_IRQHandler
#define PWM_AB_INST_INT_IRQN                                    (TIMG6_INT_IRQn)
#define PWM_AB_INST_CLK_FREQ                                            80000000
/* GPIO defines for channel 0 */
#define GPIO_PWM_AB_C0_PORT                                                GPIOB
#define GPIO_PWM_AB_C0_PIN                                        DL_GPIO_PIN_10
#define GPIO_PWM_AB_C0_IOMUX                                     (IOMUX_PINCM27)
#define GPIO_PWM_AB_C0_IOMUX_FUNC                    IOMUX_PINCM27_PF_TIMG6_CCP0
#define GPIO_PWM_AB_C0_IDX                                   DL_TIMER_CC_0_INDEX
/* GPIO defines for channel 1 */
#define GPIO_PWM_AB_C1_PORT                                                GPIOB
#define GPIO_PWM_AB_C1_PIN                                        DL_GPIO_PIN_11
#define GPIO_PWM_AB_C1_IOMUX                                     (IOMUX_PINCM28)
#define GPIO_PWM_AB_C1_IOMUX_FUNC                    IOMUX_PINCM28_PF_TIMG6_CCP1
#define GPIO_PWM_AB_C1_IDX                                   DL_TIMER_CC_1_INDEX



/* Defines for TIMER_0 */
#define TIMER_0_INST                                                     (TIMG0)
#define TIMER_0_INST_IRQHandler                                 TIMG0_IRQHandler
#define TIMER_0_INST_INT_IRQN                                   (TIMG0_INT_IRQn)
#define TIMER_0_INST_LOAD_VALUE                                          (1562U)
/* Defines for TIMER_1 */
#define TIMER_1_INST                                                    (TIMG12)
#define TIMER_1_INST_IRQHandler                                TIMG12_IRQHandler
#define TIMER_1_INST_INT_IRQN                                  (TIMG12_INT_IRQn)
#define TIMER_1_INST_LOAD_VALUE                                        (799999U)




/* Defines for I2C_OLED */
#define I2C_OLED_INST                                                       I2C0
#define I2C_OLED_INST_IRQHandler                                 I2C0_IRQHandler
#define I2C_OLED_INST_INT_IRQN                                     I2C0_INT_IRQn
#define I2C_OLED_BUS_SPEED_HZ                                             400000
#define GPIO_I2C_OLED_SDA_PORT                                             GPIOA
#define GPIO_I2C_OLED_SDA_PIN                                     DL_GPIO_PIN_10
#define GPIO_I2C_OLED_IOMUX_SDA                                  (IOMUX_PINCM21)
#define GPIO_I2C_OLED_IOMUX_SDA_FUNC                   IOMUX_PINCM21_PF_I2C0_SDA
#define GPIO_I2C_OLED_SCL_PORT                                             GPIOA
#define GPIO_I2C_OLED_SCL_PIN                                     DL_GPIO_PIN_11
#define GPIO_I2C_OLED_IOMUX_SCL                                  (IOMUX_PINCM22)
#define GPIO_I2C_OLED_IOMUX_SCL_FUNC                   IOMUX_PINCM22_PF_I2C0_SCL


/* Defines for UART_0 */
#define UART_0_INST                                                        UART0
#define UART_0_INST_FREQUENCY                                           40000000
#define UART_0_INST_IRQHandler                                  UART0_IRQHandler
#define UART_0_INST_INT_IRQN                                      UART0_INT_IRQn
#define GPIO_UART_0_RX_PORT                                                GPIOA
#define GPIO_UART_0_TX_PORT                                                GPIOA
#define GPIO_UART_0_RX_PIN                                         DL_GPIO_PIN_1
#define GPIO_UART_0_TX_PIN                                         DL_GPIO_PIN_0
#define GPIO_UART_0_IOMUX_RX                                      (IOMUX_PINCM2)
#define GPIO_UART_0_IOMUX_TX                                      (IOMUX_PINCM1)
#define GPIO_UART_0_IOMUX_RX_FUNC                       IOMUX_PINCM2_PF_UART0_RX
#define GPIO_UART_0_IOMUX_TX_FUNC                       IOMUX_PINCM1_PF_UART0_TX
#define UART_0_BAUD_RATE                                                (115200)
#define UART_0_IBRD_40_MHZ_115200_BAUD                                      (21)
#define UART_0_FBRD_40_MHZ_115200_BAUD                                      (45)
/* Defines for gyro */
#define gyro_INST                                                          UART1
#define gyro_INST_FREQUENCY                                             40000000
#define gyro_INST_IRQHandler                                    UART1_IRQHandler
#define gyro_INST_INT_IRQN                                        UART1_INT_IRQn
#define GPIO_gyro_RX_PORT                                                  GPIOB
#define GPIO_gyro_TX_PORT                                                  GPIOB
#define GPIO_gyro_RX_PIN                                           DL_GPIO_PIN_5
#define GPIO_gyro_TX_PIN                                           DL_GPIO_PIN_4
#define GPIO_gyro_IOMUX_RX                                       (IOMUX_PINCM18)
#define GPIO_gyro_IOMUX_TX                                       (IOMUX_PINCM17)
#define GPIO_gyro_IOMUX_RX_FUNC                        IOMUX_PINCM18_PF_UART1_RX
#define GPIO_gyro_IOMUX_TX_FUNC                        IOMUX_PINCM17_PF_UART1_TX
#define gyro_BAUD_RATE                                                  (115200)
#define gyro_IBRD_40_MHZ_115200_BAUD                                        (21)
#define gyro_FBRD_40_MHZ_115200_BAUD                                        (45)
/* Defines for BLDC_motor */
#define BLDC_motor_INST                                                    UART2
#define BLDC_motor_INST_FREQUENCY                                       40000000
#define BLDC_motor_INST_IRQHandler                              UART2_IRQHandler
#define BLDC_motor_INST_INT_IRQN                                  UART2_INT_IRQn
#define GPIO_BLDC_motor_RX_PORT                                            GPIOB
#define GPIO_BLDC_motor_TX_PORT                                            GPIOB
#define GPIO_BLDC_motor_RX_PIN                                    DL_GPIO_PIN_16
#define GPIO_BLDC_motor_TX_PIN                                    DL_GPIO_PIN_15
#define GPIO_BLDC_motor_IOMUX_RX                                 (IOMUX_PINCM33)
#define GPIO_BLDC_motor_IOMUX_TX                                 (IOMUX_PINCM32)
#define GPIO_BLDC_motor_IOMUX_RX_FUNC                  IOMUX_PINCM33_PF_UART2_RX
#define GPIO_BLDC_motor_IOMUX_TX_FUNC                  IOMUX_PINCM32_PF_UART2_TX
#define BLDC_motor_BAUD_RATE                                            (115200)
#define BLDC_motor_IBRD_40_MHZ_115200_BAUD                                  (21)
#define BLDC_motor_FBRD_40_MHZ_115200_BAUD                                  (45)





/* Port definition for Pin Group LED */
#define LED_PORT                                                         (GPIOB)

/* Defines for led1: GPIOB.22 with pinCMx 50 on package pin 21 */
#define LED_led1_PIN                                            (DL_GPIO_PIN_22)
#define LED_led1_IOMUX                                           (IOMUX_PINCM50)
/* Defines for AIN1: GPIOA.7 with pinCMx 14 on package pin 49 */
#define moto_AIN1_PORT                                                   (GPIOA)
#define moto_AIN1_PIN                                            (DL_GPIO_PIN_7)
#define moto_AIN1_IOMUX                                          (IOMUX_PINCM14)
/* Defines for AIN2: GPIOB.14 with pinCMx 31 on package pin 2 */
#define moto_AIN2_PORT                                                   (GPIOB)
#define moto_AIN2_PIN                                           (DL_GPIO_PIN_14)
#define moto_AIN2_IOMUX                                          (IOMUX_PINCM31)
/* Defines for BIN1: GPIOB.0 with pinCMx 12 on package pin 47 */
#define moto_BIN1_PORT                                                   (GPIOB)
#define moto_BIN1_PIN                                            (DL_GPIO_PIN_0)
#define moto_BIN1_IOMUX                                          (IOMUX_PINCM12)
/* Defines for BIN2: GPIOB.1 with pinCMx 13 on package pin 48 */
#define moto_BIN2_PORT                                                   (GPIOB)
#define moto_BIN2_PIN                                            (DL_GPIO_PIN_1)
#define moto_BIN2_IOMUX                                          (IOMUX_PINCM13)
/* Defines for STBY: GPIOA.30 with pinCMx 5 on package pin 37 */
#define moto_STBY_PORT                                                   (GPIOA)
#define moto_STBY_PIN                                           (DL_GPIO_PIN_30)
#define moto_STBY_IOMUX                                           (IOMUX_PINCM5)
/* Defines for key1: GPIOA.26 with pinCMx 59 on package pin 30 */
#define key_key1_PORT                                                    (GPIOA)
#define key_key1_PIN                                            (DL_GPIO_PIN_26)
#define key_key1_IOMUX                                           (IOMUX_PINCM59)
/* Defines for key2: GPIOA.27 with pinCMx 60 on package pin 31 */
#define key_key2_PORT                                                    (GPIOA)
#define key_key2_PIN                                            (DL_GPIO_PIN_27)
#define key_key2_IOMUX                                           (IOMUX_PINCM60)
/* Defines for key3: GPIOA.24 with pinCMx 54 on package pin 25 */
#define key_key3_PORT                                                    (GPIOA)
#define key_key3_PIN                                            (DL_GPIO_PIN_24)
#define key_key3_IOMUX                                           (IOMUX_PINCM54)
/* Defines for key4: GPIOA.25 with pinCMx 55 on package pin 26 */
#define key_key4_PORT                                                    (GPIOA)
#define key_key4_PIN                                            (DL_GPIO_PIN_25)
#define key_key4_IOMUX                                           (IOMUX_PINCM55)
/* Defines for key5: GPIOB.21 with pinCMx 49 on package pin 20 */
#define key_key5_PORT                                                    (GPIOB)
#define key_key5_PIN                                            (DL_GPIO_PIN_21)
#define key_key5_IOMUX                                           (IOMUX_PINCM49)
/* Port definition for Pin Group Encoder */
#define Encoder_PORT                                                     (GPIOA)

/* Defines for Motor_E1A: GPIOA.9 with pinCMx 20 on package pin 55 */
// pins affected by this interrupt request:["Motor_E1A","Motor_E1B","Motor_E2A","Motor_E2B"]
#define Encoder_INT_IRQN                                        (GPIOA_INT_IRQn)
#define Encoder_INT_IIDX                        (DL_INTERRUPT_GROUP1_IIDX_GPIOA)
#define Encoder_Motor_E1A_IIDX                               (DL_GPIO_IIDX_DIO9)
#define Encoder_Motor_E1A_PIN                                    (DL_GPIO_PIN_9)
#define Encoder_Motor_E1A_IOMUX                                  (IOMUX_PINCM20)
/* Defines for Motor_E1B: GPIOA.8 with pinCMx 19 on package pin 54 */
#define Encoder_Motor_E1B_IIDX                               (DL_GPIO_IIDX_DIO8)
#define Encoder_Motor_E1B_PIN                                    (DL_GPIO_PIN_8)
#define Encoder_Motor_E1B_IOMUX                                  (IOMUX_PINCM19)
/* Defines for Motor_E2A: GPIOA.31 with pinCMx 6 on package pin 39 */
#define Encoder_Motor_E2A_IIDX                              (DL_GPIO_IIDX_DIO31)
#define Encoder_Motor_E2A_PIN                                   (DL_GPIO_PIN_31)
#define Encoder_Motor_E2A_IOMUX                                   (IOMUX_PINCM6)
/* Defines for Motor_E2B: GPIOA.28 with pinCMx 3 on package pin 35 */
#define Encoder_Motor_E2B_IIDX                              (DL_GPIO_IIDX_DIO28)
#define Encoder_Motor_E2B_PIN                                   (DL_GPIO_PIN_28)
#define Encoder_Motor_E2B_IOMUX                                   (IOMUX_PINCM3)
/* Defines for HD2: GPIOB.25 with pinCMx 56 on package pin 27 */
#define HD_HD2_PORT                                                      (GPIOB)
#define HD_HD2_PIN                                              (DL_GPIO_PIN_25)
#define HD_HD2_IOMUX                                             (IOMUX_PINCM56)
/* Defines for HD3: GPIOB.20 with pinCMx 48 on package pin 19 */
#define HD_HD3_PORT                                                      (GPIOB)
#define HD_HD3_PIN                                              (DL_GPIO_PIN_20)
#define HD_HD3_IOMUX                                             (IOMUX_PINCM48)
/* Defines for HD4: GPIOA.22 with pinCMx 47 on package pin 18 */
#define HD_HD4_PORT                                                      (GPIOA)
#define HD_HD4_PIN                                              (DL_GPIO_PIN_22)
#define HD_HD4_IOMUX                                             (IOMUX_PINCM47)
/* Defines for HD5: GPIOA.14 with pinCMx 36 on package pin 7 */
#define HD_HD5_PORT                                                      (GPIOA)
#define HD_HD5_PIN                                              (DL_GPIO_PIN_14)
#define HD_HD5_IOMUX                                             (IOMUX_PINCM36)
/* Defines for HD6: GPIOA.15 with pinCMx 37 on package pin 8 */
#define HD_HD6_PORT                                                      (GPIOA)
#define HD_HD6_PIN                                              (DL_GPIO_PIN_15)
#define HD_HD6_IOMUX                                             (IOMUX_PINCM37)
/* Defines for HD7: GPIOA.16 with pinCMx 38 on package pin 9 */
#define HD_HD7_PORT                                                      (GPIOA)
#define HD_HD7_PIN                                              (DL_GPIO_PIN_16)
#define HD_HD7_IOMUX                                             (IOMUX_PINCM38)
/* Defines for HD1: GPIOB.24 with pinCMx 52 on package pin 23 */
#define HD_HD1_PORT                                                      (GPIOB)
#define HD_HD1_PIN                                              (DL_GPIO_PIN_24)
#define HD_HD1_IOMUX                                             (IOMUX_PINCM52)
/* Defines for HD8: GPIOA.17 with pinCMx 39 on package pin 10 */
#define HD_HD8_PORT                                                      (GPIOA)
#define HD_HD8_PIN                                              (DL_GPIO_PIN_17)
#define HD_HD8_IOMUX                                             (IOMUX_PINCM39)


/* clang-format on */

void SYSCFG_DL_init(void);
void SYSCFG_DL_initPower(void);
void SYSCFG_DL_GPIO_init(void);
void SYSCFG_DL_SYSCTL_init(void);
void SYSCFG_DL_PWM_AB_init(void);
void SYSCFG_DL_TIMER_0_init(void);
void SYSCFG_DL_TIMER_1_init(void);
void SYSCFG_DL_I2C_OLED_init(void);
void SYSCFG_DL_UART_0_init(void);
void SYSCFG_DL_gyro_init(void);
void SYSCFG_DL_BLDC_motor_init(void);


bool SYSCFG_DL_saveConfiguration(void);
bool SYSCFG_DL_restoreConfiguration(void);

#ifdef __cplusplus
}
#endif

#endif /* ti_msp_dl_config_h */
