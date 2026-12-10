#ifndef BOARD_PINS_H
#define BOARD_PINS_H

#include "stm32_hal.h"

/* STM32C552CET6 / U200. 注释中的数字为 LQFP48 物理脚号。 */

/* 三相电流注入采样，TIM1 TRGO2 同步触发。 */
#define CURR_U_PORT             HAL_GPIOA
#define CURR_U_PIN              HAL_GPIO_PIN_0  /* 10, PA0, ADC1 rank 1 */
#define CURR_U_ADC_CHANNEL      0U
#define CURR_V_PORT             HAL_GPIOA
#define CURR_V_PIN              HAL_GPIO_PIN_1  /* 11, PA1, ADC2 rank 1 */
#define CURR_V_ADC_CHANNEL      1U
#define CURR_W_PORT             HAL_GPIOA
#define CURR_W_PIN              HAL_GPIO_PIN_2  /* 12, PA2, ADC1 rank 2 */
#define CURR_W_ADC_CHANNEL      2U

/* ADC1 常规采样。 */
#define MOTOR_TEMP_PORT         HAL_GPIOA
#define MOTOR_TEMP_PIN          HAL_GPIO_PIN_3  /* 13, PA3, J201 电机 NTC */
#define MOTOR_TEMP_ADC_CHANNEL  3U
#define VBUS_SENSE_PORT         HAL_GPIOA
#define VBUS_SENSE_PIN          HAL_GPIO_PIN_4  /* 14, PA4, 母线电压分压 */
#define VBUS_SENSE_ADC_CHANNEL  4U
#define BOARD_TEMP_PORT         HAL_GPIOA
#define BOARD_TEMP_PIN          HAL_GPIO_PIN_5  /* 15, PA5, RT300 板温 */
#define BOARD_TEMP_ADC_CHANNEL  5U

/* STDRIVE101 六路 PWM 与低有效硬件刹车，均为 TIM1 AF1。 */
#define PWM_UH_PORT             HAL_GPIOA
#define PWM_UH_PIN              HAL_GPIO_PIN_8  /* 29, PA8, TIM1_CH1 */
#define PWM_VH_PORT             HAL_GPIOA
#define PWM_VH_PIN              HAL_GPIO_PIN_9  /* 30, PA9, TIM1_CH2 */
#define PWM_WH_PORT             HAL_GPIOA
#define PWM_WH_PIN              HAL_GPIO_PIN_10 /* 31, PA10, TIM1_CH3 */
#define PWM_UL_PORT             HAL_GPIOB
#define PWM_UL_PIN              HAL_GPIO_PIN_13 /* 26, PB13, TIM1_CH1N */
#define PWM_VL_PORT             HAL_GPIOB
#define PWM_VL_PIN              HAL_GPIO_PIN_14 /* 27, PB14, TIM1_CH2N */
#define PWM_WL_PORT             HAL_GPIOB
#define PWM_WL_PIN              HAL_GPIO_PIN_15 /* 28, PB15, TIM1_CH3N */
#define FAULT_BKIN_PORT         HAL_GPIOB
#define FAULT_BKIN_PIN          HAL_GPIO_PIN_12 /* 25, PB12, TIM1_BKIN */
#define MOTOR_PWM_AF            HAL_GPIO_AF_1

/* FDCAN1 和 TJA1057 收发器。S=1 静默，S=0 正常。 */
#define CAN_TX_PORT             HAL_GPIOC
#define CAN_TX_PIN              HAL_GPIO_PIN_13 /* 2, PC13, FDCAN1_TX */
#define CAN_RX_PORT             HAL_GPIOC
#define CAN_RX_PIN              HAL_GPIO_PIN_14 /* 3, PC14, FDCAN1_RX */
#define CAN_AF                  HAL_GPIO_AF_9
#define CAN_SILENT_PORT         HAL_GPIOC
#define CAN_SILENT_PIN          HAL_GPIO_PIN_15 /* 4, PC15, 上电上拉 */

/* J200 调试串口，仅初始化 USART1，首测不发送 VOFA 数据。 */
#define DBG_UART_TX_PORT        HAL_GPIOB
#define DBG_UART_TX_PIN         HAL_GPIO_PIN_6  /* 42, PB6, USART1_TX */
#define DBG_UART_RX_PORT        HAL_GPIOB
#define DBG_UART_RX_PIN         HAL_GPIO_PIN_7  /* 43, PB7, USART1_RX */
#define DBG_UART_AF             HAL_GPIO_AF_7

/* 两颗 AS5047P。GPIO 软件片选，空闲为高。 */
#define ENC_A_CS_PORT           HAL_GPIOB
#define ENC_A_CS_PIN            HAL_GPIO_PIN_8  /* 45, PB8, U600 CSn */
#define ENC_A_SCK_PORT          HAL_GPIOB
#define ENC_A_SCK_PIN           HAL_GPIO_PIN_1  /* 19, PB1, SPI3_SCK */
#define ENC_A_SCK_AF            HAL_GPIO_AF_4
#define ENC_A_MISO_PORT         HAL_GPIOB
#define ENC_A_MISO_PIN          HAL_GPIO_PIN_0  /* 18, PB0, SPI3_MISO */
#define ENC_A_MISO_AF           HAL_GPIO_AF_5
#define ENC_A_MOSI_PORT         HAL_GPIOB
#define ENC_A_MOSI_PIN          HAL_GPIO_PIN_2  /* 20, PB2, SPI3_MOSI */
#define ENC_A_MOSI_AF           HAL_GPIO_AF_7
#define ENC_B_CS_PORT           HAL_GPIOA
#define ENC_B_CS_PIN            HAL_GPIO_PIN_15 /* 38, PA15, U601 CSn */
#define ENC_B_SCK_PORT          HAL_GPIOB
#define ENC_B_SCK_PIN           HAL_GPIO_PIN_3  /* 39, PB3, SPI1_SCK */
#define ENC_B_MISO_PORT         HAL_GPIOB
#define ENC_B_MISO_PIN          HAL_GPIO_PIN_4  /* 40, PB4, SPI1_MISO */
#define ENC_B_MOSI_PORT         HAL_GPIOB
#define ENC_B_MOSI_PIN          HAL_GPIO_PIN_5  /* 41, PB5, SPI1_MOSI */
#define ENC_B_SPI_AF            HAL_GPIO_AF_5

/* 专用脚保留硬件功能。PH0/PH1 接 24 MHz 晶体，首测沿用 HSI→PSI。 */
#define BOARD_HSE_IN_PIN        HAL_GPIO_PIN_0  /* 5, PH0, OSC_IN */
#define BOARD_HSE_OUT_PIN       HAL_GPIO_PIN_1  /* 6, PH1, OSC_OUT */
#define BOARD_SWDIO_PIN         HAL_GPIO_PIN_13 /* 34, PA13, SWDIO */
#define BOARD_SWCLK_PIN         HAL_GPIO_PIN_14 /* 37, PA14, SWCLK */
#define BOARD_BOOT0_PIN         HAL_GPIO_PIN_2  /* 44, PH2, BOOT0 */

/* 原理图明示 NC 的 GPIO，统一模拟模式、无上下拉。 */
#define BOARD_NC_PA6_PIN        HAL_GPIO_PIN_6  /* 16 */
#define BOARD_NC_PA7_PIN        HAL_GPIO_PIN_7  /* 17 */
#define BOARD_NC_PA11_PIN       HAL_GPIO_PIN_11 /* 32 */
#define BOARD_NC_PA12_PIN       HAL_GPIO_PIN_12 /* 33 */
#define BOARD_NC_PB9_PIN        HAL_GPIO_PIN_9  /* 46 */
#define BOARD_NC_PB10_PIN       HAL_GPIO_PIN_10 /* 21 */
#define BOARD_NC_PE2_PIN        HAL_GPIO_PIN_2  /* 1 */
#define BOARD_NC_GPIOA_PINS     (BOARD_NC_PA6_PIN | BOARD_NC_PA7_PIN | \
                                BOARD_NC_PA11_PIN | BOARD_NC_PA12_PIN)
#define BOARD_NC_GPIOB_PINS     (BOARD_NC_PB9_PIN | BOARD_NC_PB10_PIN)

/* 专用电源/复位脚号，仅供对照原理图。 */
#define BOARD_NRST_PAD          7U
#define BOARD_VREF_MINUS_PAD    8U
#define BOARD_VREF_PLUS_PAD     9U
#define BOARD_VCAP_PAD          22U
#define BOARD_VSS_PAD_1         23U
#define BOARD_VSS_PAD_2         35U
#define BOARD_VSS_PAD_3         47U
#define BOARD_VDD_PAD_1         24U
#define BOARD_VDD_PAD_2         36U
#define BOARD_VDD_PAD_3         48U

#endif /* BOARD_PINS_H */
