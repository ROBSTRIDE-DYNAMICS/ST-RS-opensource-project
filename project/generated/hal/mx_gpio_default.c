/**
  ******************************************************************************
  * @file           : mx_gpio_default.c
  * @brief          : gpio_default Peripheral initialization
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the mx_stm32c5xx_hal_drivers_license.md file
  * in the same directory as the generated code.
  * If no mx_stm32c5xx_hal_drivers_license.md file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "mx_gpio_default.h"

/* Exported types ------------------------------------------------------------*/
/* Exported constants --------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
/* Private functions ---------------------------------------------------------*/
/* Exported variables by reference -------------------------------------------*/

/******************************************************************************/
/* Exported functions for GPIO in HAL layer                                   */
/******************************************************************************/
system_status_t mx_gpio_default_init(void)
{
  HAL_RCC_GPIOA_EnableClock();
  HAL_RCC_GPIOB_EnableClock();
  HAL_RCC_GPIOC_EnableClock();
  HAL_RCC_GPIOE_EnableClock();

  /* 先写输出锁存，再切换输出模式，避免片选或 CAN 模式脚产生脉冲。 */
  HAL_GPIO_WritePin(ENC_A_CS_PORT, ENC_A_CS_PIN, HAL_GPIO_PIN_SET);
  HAL_GPIO_WritePin(ENC_B_CS_PORT, ENC_B_CS_PIN, HAL_GPIO_PIN_SET);
  HAL_GPIO_WritePin(CAN_SILENT_PORT, CAN_SILENT_PIN, HAL_GPIO_PIN_SET);
  const hal_gpio_config_t output = {
    .mode = HAL_GPIO_MODE_OUTPUT,
    .output_type = HAL_GPIO_OUTPUT_PUSHPULL,
    .pull = HAL_GPIO_PULL_NO,
    .speed = HAL_GPIO_SPEED_FREQ_LOW,
  };
  const hal_gpio_config_t unused = {
    .mode = HAL_GPIO_MODE_ANALOG,
    .pull = HAL_GPIO_PULL_NO,
  };
  if (HAL_GPIO_Init(ENC_A_CS_PORT, ENC_A_CS_PIN, &output) != HAL_OK ||
      HAL_GPIO_Init(ENC_B_CS_PORT, ENC_B_CS_PIN, &output) != HAL_OK ||
      HAL_GPIO_Init(CAN_SILENT_PORT, CAN_SILENT_PIN, &output) != HAL_OK ||
      HAL_GPIO_Init(HAL_GPIOA, BOARD_NC_GPIOA_PINS, &unused) != HAL_OK ||
      HAL_GPIO_Init(HAL_GPIOB, BOARD_NC_GPIOB_PINS, &unused) != HAL_OK ||
      HAL_GPIO_Init(HAL_GPIOE, BOARD_NC_PE2_PIN, &unused) != HAL_OK)
  {
    return SYSTEM_PERIPHERAL_ERROR;
  }
  return SYSTEM_OK;
}

system_status_t mx_gpio_default_deinit(void)
{
  HAL_GPIO_WritePin(CAN_SILENT_PORT, CAN_SILENT_PIN, HAL_GPIO_PIN_SET);
  HAL_GPIO_DeInit(CAN_SILENT_PORT, CAN_SILENT_PIN);
  HAL_GPIO_DeInit(ENC_A_CS_PORT, ENC_A_CS_PIN);
  HAL_GPIO_DeInit(ENC_B_CS_PORT, ENC_B_CS_PIN);
  return SYSTEM_OK;
}
