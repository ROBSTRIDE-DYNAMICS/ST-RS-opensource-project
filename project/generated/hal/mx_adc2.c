/**
  ******************************************************************************
  * @file           : mx_adc2.c
  * @brief          : ADC2 Peripheral initialization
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
#include "mx_adc2.h"

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
/* Private macro -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
/* Private functions prototype------------------------------------------------*/
/* Exported variables by reference--------------------------------------------*/
static hal_adc_handle_t hADC2;

/******************************************************************************/
/* Exported functions for ADC2 in HAL layer */
/******************************************************************************/
hal_adc_handle_t *mx_adc2_init(void)
{
  if (HAL_ADC_Init(&hADC2, HAL_ADC2) != HAL_OK)
  {
    return NULL;
  }

  HAL_RCC_ADC12_EnableClock();

  if (HAL_RCC_ADCDAC_SetKernelClkSource(HAL_RCC_ADCDAC_CLK_SRC_PSIS) != HAL_OK)
  {
    return NULL;
  }

  hal_adc_config_t adc_config;
  hal_adc_channel_config_t adc_channel_config;

  adc_config.resolution          = HAL_ADC_RESOLUTION_12_BIT;
  adc_config.sampling_mode       = HAL_ADC_SAMPLING_MODE_NORMAL;
  if (HAL_ADC_SetConfig(&hADC2, &adc_config) != HAL_OK)
  {
    return NULL;
  }

  /****************************************************************************/
  /* Configuration of basic features (mandatory)                              */
  /****************************************************************************/

  /* ==================== Group Regular ====================*/
  hal_adc_reg_config_t reg_config;
  reg_config.trigger_src        = HAL_ADC_REG_TRIG_SOFTWARE;
  reg_config.sequencer_length   = 1;
  reg_config.sequencer_discont  = HAL_ADC_REG_SEQ_DISCONT_DISABLE;
  reg_config.continuous         = HAL_ADC_REG_CONV_SINGLE;
  reg_config.overrun            = HAL_ADC_REG_OVR_DATA_OVERWRITTEN;
  if (HAL_ADC_REG_SetConfig(&hADC2, &reg_config) != HAL_OK)
  {
    return NULL;
  }

/* Section commented due to information missing in CubeMX2 interface
  adc_channel_config.group           = ...; // Channel has not been added in sequencer
  adc_channel_config.sequencer_rank  = ...; // Channel has not been added in sequencer
  adc_channel_config.sampling_time   = ...; // Channel has not been added in sequencer
  adc_channel_config.input_mode      = ...; // Channel has not been added in sequencer
  if (HAL_ADC_SetConfigChannel(&hADC2, HAL_ADC_CHANNEL_x , &adc_channel_config) != HAL_OK)
  {
    return NULL;
  }
*/

  /* ==================== Group Injected ====================*/
  hal_adc_inj_config_t inj_config;
  inj_config.trigger_src        = HAL_ADC_INJ_TRIG_TIM1_TRGO2;
  inj_config.trigger_edge       = HAL_ADC_INJ_TRIG_EDGE_RISING;
  inj_config.sequencer_length   = 1;
  inj_config.sequencer_discont  = HAL_ADC_INJ_SEQ_DISCONT_DISABLE;
  HAL_ADC_INJ_SetConfig(&hADC2, &inj_config);

  adc_channel_config.group           = HAL_ADC_GROUP_INJECTED;
  adc_channel_config.sequencer_rank  = 1;
  adc_channel_config.sampling_time   = HAL_ADC_SAMPLING_TIME_8CYCLES;
  adc_channel_config.input_mode      = HAL_ADC_IN_SINGLE_ENDED;
  if (HAL_ADC_SetConfigChannel(&hADC2, (hal_adc_channel_t)LL_ADC_DECIMAL_NB_TO_CHANNEL(CURR_V_ADC_CHANNEL), &adc_channel_config) != HAL_OK)
  {
    return NULL;
  }

  /****************************************************************************/
  /* Configuration of additional features (optional)                          */
  /****************************************************************************/
  hal_adc_post_processing_config_t post_processing_config;
  post_processing_config.left_bit_shift           = HAL_ADC_LEFT_BIT_SHIFT_4_BITS;
  post_processing_config.gain_compensation_x1000  = 1000;
  if (HAL_ADC_SetConfigPostProcessing(&hADC2, &post_processing_config) != HAL_OK)
  {
    return NULL;
  }

  /* ### ADC2 GPIO Configuration ########################### */
  /* GPIO Clocks activation */
  HAL_RCC_GPIOA_EnableClock();

  hal_gpio_config_t  gpio_config;

  /**
    [GPIO Pin] ------> [Signal Name] ------> [Labels]

       PA1     ------>   ADC2_IN1   ------>  CURR_V
    **/
  gpio_config.mode        = HAL_GPIO_MODE_ANALOG;
  gpio_config.pull        = HAL_GPIO_PULL_NO;
  if (HAL_GPIO_Init(CURR_V_PORT, CURR_V_PIN, &gpio_config) != HAL_OK)
  {
    return NULL;
  }

  return &hADC2;
}

void mx_adc2_deinit(void)
{
  (void)HAL_ADC_DeInit(&hADC2);

  /* De-initialize all GPIOA pins associated with ADC2 */
  HAL_GPIO_DeInit(CURR_V_PORT, CURR_V_PIN);
}

hal_adc_handle_t *mx_adc2_gethandle(void)
{
  return &hADC2;
}
