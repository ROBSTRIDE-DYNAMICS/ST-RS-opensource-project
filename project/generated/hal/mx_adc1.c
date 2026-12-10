/**
  ******************************************************************************
  * @file           : mx_adc1.c
  * @brief          : ADC1 Peripheral initialization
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
#include "mx_adc1.h"

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
/* Private macro -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
/* Private functions prototype------------------------------------------------*/
/* Exported variables by reference--------------------------------------------*/
static hal_adc_handle_t hADC1;

/******************************************************************************/
/* Exported functions for ADC1 in HAL layer */
/******************************************************************************/
hal_adc_handle_t *mx_adc1_init(void)
{
  if (HAL_ADC_Init(&hADC1, HAL_ADC1) != HAL_OK)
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
  if (HAL_ADC_SetConfig(&hADC1, &adc_config) != HAL_OK)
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
  if (HAL_ADC_REG_SetConfig(&hADC1, &reg_config) != HAL_OK)
  {
    return NULL;
  }

/* Section commented due to information missing in CubeMX2 interface
  adc_channel_config.group           = ...; // Channel has not been added in sequencer
  adc_channel_config.sequencer_rank  = ...; // Channel has not been added in sequencer
  adc_channel_config.sampling_time   = ...; // Channel has not been added in sequencer
  adc_channel_config.input_mode      = ...; // Channel has not been added in sequencer
  if (HAL_ADC_SetConfigChannel(&hADC1, HAL_ADC_CHANNEL_x , &adc_channel_config) != HAL_OK)
  {
    return NULL;
  }
*/

  /* ==================== Group Injected ====================*/
  hal_adc_inj_config_t inj_config;
  inj_config.trigger_src        = HAL_ADC_INJ_TRIG_TIM1_TRGO2;
  inj_config.trigger_edge       = HAL_ADC_INJ_TRIG_EDGE_RISING;
  inj_config.sequencer_length   = 2;
  inj_config.sequencer_discont  = HAL_ADC_INJ_SEQ_DISCONT_DISABLE;
  HAL_ADC_INJ_SetConfig(&hADC1, &inj_config);

  /* ADC1 注入组 rank 1 采 U，rank 2 采 W。 */
  adc_channel_config.group           = HAL_ADC_GROUP_INJECTED;
  adc_channel_config.sequencer_rank  = 1;
  adc_channel_config.sampling_time   = HAL_ADC_SAMPLING_TIME_8CYCLES;
  adc_channel_config.input_mode      = HAL_ADC_IN_SINGLE_ENDED;
  if (HAL_ADC_SetConfigChannel(&hADC1, (hal_adc_channel_t)LL_ADC_DECIMAL_NB_TO_CHANNEL(CURR_U_ADC_CHANNEL), &adc_channel_config) != HAL_OK)
  {
    return NULL;
  }

  adc_channel_config.group           = HAL_ADC_GROUP_INJECTED;
  adc_channel_config.sequencer_rank  = 2;
  adc_channel_config.sampling_time   = HAL_ADC_SAMPLING_TIME_8CYCLES;
  adc_channel_config.input_mode      = HAL_ADC_IN_SINGLE_ENDED;
  if (HAL_ADC_SetConfigChannel(&hADC1, (hal_adc_channel_t)LL_ADC_DECIMAL_NB_TO_CHANNEL(CURR_W_ADC_CHANNEL), &adc_channel_config) != HAL_OK)
  {
    return NULL;
  }

  /****************************************************************************/
  /* Configuration of additional features (optional)                          */
  /****************************************************************************/
  hal_adc_post_processing_config_t post_processing_config;
  post_processing_config.left_bit_shift           = HAL_ADC_LEFT_BIT_SHIFT_4_BITS;
  post_processing_config.gain_compensation_x1000  = 1000;
  if (HAL_ADC_SetConfigPostProcessing(&hADC1, &post_processing_config) != HAL_OK)
  {
    return NULL;
  }

  /* ### ADC1 GPIO Configuration ########################### */
  /* GPIO Clocks activation */
  HAL_RCC_GPIOA_EnableClock();

  hal_gpio_config_t  gpio_config;

  /**
    [GPIO Pin] ------> [Signal Name] ------> [Labels]

       PA0 / ADC1_IN0: U ??PA2 / ADC1_IN2: W ?
       PA3 / ADC1_IN3: 电机温度，PA4 / ADC1_IN4: VBUS，PA5 / ADC1_IN5: 板温
    **/
  gpio_config.mode        = HAL_GPIO_MODE_ANALOG;
  gpio_config.pull        = HAL_GPIO_PULL_NO;
  if (HAL_GPIO_Init(CURR_U_PORT, CURR_U_PIN | CURR_W_PIN | VBUS_SENSE_PIN |
                    BOARD_TEMP_PIN | MOTOR_TEMP_PIN, &gpio_config) != HAL_OK)
  {
    return NULL;
  }

  /* Regular conversions set the rank through LL, so select their analog switches here. */
  LL_ADC_SetChannelPreselection(ADC1, LL_ADC_DECIMAL_NB_TO_CHANNEL(MOTOR_TEMP_ADC_CHANNEL));
  LL_ADC_SetChannelPreselection(ADC1, LL_ADC_DECIMAL_NB_TO_CHANNEL(VBUS_SENSE_ADC_CHANNEL));
  LL_ADC_SetChannelPreselection(ADC1, LL_ADC_DECIMAL_NB_TO_CHANNEL(BOARD_TEMP_ADC_CHANNEL));

  /* Enable the interruption for ADC */
  HAL_CORTEX_NVIC_SetPriority(ADC1_IRQn, HAL_CORTEX_NVIC_PREEMP_PRIORITY_1, HAL_CORTEX_NVIC_SUB_PRIORITY_0);
  HAL_CORTEX_NVIC_EnableIRQ(ADC1_IRQn);

  return &hADC1;
}

void mx_adc1_deinit(void)
{
  (void)HAL_ADC_DeInit(&hADC1);

  /* Disable the interruption for ADC */
  HAL_CORTEX_NVIC_DisableIRQ(ADC1_IRQn);

  /* De-initialize all GPIOA pins associated with ADC1 */
  HAL_GPIO_DeInit(CURR_U_PORT, CURR_U_PIN | CURR_W_PIN | BOARD_TEMP_PIN |
                  VBUS_SENSE_PIN | MOTOR_TEMP_PIN);
}

hal_adc_handle_t *mx_adc1_gethandle(void)
{
  return &hADC1;
}

/******************************************************************************/
/*                           ADC1 global interrupt                            */
/******************************************************************************/
/* Motor control supplies the strong injected-conversion IRQ handler. */
__weak void ADC1_IRQHandler(void)
{
  HAL_ADC_IRQHandler(&hADC1);
}
