/**
  ******************************************************************************
  * @file           : mx_tim1.c
  * @brief          : Peripheral initialization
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
#include "mx_tim1.h"
#include "parameters_conversion.h"

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
/* Private macro -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
/* Private functions prototype------------------------------------------------*/
/* Exported variables by reference--------------------------------------------*/
static hal_tim_handle_t hTIM1;

/* Exported function definition ----------------------------------------------*/
/******************************************************************************/
/* Exported functions for TIM1 in HAL layer */
/******************************************************************************/
hal_tim_handle_t *mx_tim1_init(void)
{
  if (HAL_TIM_Init(&hTIM1, HAL_TIM1) != HAL_OK)
  {
    return NULL;
  }

  HAL_RCC_TIM1_EnableClock();

  /* Center-aligned PWM at the configured frequency. Share timing with the FOC handles. */
  hal_tim_config_t config;
  config.clock_sel.clock_source = HAL_TIM_CLK_INTERNAL;
  config.prescaler              = 0;
  config.counter_mode           = HAL_TIM_COUNTER_CENTER_UP;
  config.period                 = PWM_PERIOD_CYCLES_M1 / 2U;
  config.repetition_counter     = REP_COUNTER_M1;
  if (HAL_TIM_SetConfig(&hTIM1, &config) != HAL_OK)
  {
    return NULL;
  }

  /* Sampling Clock */
  if (HAL_TIM_SetDTSPrescaler(&hTIM1, HAL_TIM_DTS_DIV1) != HAL_OK)
  {
    return NULL;
  }
  if (HAL_TIM_SetDTS2Prescaler(&hTIM1, HAL_TIM_DTS2_DIV1) != HAL_OK)
  {
    return NULL;
  }

  hal_tim_oc_channel_config_t oc_config;

  oc_config.polarity       = HAL_TIM_OC_HIGH;
  oc_config.idle_state     = HAL_TIM_OC_IDLE_STATE_RESET;
  oc_config.override_state = HAL_TIM_OC_OVERRIDE_RESET;
  oc_config.break_mode     = HAL_TIM_OC_BREAKMODE_IMMEDIATE;
  if (HAL_TIM_OC_SetConfigChannel(&hTIM1, HAL_TIM_CHANNEL_1, &oc_config) != HAL_OK)
  {
    return NULL;
  }

  oc_config.polarity       = HAL_TIM_OC_HIGH;
  oc_config.idle_state     = HAL_TIM_OC_IDLE_STATE_RESET;
  oc_config.override_state = HAL_TIM_OC_OVERRIDE_RESET;
  oc_config.break_mode     = HAL_TIM_OC_BREAKMODE_IMMEDIATE;
  if (HAL_TIM_OC_SetConfigChannel(&hTIM1, HAL_TIM_CHANNEL_1N, &oc_config) != HAL_OK)
  {
    return NULL;
  }
  hal_tim_oc_compare_unit_config_t oc_compare_unit_config;

  oc_compare_unit_config.mode  = HAL_TIM_OC_PWM1;
  oc_compare_unit_config.pulse = PWM_PERIOD_CYCLES_M1 / 4U;
  if (HAL_TIM_OC_SetConfigCompareUnit(&hTIM1, HAL_TIM_OC_COMPARE_UNIT_1,
                                      &oc_compare_unit_config) != HAL_OK)
  {
    return NULL;
  }

  if (HAL_TIM_OC_EnableComparePreload(&hTIM1, HAL_TIM_OC_COMPARE_UNIT_1) != HAL_OK)
  {
    return NULL;
  }

  oc_config.polarity       = HAL_TIM_OC_HIGH;
  oc_config.idle_state     = HAL_TIM_OC_IDLE_STATE_RESET;
  oc_config.override_state = HAL_TIM_OC_OVERRIDE_RESET;
  oc_config.break_mode     = HAL_TIM_OC_BREAKMODE_IMMEDIATE;
  if (HAL_TIM_OC_SetConfigChannel(&hTIM1, HAL_TIM_CHANNEL_2, &oc_config) != HAL_OK)
  {
    return NULL;
  }

  oc_config.polarity       = HAL_TIM_OC_HIGH;
  oc_config.idle_state     = HAL_TIM_OC_IDLE_STATE_RESET;
  oc_config.override_state = HAL_TIM_OC_OVERRIDE_RESET;
  oc_config.break_mode     = HAL_TIM_OC_BREAKMODE_IMMEDIATE;
  if (HAL_TIM_OC_SetConfigChannel(&hTIM1, HAL_TIM_CHANNEL_2N, &oc_config) != HAL_OK)
  {
    return NULL;
  }
  oc_compare_unit_config.mode  = HAL_TIM_OC_PWM1;
  oc_compare_unit_config.pulse = PWM_PERIOD_CYCLES_M1 / 4U;
  if (HAL_TIM_OC_SetConfigCompareUnit(&hTIM1, HAL_TIM_OC_COMPARE_UNIT_2,
                                      &oc_compare_unit_config) != HAL_OK)
  {
    return NULL;
  }

  if (HAL_TIM_OC_EnableComparePreload(&hTIM1, HAL_TIM_OC_COMPARE_UNIT_2) != HAL_OK)
  {
    return NULL;
  }

  oc_config.polarity       = HAL_TIM_OC_HIGH;
  oc_config.idle_state     = HAL_TIM_OC_IDLE_STATE_RESET;
  oc_config.override_state = HAL_TIM_OC_OVERRIDE_RESET;
  oc_config.break_mode     = HAL_TIM_OC_BREAKMODE_IMMEDIATE;
  if (HAL_TIM_OC_SetConfigChannel(&hTIM1, HAL_TIM_CHANNEL_3, &oc_config) != HAL_OK)
  {
    return NULL;
  }

  oc_config.polarity       = HAL_TIM_OC_HIGH;
  oc_config.idle_state     = HAL_TIM_OC_IDLE_STATE_RESET;
  oc_config.override_state = HAL_TIM_OC_OVERRIDE_RESET;
  oc_config.break_mode     = HAL_TIM_OC_BREAKMODE_IMMEDIATE;
  if (HAL_TIM_OC_SetConfigChannel(&hTIM1, HAL_TIM_CHANNEL_3N, &oc_config) != HAL_OK)
  {
    return NULL;
  }
  oc_compare_unit_config.mode  = HAL_TIM_OC_PWM1;
  oc_compare_unit_config.pulse = PWM_PERIOD_CYCLES_M1 / 4U;
  if (HAL_TIM_OC_SetConfigCompareUnit(&hTIM1, HAL_TIM_OC_COMPARE_UNIT_3,
                                      &oc_compare_unit_config) != HAL_OK)
  {
    return NULL;
  }

  if (HAL_TIM_OC_EnableComparePreload(&hTIM1, HAL_TIM_OC_COMPARE_UNIT_3) != HAL_OK)
  {
    return NULL;
  }

  oc_compare_unit_config.mode  = HAL_TIM_OC_PWM2;
  oc_compare_unit_config.pulse = PWM_PERIOD_CYCLES_M1 / 2U - 1U;
  if (HAL_TIM_OC_SetConfigCompareUnit(&hTIM1, HAL_TIM_OC_COMPARE_UNIT_4,
                                      &oc_compare_unit_config) != HAL_OK)
  {
    return NULL;
  }

  if (HAL_TIM_OC_EnableComparePreload(&hTIM1, HAL_TIM_OC_COMPARE_UNIT_4) != HAL_OK)
  {
    return NULL;
  }

  /* Update Event Management */
  if (HAL_TIM_SetUpdateSource(&hTIM1, HAL_TIM_UPDATE_REGULAR) != HAL_OK)
  {
    return NULL;
  }
  if (HAL_TIM_EnableUpdateGeneration(&hTIM1) != HAL_OK)
  {
    return NULL;
  }

  /* Slave Mode Configuration */
  hal_tim_slave_config_t slave_config;
  slave_config.mode     = HAL_TIM_SLAVE_TRIGGER;
  slave_config.trigger  = HAL_TIM_TRIG_ITR2;
  if (HAL_TIM_SetSynchroSlave(&hTIM1, &slave_config) != HAL_OK)
  {
    return NULL;
  }

  /* Master Mode Configuration */
  hal_tim_trigger_output2_config_t trigger_output2_config;
  trigger_output2_config.trgo2_src  = HAL_TIM_TRGO2_OC4;
  trigger_output2_config.postscaler = 0;
  if (HAL_TIM_SetConfigTriggerOutput2(&hTIM1, &trigger_output2_config) != HAL_OK)
  {
    return NULL;
  }
  /* Break Configuration */

  hal_tim_off_states_config_t off_states;

  off_states.off_state_run  = HAL_TIM_OFF_STATE_RUN_DISABLE;
  off_states.off_state_idle = HAL_TIM_OFF_STATE_IDLE_DISABLE;
  if (HAL_TIM_BREAK_SetOutputOffStates(&hTIM1, &off_states) != HAL_OK)
  {
    return NULL;
  }

  /* Break 1 Configuration */
  hal_tim_break_input_config_t break_input;

  break_input.polarity  = HAL_TIM_BREAK_INPUT_LOW;
  break_input.filter    = HAL_TIM_FDIV2_N8;
  break_input.mode      = HAL_TIM_BREAK_INPUT_MODE_INPUT;
  if (HAL_TIM_BREAK_SetConfigInput(&hTIM1, HAL_TIM_BREAK_INPUT_1, &break_input) != HAL_OK)
  {
    return NULL;
  }

  /* GPIO Break1 Input Source Configuration */
  if (HAL_TIM_BREAK_SetInputSourcePolarity(&hTIM1, HAL_TIM_BREAK_INPUT_1, HAL_TIM_BRK_TIM1_GPIO,
                                           HAL_TIM_BREAK_INPUT_SRC_NONINVERTED) != HAL_OK)
  {
    return NULL;
  }

  if (HAL_TIM_BREAK_EnableInputSource(&hTIM1, HAL_TIM_BREAK_INPUT_1, HAL_TIM_BRK_TIM1_GPIO) != HAL_OK)
  {
    return NULL;
  }

  if (HAL_TIM_BREAK_EnableInput(&hTIM1, HAL_TIM_BREAK_INPUT_1) != HAL_OK)
  {
    return NULL;
  }

  /* 115 DTS clocks at 144 MHz = 798.6 ns, the closest setting to 800 ns. */
  if (HAL_TIM_SetDeadtime(&hTIM1, 115U, 115U) != HAL_OK)
  {
    return NULL;
  }

  /* ### TIM1 GPIO Configuration ########################### */
  /* GPIO Clocks activation */
  HAL_RCC_GPIOB_EnableClock();

  HAL_RCC_GPIOA_EnableClock();

  hal_gpio_config_t  gpio_config;

  /**
    [GPIO Pin] ------> [Signal Name] ------> [Labels]

       PB12    ------>   TIM1_BKIN   ------>  FAULT_BKIN
       PB15    ------>   TIM1_CH3N   ------>  PWM_WL
       PB14    ------>   TIM1_CH2N   ------>  PWM_VL
       PB13    ------>   TIM1_CH1N   ------>  PWM_UL
    **/
  gpio_config.mode        = HAL_GPIO_MODE_ALTERNATE;
  gpio_config.output_type = HAL_GPIO_OUTPUT_PUSHPULL;
  gpio_config.pull        = HAL_GPIO_PULL_NO;
  gpio_config.speed       = HAL_GPIO_SPEED_FREQ_LOW;
  gpio_config.alternate   = MOTOR_PWM_AF;
  if (HAL_GPIO_Init(FAULT_BKIN_PORT, FAULT_BKIN_PIN | PWM_WL_PIN | PWM_VL_PIN | PWM_UL_PIN,
                    &gpio_config) != HAL_OK)
  {
    return NULL;
  }

  /**
    [GPIO Pin] ------> [Signal Name] ------> [Labels]

       PA10    ------>   TIM1_CH3   ------>  PWM_WH
       PA9     ------>   TIM1_CH2   ------>  PWM_VH
       PA8     ------>   TIM1_CH1   ------>  PWM_UH
    **/
  gpio_config.mode        = HAL_GPIO_MODE_ALTERNATE;
  gpio_config.output_type = HAL_GPIO_OUTPUT_PUSHPULL;
  gpio_config.pull        = HAL_GPIO_PULL_NO;
  gpio_config.speed       = HAL_GPIO_SPEED_FREQ_LOW;
  gpio_config.alternate   = MOTOR_PWM_AF;
  if (HAL_GPIO_Init(PWM_UH_PORT, PWM_WH_PIN | PWM_VH_PIN | PWM_UH_PIN, &gpio_config) != HAL_OK)
  {
    return NULL;
  }

  /* TIM1 UPDATE is polled as the FOC deadline flag and CH4 is a hardware-only
   * ADC trigger. Neither event needs a CPU interrupt. */
  HAL_CORTEX_NVIC_DisableIRQ(TIM1_UPD_IRQn);
  HAL_CORTEX_NVIC_DisableIRQ(TIM1_CC_IRQn);

  /* Enable the Timer Break, Transition error and Index error interrupt */
  HAL_CORTEX_NVIC_SetPriority(TIM1_BRK_TERR_IERR_IRQn, HAL_CORTEX_NVIC_PREEMP_PRIORITY_0, HAL_CORTEX_NVIC_SUB_PRIORITY_0);
  HAL_CORTEX_NVIC_EnableIRQ(TIM1_BRK_TERR_IERR_IRQn);

  return &hTIM1;
}

void mx_tim1_deinit(void)
{
  (void)HAL_TIM_DeInit(&hTIM1);

  HAL_RCC_TIM1_DisableClock();

  HAL_RCC_TIM1_Reset();

  /* De-initialize all GPIOB pins associated with TIM1 */
  HAL_GPIO_DeInit(FAULT_BKIN_PORT, FAULT_BKIN_PIN | PWM_UL_PIN | PWM_VL_PIN | PWM_WL_PIN);

  /* De-initialize all GPIOA pins associated with TIM1 */
  HAL_GPIO_DeInit(PWM_UH_PORT, PWM_UH_PIN | PWM_VH_PIN | PWM_WH_PIN);

  /* Disable Timer update interrupt */
  HAL_CORTEX_NVIC_DisableIRQ(TIM1_UPD_IRQn);

  /* Disable Timer Capture/Compare interrupt */
  HAL_CORTEX_NVIC_DisableIRQ(TIM1_CC_IRQn);

  /* Disable Timer Break, Transition error and Index error interrupt */
  HAL_CORTEX_NVIC_DisableIRQ(TIM1_BRK_TERR_IERR_IRQn);
}

hal_tim_handle_t *mx_tim1_gethandle(void)
{
  return &hTIM1;
}

/******************************************************************************/
/*               TIM1 Update is managed directly in user code.                */
/******************************************************************************/
/* void TIM1_UPD_IRQHandler(void)
{
}
  */

/******************************************************************************/
/*      TIM1 capture compare interrupt is managed directly in user code.      */
/******************************************************************************/
/* void TIM1_CC_IRQHandler(void)
{
}
  */

/******************************************************************************/
/*             TIM1 Break/TIM1 Transition error/TIM1 Index error              */
/*                     is managed directly in user code.                      */
/******************************************************************************/
/* void TIM1_BRK_TERR_IERR_IRQHandler(void)
{
}
  */
