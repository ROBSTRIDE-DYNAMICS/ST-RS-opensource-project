
/**
  ******************************************************************************
  * @file    stm32_mc_it.c 
  * @author  Motor Control SDK Team, ST Microelectronics
  * @brief   Main Interrupt Service Routines.
  *          This file provides exceptions handler and peripherals interrupt 
  *          service routine related to Motor Control for the STM32 Family
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software component is licensed by ST under Ultimate Liberty license
  * SLA0044, the "License"; You may not use this file except in compliance with
  * the License. You may obtain a copy of the License at:
  *                             www.st.com/SLA0044
  *
  ******************************************************************************
  * @ingroup STM32C5xx_IRQ_Handlers
  */ 

/* Includes ------------------------------------------------------------------*/
#include "mc_config.h"
#include "mc_type.h"
//cstat -MISRAC2012-Rule-3.1
#include "mc_tasks.h"
#include "../../Encoder/encoder_feedback.h"
#include "../../Encoder/encoder_config.h"
#include "../../Encoder/r00_encoders.h"
#include "../../plugins/vofa_telemetry.h"
//cstat +MISRAC2012-Rule-3.1
#include "parameters_conversion.h"
#include "mx_motorcontrol.h"
#include "stm32c5xx_ll_exti.h"
#include "stm32c5xx.h"


/** @addtogroup MCSDK
  * @{
  */

/** @addtogroup STM32C5xx_IRQ_Handlers STM32C5xx IRQ Handlers
  * @{
  */

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
#define SYSTICK_DIVIDER (SYS_TICK_FREQUENCY/1000U)

/* Private macro -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/

/* Private function prototypes -----------------------------------------------*/
/* Private functions ---------------------------------------------------------*/
void HardFault_Handler(void);
void HAL_CORTEX_SYSTICK_Callback(void);
    
  void TIM1_UPD_IRQHandler(void);
  void TIM1_CC_IRQHandler(void);
  void TIM2_IRQHandler(void);
  void TIM1_BRK_TERR_IERR_IRQHandler(void);
  void NOT_CFG_IRQHandler(void);
      
          
          
  void ADC1_IRQHandler(void);







/**
  * @brief  This function handles Hard Fault exception.
  * @param  None
  */
void HardFault_Handler(void)
{
  TSK_HardwareFaultTask();
  
  /* Go to infinite loop when Hard Fault exception occurs */
  while (true)
  {
    /* Nothing to do */
  }
}

void HAL_CORTEX_SYSTICK_Callback(void)
{
#ifdef MC_HAL_IS_USED
static uint8_t SystickDividerCounter = SYSTICK_DIVIDER;

  if (SystickDividerCounter == SYSTICK_DIVIDER)
  {
    HAL_IncTick();
    HAL_SYSTICK_IRQHandler();
    SystickDividerCounter = 0;
  }
  else
  {
    /* Nothing to do */
  }

  SystickDividerCounter ++;  
#endif /* MC_HAL_IS_USED */
  /* Buffer is ready by the HW layer to be processed */
  /* NO DMA interrupt */

    MC_RunMotorControlTasks();
    if (BOARD_VOFA_ENABLED) VofaTelemetry_Tick2kHz();

}




    
  
  /**
    * @brief  This function handles first motor TIMx Update interrupt request.
    */
  void TIM1_UPD_IRQHandler(void)
  {
      LL_TIM_ClearFlag_UPDATE(TIM1);
  }
  
  /**
    * @brief  This function handles motor TIMx CC interrupt request.
    */
  void TIM1_CC_IRQHandler(void)
  {
    if (LL_TIM_IsActiveFlag_CC4(TIM1))
    {
      LL_TIM_ClearFlag_CC4(TIM1);
    }
    else
    {
      /* nothing to do */
    }
  }

  /**
    * @brief TIM2 CC1 schedules the motor encoder ahead of the ADC/FOC interrupt.
    */
  void TIM2_IRQHandler(void)
  {
    R00_Encoders_Tim2IRQ();
  }
  
  void TIM1_BRK_TERR_IERR_IRQHandler(void)
  {
    if (LL_TIM_IsActiveFlag_BRK(TIM1))
    {
      gDrive101Diag.breakCount++;
      if (gDrive101Diag.breakSequence == 0U)
      {
        gDrive101Diag.breakSequence = ++gDrive101Diag.eventSequence;
        gDrive101Diag.breakCycles = DWT->CYCCNT;
        gDrive101Diag.breakTimSr = TIM1->SR;
        gDrive101Diag.breakTimCnt = TIM1->CNT;
        gDrive101Diag.breakGpioIdr = GPIOB->IDR;
        gDrive101Diag.breakMcState = (uint32_t)Mci[M1].State;
      }
      LL_TIM_ClearFlag_BRK(TIM1);
      /* PB12/TIM1_BKIN is connected to the active-low STDRIVE101 nFAULT. */
      PWMC_DP_Handler(&PWM_Handle_M1._Super);
    }
    if (LL_TIM_IsActiveFlag_BRK2(TIM1))
    {
      LL_TIM_ClearFlag_BRK2(TIM1);  
      PWMC_OVP_Handler(&PWM_Handle_M1._Super, TIM1);
    }
    /* Systick is not executed due low priority so is necessary to call MC_Scheduler here.*/
    MC_RunMotorControlTasks();
  
  }
  
  /**
    * @brief  This function handles TIMx global interrupt request for M1 Speed Sensor.
    * @param  None
    */
  #if 0
    void NOT_CFG_IRQHandler(void)
  {
    /* Encoder Timer UPDATE IT is dynamicaly enabled/disabled, checking enable state is required */
    if (LL_TIM_IsEnabledIT_UPDATE(NOT_CFG) != 0U)
    {
      if (LL_TIM_IsActiveFlag_UPDATE(NOT_CFG) != 0U)
      {
        LL_TIM_ClearFlag_UPDATE(NOT_CFG);
      }
      else
      {
        /* No other IT to manage for encoder config */
      }
    }
    else
    {
      /* No other IT to manage for encoder config */
    }
  }
  #endif
      
          
            #if defined (CCMRAM)
  #if defined (__ICCARM__)
  #pragma location = ".ccmram"
  #elif defined (__CC_ARM) || defined(__GNUC__)
  __attribute__((section (".ccmram")))
  #endif
  #endif
  /**
    * @brief 处理 ADC1 注入转换完成：清 JEOS 后执行高频任务。
    * 中断异步执行；FOC读取已发布编码器快照，不直接操作SPI。
    */
  void ADC1_IRQHandler(void)
  {
    /* Clear Flags */
    LL_ADC_ClearFlag_JEOS(ADC1);
  
    /* Highfrequency task ADC1 */
    TSK_HighFrequencyTask(M1);
  }


/**
  * @}
  */

/**
  * @}
  */

/******************* (C) COPYRIGHT 2026 STMicroelectronics *****END OF FILE****/
