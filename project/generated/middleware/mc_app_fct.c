/**
  ******************************************************************************
  * @file    mc_app_fct.c
  * @author  Motor Control SDK Team, ST Microelectronics
  * @brief   This file implements default motor control app hooks.
  *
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
  * @ingroup MCAppHooks
  */

/* Includes ------------------------------------------------------------------*/
#include "mc_type.h"
#include "mc_app_fct.h"
 
 /** @addtogroup DynamicLoops
  * @{
  */

/**
 * @addtogroup MCAppHooks Motor Control Applicative hooks
 * @brief User defined functions that are called in the Motor Control tasks.
 *
 *
 * @{
 */

/**
 * @brief Hook function called right before the end of the MCboot function.
 * 
 * 
 * 
 */
__weak void MC_APP_BootHook(void)
{
 
}

/**
 * @brief Hook function called right after the Medium Frequency Task for Motor M1.
 * 
 * 
 * 
 */
__weak void MC_APP_PostMediumFrequencyHook_M1(void)
{
 
  /* 
   * This function can be overloaded or the application can inject
   * code into it that will be executed right after the Medium
   * Frequency Task of Motor 1
   */
  
}

/** @} */

/** @} */


/************************ (C) COPYRIGHT 2026 STMicroelectronics *****END OF FILE****/
