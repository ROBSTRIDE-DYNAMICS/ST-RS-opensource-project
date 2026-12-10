/**
  ******************************************************************************
  * @file           : mx_motorcontrol.c
  * @author         : Motor Control SDK Team, ST Microelectronics
  * @brief          : motorControl SDK initialization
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
  *
  * @ingroup MCInterface
  */
//cstat -MISRAC2012-Rule-21.1
#include "main.h"
//cstat +MISRAC2012-Rule-21.1
#include "mc_tasks.h"
#include "mx_motorcontrol.h"
#include "mx_def.h"

/** @addtogroup MCSDK
  * @{
  */

/** @addtogroup MCInterface
  * @{
  */

/**
 * @brief Initializes and configures the Motor Control Subsystem
 *
 * This function initializes and configures all the structures and components needed
 * for the Motor Control subsystem required by the Application. It expects that
 * all the peripherals needed for Motor Control purposes are already configured but
 * that their interrupts are not enabled yet. 
 *
 * CubeMX calls this function after all peripherals initializations and 
 * before the NVIC is configured
 */
system_status_t post_system_init_hook(void) 
{
  (void)HAL_CORTEX_SYSTICK_SetFreq(SYS_TICK_FREQUENCY); 

  /* Initialize the Motor Control Subsystem */
  MCboot();
  mc_lock_pins();

  return SYSTEM_OK;
}


/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/

