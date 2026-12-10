/**
  ******************************************************************************
  * @file    mc_tasks.h 
  * @author  Motor Control SDK Team, ST Microelectronics
  * @brief   This file implementes tasks definition.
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
  * @ingroup MCTasks
  */ 

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef MCTASKS_H
#define MCTASKS_H

/* Includes ------------------------------------------------------------------*/
#include "mc_type.h"


#ifdef __cplusplus
 extern "C" {
#endif /* __cplusplus */


/** @addtogroup COMMON_MC
  * @{
  */

/** @addtogroup DynamicLoops Dynamic loops
  * @{
  */

/** @addtogroup MCTasks Motor Control Tasks
  * @{
  */

#define STOPPERMANENCY_MS_M1              ((uint16_t)400)
#define STOPPERMANENCY_TICKS_M1           (uint16_t)((SYS_TICK_FREQUENCY * STOPPERMANENCY_MS_M1)  / ((uint16_t)1000))

/* Initializes the Motor subsystem core according to user defined parameters */
void MCboot(void);

/* Runs all the Tasks of the Motor Control cockpit */
void MC_RunMotorControlTasks(void);

/* Executes the Medium Frequency Task functions for each drive instance */
void MC_Scheduler(void);

/* Executes safety checks (e.g. bus voltage and temperature) for all drive instances */
void TSK_SafetyTask(void);

/* */
void FOC_Init(void);

/* */
void FOC_Clear(uint8_t bMotor);
void FOC_Start(void);

/* Executes the Motor Control duties that require a high frequency rate and a precise timing */
uint8_t TSK_HighFrequencyTask(uint8_t bMotorNbr);

uint8_t FOC_HighFrequencyTask(uint8_t bMotorNbr);


/* */
void TSK_SetStopPermanencyTime_M1(uint16_t hTickCount);

/* */
bool TSK_StopPermanencyTimeHasElapsed_M1(void);

/* */
void TSK_SetChargeBootCapDelay_M1(uint16_t hTickCount);

/* */
bool TSK_ChargeBootCapDelayHasElapsed_M1(void);


/* Puts the Motor Control subsystem in in safety conditions on a Hard Fault */
void TSK_HardwareFaultTask(void);

/* Locks GPIO pins used for Motor Control to prevent accidental reconfiguration */
void mc_lock_pins(void);

/**
  * @}
  */

/**
  * @}
  */

/**
  * @}
  */

#ifdef __cplusplus
}
#endif /* __cpluplus */

#endif /* MCTASKS_H */
/******************* (C) COPYRIGHT 2025 STMicroelectronics *****END OF FILE****/
