/**
  ******************************************************************************
  * @file    feed_forward_ctrl.h
  * @author  Motor Control SDK Team, ST Microelectronics
  * @brief   This file contains all definitions and functions prototypes for the
  *          Feed Forward Control component of the Motor Control SDK.
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under Ultimate Liberty license
  * SLA0044, the "License"; You may not use this file except in compliance with
  * the License. You may obtain a copy of the License at:
  *                             www.st.com/SLA0044
  *
  ******************************************************************************
  * @ingroup FeedForwardCtrl
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef FEEDFORWARDCTRL_H
#define FEEDFORWARDCTRL_H

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

/* Includes ------------------------------------------------------------------*/
#include "flash_parameters.h"
#include "mc_type.h"
#include "mc_curr_ctrl.h"


/** @addtogroup MCSDK
  * @{
  */

/** @addtogroup FeedForwardCtrl
  * @{
  */

/**
  * @brief Handle structure of the Feed-forward Component
  */
typedef struct
{
  Duty_Ddq_t          Dqdff;         /**< Feed Forward duty contribution in dq coordinates (Q30 per-unit) */
  fixp30_t            Ls_pu;         /**< Stator inductance in per-unit */
  fixp30_t            Flux_pu;       /**< Flux linkage in per-unit */
} FF_Handle_t;


/*
 * Initializes all the component variables
 */
void FF_Init(FF_Handle_t *pHandle, FLASH_Params_t const *flashParams);

/*
 * It should be called before each motor restart and clears the Feed-forward
 * internal variables.
 */
void FF_Clear(FF_Handle_t *pHandle);

/*
 * It implements Feed-forward controller by computing new Dqdff value.
 * This will be then summed up to duty output in FF_DqdConditioning
 * method.
 */
void FF_DqdComputation(FF_Handle_t *pHandle, Currents_Idq_t Iqdref_pu, fixp30_t oneOverUdc_pu, fixp30_t speed_pu);

/*
 * It returns duty components computed as input plus Feed-forward action,
 * then applies per-axis saturation using maxModulation.
 */
Duty_Ddq_t FF_DqdConditioning(FF_Handle_t *pHandle, Duty_Ddq_t Dqd, fixp30_t maxModulation);

/*
 * Use this method to get present values for the Dqd Feed-forward
 * components.
 */
Duty_Ddq_t FF_GetDqdff(const FF_Handle_t *pHandle);

/**
  * @}
  */

/**
  * @}
  */

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* FEEDFORWARDCTRL_H */

/************************ (C) COPYRIGHT 2025 STMicroelectronics *****END OF FILE****/
