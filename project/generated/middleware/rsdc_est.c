/**
 ******************************************************************************
 * @file    rsdc_est.c
 * @author  Motor Control SDK Team, ST Microelectronics
 * @brief   This file implements Rs DC estimation routines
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
 * @ingroup rsdcest
 */

/* Includes ------------------------------------------------------------------*/
#include "rsdc_est.h"
#include "mc_parameters_foc.h"
#include "parameters_conversion.h"

/** @addtogroup MCSDK
  * @{
  */

/** @addtogroup rsdcest Rs DC estimation
  * @brief RS DC estimator component of the Motor Control SDK
  * @{
  */

/**
 * @defgroup rsdcest
 *
 * @brief Rs DC estimation process
 *
 * The resistance estimator starts with an offset corrected inverter, running at 50%
 * duty. Current @f$i_d@f$ is ramped up to a preset value in about 250 ms to allow for
 * smooth alignment in case the rotor is mis-aligned. During the ramp-up, filters
 * are calculated at interrupt frequency to low-pass filter @f$u_{\alpha\beta LP}@f$ and @f$i_{\alpha\beta LP}@f$
 * After about 750 ms from the start of the ramp, the resistance is estimated by 
 * @f$ Rs = \frac {u_{\alpha\beta LP}}{i_{\alpha\beta LP}} @f$.
 * Figure below shows the sequence for a mis-aligned motor that aligns after 300 ms
 * after the start of the ramp. The ZeST injection is started half-way the ramp-down
 * to ensure demodulator readiness at the transit to speed or torque control.
 *
 * ![](rsdc_est.png)
 * 
 * @{
 */

/* Private define ------------------------------------------------------------*/

/* Private variables----------------------------------------------------------*/

/* Performs the CPU load measure of FOC main tasks. */

/* Private functions ---------------------------------------------------------*/

/**
  * @brief  Initializes Rs DC estimation process
  * @param  pFOCVars: FOCvars data structure
  * @param  pRsDCEst: Rs DC estimation data structure  
  */
void RsDC_estimationInit(RsDCEstimation_Handle_t *pRsDCEst, FLASH_Params_t const *flashParams)
{
}

/**
  * @brief  Executes Rs DC estimation process
  * @param  pFOCVars: FOCvars data structure
  * @param  pRsDCEst: Rs DC estimation data structure  
  */
void RsDC_estimationRun(RsDCEstimation_Handle_t *pRsDCEst, MC_ControlMode_t controlMode)
{
}

/**
  * @brief  Rs DC estimation filtering routine
  *
  * The routines applies a low pass filter on @f$ \alpha\beta @f$ currents and voltages.
  * The output is then used during Rs DC estimation.  
  *
  * @param  pRsDCEst: Rs DC estimation data structure  
  * @param  Iab_in_pu: input currents in @f$ \alpha\beta @f$ coordinates 
  * @param  Uab_in_pu: input voltages in @f$ \alpha\beta @f$ coordinates 
  */
void RsDC_estimationFiltering(RsDCEstimation_Handle_t *pRsDCEst,   Currents_Iab_t   *Iab_in_pu,  Voltages_Uab_t   *Uab_in_pu)
{
}

/**
 * @}
 */

/**
 * @}
 */

/**
 * @}
 */

/************************ (C) COPYRIGHT 2026 STMicroelectronics *****END OF FILE****/