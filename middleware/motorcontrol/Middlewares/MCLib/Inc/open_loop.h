/**
  ******************************************************************************
  * @file    open_loop.h
  * @author  Motor Control SDK Team, ST Microelectronics
  * @brief   This file contains all definitions and functions prototypes for the
  *          Open Loop component of the Motor Control SDK.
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
  * @ingroup OpenLoop
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef OPENLOOP_H
#define OPENLOOP_H

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

/* Includes ------------------------------------------------------------------*/
#include "flash_parameters.h"
#include "speed_pos_fdbk.h"
/** @addtogroup FOC_LLAPI
  * @{
  */

/** @addtogroup OpenLoop
  * @{
  */

/**
  * @brief  Sensorless component handler definition
  */
typedef struct
{
  SpeednPosFdbk_Handle_t _Super;
  float isrTime_s;
  fixp30_t Hz_pu_to_step_per_isr;
  fixp30_t duty;
  fixp30_t VFOffset;
  fixp30_t VFSlope;
  bool VFMode;
} OL_Handle_t;

/** Initializes OpenLoop variables. It should be called 
  *         once during Motor Control initialization.
  */
void OL_Init(OL_Handle_t *pHandle, FLASH_Params_t const *flashParams);

void OL_UpdateAngle(OL_Handle_t *pHandle, fixp30_t speedRef);

/**
  * @brief  Activates of the Voltage versus Frequency mode (V/F mode).
  * @param  pHandle: Pointer on Handle structure of OpenLoop feature.
  * @param  VFEnabling: Flag to enable the V/F mode.
  */
static inline void OL_VF(OL_Handle_t *pHandle, bool VFEnabling)
{
#ifdef NULL_PTR_CHECK_OPEN_LOOP
  if (MC_NULL == pHandle)
  {
    /* Nothing to do */
  }
  else
  {
#endif
    pHandle->VFMode = VFEnabling;
#ifdef NULL_PTR_CHECK_OPEN_LOOP
  }
#endif
}

/**
  * @brief  Sets Vqd according to open loop phase voltage. It should be 
  *         called during current controller task.
  * @param  pHandle: Pointer on Handle structure of OpenLoop feature.
  * @retval qd_t Vqd conditioned values.
  */
static inline void OL_VqdConditioning(const OL_Handle_t *pHandle, Duty_Ddq_t *Dqd)
{
  Dqd->Q = 0;
#ifdef NULL_PTR_CHECK_OPEN_LOOP
  Dqd->D = ((MC_NULL == pHandle) ? 0 : pHandle->duty);
#else
  Dqd->D = (pHandle->duty);
#endif
}

/** Computes phase voltage to apply according to average mechanical speed (V/F Mode).
  *         It should be called during background task.
  */
void OL_DutyCalc(OL_Handle_t *pHandle, fixp30_t speedRef);

/**
  * @}
  */

/**
  * @}
  */

#ifdef __cplusplus
}
#endif /* __cpluplus */

#endif /* OPENLOOP_H */

/************************ (C) COPYRIGHT 2025 STMicroelectronics *****END OF FILE****/
