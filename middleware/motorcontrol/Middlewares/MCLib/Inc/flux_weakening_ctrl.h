/**
  ******************************************************************************
  * @file    flux_weakening_ctrl.h
  * @author  Motor Control SDK Team, ST Microelectronics
  * @brief   This file provides all definitions and functions prototypes for the 
  *          Flux Weakening Control component of the Motor Control SDK.
  *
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
  * @ingroup FluxWeakeningCtrl
  */
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef FLUXWEAKENINGCTRL_H
#define FLUXWEAKENINGCTRL_H

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

/* Includes ------------------------------------------------------------------*/
#include "mc_type.h"
#include "flash_parameters.h"

/** @addtogroup FOC_LLAPI
  * @{
  */

/** @addtogroup FluxWeakeningCtrl
  * @{
  */

/**
  * @brief  Flux Weakening Control Component handle structure
  */
typedef struct
{
  PIDREG_SPEED_s  PID_FW;                /**< @brief Dedicated PID for Flux Weakening */
  fixp30_t        FW_V_Ref;              /**< @brief Voltage reference, expressed in tenth ofpercentage points. */
  fixp30_t        Vmax;                  /**< @brief Maximum reachable voltage */
  fixp30_t        Uaverage;              /**< @brief Average stator voltage amplitude, computed from duties. */
  fixp30_t        IdRefOffset;           /**< @brief Id reference offset. */
  fixp30_t        ModulationLimit;       /**< @brief Circle limitation maximum allowed module. */
  fixp30_t        DefaultFW_V_Ref;       /**< @brief Default flux weakening voltage reference */
  fixp30_t        DemagCurrent;          /**< @brief Motor's demagnetisation current */
  fixp30_t        NominalSqCurr;         /**< @brief Squared motor nominal current */
  uint16_t        VoltageFilterShift;    /**< @brief Low Pass Filter bandwidth expressed as power of 2 */
} FW_Handle_t;

/* Exported functions ------------------------------------------------------- */

/**
  * Initializes flux weakening component handler
  */
void FW_Init(FW_Handle_t *pHandle,  FLASH_Params_t const *flashParams, const float pid_freq_hz, const float id_demag_amp);

/**
  * Clears the flux weakening internal variables
  */
void FW_Clear(FW_Handle_t *pHandle);

/**
  * Computes Iqdref according the flux weakening algorithm
  */
Currents_Idq_t FW_CalcCurrRef(FW_Handle_t *pHandle, PIDREG_SPEED_s *pPIDSpeed, Currents_Idq_t Iqdref);

/**
  * Applies a low-pass filter on both  Vqd voltage components
  */
void FW_DataProcess(FW_Handle_t *pHandle, Voltages_Uab_t Uab, fixp30_t Vbus);

/**
  * Returns the present value of voltage actually used by flux
  * weakening algorihtm
  */
fixp30_t FW_GetAvVAmplitude(FW_Handle_t *pHandle);

/**
  * @brief  Returns the present voltage actually used by flux
  *         weakening algorihtm as percentage of available voltage.
  * @param  pHandle pointer to flux weakening component handler.
  * @retval uint16_t Present averaged phase stator voltage value, expressed in
  *         percentage of available voltage.
  */
static inline float_t FW_GetAvVPercentage(FW_Handle_t *pHandle)
{
#ifdef NULL_PTR_CHECK_FLUX_WEAK
  return ((NULL == pHandle) ? 0U
          : (float_t)((float_t)(pHandle->Uaverage) / (float_t)(pHandle->Vmax));
#else
  return (float_t)((float_t)(pHandle->Uaverage) / (float_t)(pHandle->Vmax));
#endif
}

/**
  * @brief  Returns the voltage target value used by flux
  *         weakening algorihtm.
  * @param  pHandle pointer to flux weakening component handler.
  * @retval int16_t Current voltage target value.
  */
static inline fixp30_t FW_GetVref(FW_Handle_t *pHandle)
{
#ifdef NULL_PTR_CHECK_FLUX_WEAK
  return ((NULL == pHandle) ? 0U : pHandle->FW_V_Ref);
#else
  return (pHandle->FW_V_Ref);
#endif
}

/**
  * @brief  Sets a new voltage reference for the flux weakening algorithm.
  * @param  pHandle pointer to flux weakening component handler.
  * @param  NewVref New voltage target, expressed in fixp30_t, percentage
  *         of available voltage.
  */
static inline void FW_SetVref(FW_Handle_t *pHandle, fixp30_t NewVref)
{
#ifdef NULL_PTR_CHECK_FLUX_WEAK
  if (NULL == pHandle)
  {
    /* Nothing to do */
  }
  else
  {
#endif
    pHandle->FW_V_Ref = NewVref;
#ifdef NULL_PTR_CHECK_FLUX_WEAK
  }
#endif
}

/**
  * @}
  */

/**
  * @}
  */

#ifdef __cplusplus
}
#endif /* __cpluplus */

#endif /* FLUXWEAKENINGCTRL_H */

/************************ (C) COPYRIGHT 2025 STMicroelectronics *****END OF FILE****/
