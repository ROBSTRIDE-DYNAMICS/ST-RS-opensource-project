/**
  ******************************************************************************
  * @file    otf_foc.h
  * @author  Motor Control SDK Team, ST Microelectronics
  * @brief   This file is part of the Motor Control SDK.
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under Ultimate Liberty license
  * SLA0044, the "License"; You may not use this file except in compliance with
  * the License. You may obtain a copy of the License at:
  *                             www.st.com/SLA0044
  *
  ******************************************************************************
  */
/* otf_foc.h */

#include "mc_type.h"

/**
  * @brief OTF_Handle_t handle definition
  *
  */
typedef struct
{
  Currents_Idq_t UserInput;       /* User input to be set again after OTF detection, to avoid unwanted torque during OTF procedure. */
  fixp30_t SpeedThreshold;        /* Speed threshold above which the motor is started on the fly. */
  bool OTFongoing;                /* Flag raised when OTF procedure is ongoing. */
  bool OTFabort;                  /* Flag raised when OTF procedure is aborted. */
  
} OTF_Handle_t;

/**
  * @brief Returns the state of the OnTheFly procedure.
  * @param  pHandle: handler of the current instance of the OTF_Handle_t component
  * @retval bool: true if procedure is ongoing.
  */
static inline bool OTF_FOC_IsOngoing( OTF_Handle_t *pHandle)
{
  return ((MC_NULL ==  pHandle) ? false : pHandle->OTFongoing);
}

/**
  * @brief Returns the abort flag.
  * @param  pHandle: handler of the current instance of the OTF_Handle_t component
  * @retval bool: true if procedure was aborted.
  */
static inline bool OTF_FOC_IsAborted( OTF_Handle_t *pHandle)
{
  return ((MC_NULL ==  pHandle) ? false : pHandle->OTFabort);
}