/**
  ******************************************************************************
  * @file    open_loop.c
  * @author  Motor Control SDK Team, ST Microelectronics
  * @brief   This file provides firmware functions that implement the features
  *          of the Open Loop component.
  *
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2026 ST Microelectronics.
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
  
/* Includes ------------------------------------------------------------------*/
#include "mc_type.h"
#include "open_loop.h"

/** @addtogroup FOC_LLAPI
  * @{
  */

/** @addtogroup OpenLoop Open Loop Control
  * @brief Open Loop component of the Motor Control SDK
  *
  * Open Loop component allows to run the motor in open loop voltage mode. In that mode, the phase voltages are
  * forced independently from the measured currents. To do so, the routine OL_VqdConditioning() overwrites the 
  * voltage command Vdq in the FOC current controller task. The voltage level to apply can be set directly by the
  * user, with OL_UpdateVoltage(), or computed by OL_Calc() if the V/F mode is selected. In that mode, the voltage 
  * level depends on the speed, the slope and the offset selected by the user. 
  *
  * @{
  */

/* Private defines -----------------------------------------------------------*/

/**
  * @brief  Initializes OpenLoop variables. It should be called 
  *         once during Motor Control initialization.
  * @param  pHandle: Pointer on Handle structure of OpenLoop feature.
  * @param  flashParams: Pointer on flash parameters structure.
  */
void OL_Init(OL_Handle_t *pHandle, FLASH_Params_t const *flashParams)
{
  pHandle->Hz_pu_to_step_per_isr = FIXP30(flashParams->scale.frequency * pHandle->isrTime_s);
  pHandle->_Super.ElAngle = FIXP30(0.0f);
}

/**
  * @brief  Updates the open loop electrical angle
  *         this routines is necessary when open loop mode is selected
  * @param  pHandle: speed & position feedback control handler
  * @param  speedRef: electrical speed reference
  */
void OL_UpdateAngle(OL_Handle_t *pHandle, fixp30_t speedRef)
{
  fixp30_t angle_step_pu = FIXP30_mpy(speedRef, pHandle->Hz_pu_to_step_per_isr);
  fixp30_t angle_pu = pHandle->_Super.ElAngle;
  angle_pu += angle_step_pu;
  angle_pu &= (FIXP30(1.0f) - 1);
  pHandle->_Super.ElAngle = angle_pu;
}

/**
  * @brief  Computes phase voltage to apply according to average mechanical speed (V/F Mode).
  *         It should be called during background task.
  * @param  pHandle: Pointer on Handle structure of OpenLoop feature.
  * @param  speedRef: Electrical speed reference.
  */
__weak void OL_DutyCalc(OL_Handle_t *pHandle, fixp30_t speedRef)
{
#ifdef NULL_PTR_CHECK_OPEN_LOOP
  if (MC_NULL == pHandle)
  {
    /* Nothing to do */
  }
  else
  {
#endif
    if (true ==  pHandle->VFMode)
    {
      /* V/F mode true means enabled */
      if (speedRef >= 0)
      {
        pHandle->duty = pHandle->VFOffset + (pHandle->VFSlope * speedRef);
      }
      else
      {
        pHandle->duty = pHandle->VFOffset - (pHandle->VFSlope * speedRef);
      }
    }
    else
    {
      /* Nothing to do */
    }
#ifdef NULL_PTR_CHECK_OPEN_LOOP
  }
#endif
}

/**
  * @}
  */

/**
  * @}
  */

/************************ (C) COPYRIGHT 2026 STMicroelectronics *****END OF FILE****/
