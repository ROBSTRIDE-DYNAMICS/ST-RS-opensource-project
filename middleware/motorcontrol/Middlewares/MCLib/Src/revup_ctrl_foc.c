/**
  ******************************************************************************
  * @file    revup_ctrl_foc.c
  * @author  Motor Control SDK Team, ST Microelectronics
  * @brief   This file provides the functions that implement the features
  *          of the Rev-Up Control component for the Motor Control SDK.
  *
  ******************************************************************************
  * @attention
  *
  * Copyright (c) {{year}} STMicroelectronics.
  * All rights reserved.
  *
  * This software component is licensed by ST under Ultimate Liberty license
  * SLA0044, the "License"; You may not use this file except in compliance with
  * the License. You may obtain a copy of the License at:
  *                             www.st.com/SLA0044
  *
  ******************************************************************************
  * @ingroup RevUpCtrlFOC
  */

/* Includes ------------------------------------------------------------------*/
#include "revup_ctrl_foc.h"

/** @addtogroup FOC_LLAPI
  * @{
  */

  /** @addtogroup RevUpCtrlFOC Rev-Up Control FOC
  * @brief Rev-Up Control component of the Motor Control SDK
  *
  * Used to start up the motor with a set of pre-programmed phases.
  *
  * The number of phases of the Rev-Up procedure range is from 0 to 5.
  * The Rev-Up controller must be called at medium frequency task .
  *
  * @{
  */
  
  
/**
* @brief  Set Speed, Id Current and Ramp parameters for the current phase of the RevUp procedure
* @param  pHandle pointer on RevUp component instance.
* @retval none
*/
void RUC_SetParams(Revup_Handle_t *pHandle)
{
  const RevUpCtrl_PhaseParams_t *stage = &pHandle->ParamsData[pHandle->StageCnt];

  /* Set Speed */
  fixp30_t speed_pu = FIXP30((float)stage->finalSpeed / pHandle->flashParams->scale.frequency);
  pHandle->pSTC->speed_ref_pu = (pHandle->Direction == 1) ? speed_pu : -speed_pu;
  pHandle->pSTC->speed_ref_active_pu = pHandle->pSTC->speed_ref_pu;

  /* Set Id Current */
  fixp30_t id_ref_pu = FIXP30((float)stage->finalCurrent / pHandle->flashParams->scale.current);
  fixp30_t i_max_pu = (fixp30_t)pHandle->pSTC->I_max_pu;
  id_ref_pu = FIXP_sat(id_ref_pu, i_max_pu, -i_max_pu);

        
  if (stage->durationms != 0U)
  {
    /* Set Speed ramp */
    float deltaSpeed = stage->finalSpeed - pHandle->prevfinalSpeed;
    STC_SetSpeedRamp(pHandle->pSTC, pHandle->flashParams, deltaSpeed, stage->durationms);
	
    /* Set Id Current ramp */
    pHandle->Id_ref_active_pu = id_ref_pu;
    
    float deltaCurrent = stage->finalCurrent - pHandle->prevfinalCurrent;
    float duration_s = stage->durationms / 1000.0f;
    float amp_ramp_pu_per_isr = (deltaCurrent / pHandle->flashParams->scale.current) /
                                (duration_s * pHandle->pSTC->PIDSpeed.pid_freq_hz);

    pHandle->Amp_ramp_pu_per_isr = FIXP30(amp_ramp_pu_per_isr);
  }
  else
  {
    /* If duration is zero, set ramped values directly */
    pHandle->Id_ref_ramped_pu = id_ref_pu;
    pHandle->pSTC->speed_ref_ramped_pu = pHandle->pSTC->speed_ref_active_pu;
  }

  /* Save revious target speed and current */
  pHandle->prevfinalSpeed = stage->finalSpeed;
  pHandle->prevfinalCurrent = stage->finalCurrent;

}

/**
* @brief  Performs the revup procedure. It shall be called during the
* START state
* @param  pHandle pointer on RevUp component instance.
* @retval false if the revup sequence is completed, true otherwise.
*/
bool RUC_run(Revup_Handle_t *pHandle){
  bool retVal = true;
  
  if (pHandle->PhaseRemainingTicks > 0U)
  {
    /* Decrease the PhaseRemainingTicks */
    pHandle->PhaseRemainingTicks--;
  } /* PhaseRemainingTicks > 0 */
  else
  {
    /* Nothing to do */
  }
  if (0U == pHandle->PhaseRemainingTicks)
  {
    if (RUC_MAX_PHASE_NUMBER >= pHandle->StageCnt)
    {
      /* Set Speed, Id Current and ramp parameters */
      RUC_SetParams(pHandle);
      /* Compute PhaseRemainingTicks */
      pHandle->PhaseRemainingTicks = (uint16_t)((((uint32_t)pHandle->ParamsData[pHandle->StageCnt].durationms)
                                                  * ((uint32_t)pHandle->RUCFrequencyHz)) / 1000U );
      pHandle->PhaseRemainingTicks++;

      /* Increases the rev up stages counter */
      pHandle->StageCnt++;  
            
    }
    else
    {
      retVal = false;
    }
  }
  else
  {
    /* Nothing to do */
  }    
  
  /* Id reference ramping */
  fixp30_t current_ramp = pHandle->Amp_ramp_pu_per_isr;
  fixp30_t current_delta_pu = pHandle->Id_ref_active_pu - pHandle->Id_ref_ramped_pu;
  pHandle->Id_ref_ramped_pu += FIXP_sat(current_delta_pu, current_ramp, -current_ramp);    
  pHandle->pSTC->Idq_ref_pu.D = pHandle->Id_ref_ramped_pu;
    
  return retVal;
}

/**
* @brief  Performs a reset of the component. It shall be called during the
* START state
* @param  pHandle pointer on RevUp component instance.
* @param  Direction direction of the revup.
* @retval none
*/
void RUC_reset(Revup_Handle_t *pHandle, uint8_t Direction)
{
  if ((pHandle == NULL) || (pHandle->pSTC == NULL)) {
    return;
  }
  
  /* Set direction */
  pHandle->Direction = Direction;
  
  /* Initializes the rev up */
  pHandle->StageCnt = 0;
  pHandle->prevfinalSpeed = 0;
  pHandle->prevfinalCurrent = 0;
  pHandle->Id_ref_ramped_pu = 0;

    /* Set Idq ref to zero */
  pHandle->pSTC->Idq_ref_pu.Q = 0;
  pHandle->pSTC->Idq_ref_pu.D = 0;
  
  /* Set Speed, Current and ramp parameters */
  RUC_SetParams(pHandle);

  /* Compute PhaseRemainingTicks */
  pHandle->PhaseRemainingTicks = (uint16_t)((((uint32_t)pHandle->ParamsData[pHandle->StageCnt].durationms)
                                             * ((uint32_t)pHandle->RUCFrequencyHz))
                                              / 1000U );
  pHandle->PhaseRemainingTicks++;

  /* Set the next phase */
  pHandle->StageCnt++;

}

/**
  * @}
  */

/**
  * @}
  */

/******************* (C) COPYRIGHT {{year}} STMicroelectronics *****END OF FILE****/
