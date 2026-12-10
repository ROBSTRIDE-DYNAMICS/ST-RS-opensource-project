/**
  ******************************************************************************
  * @file    encoder_speed_pos_fdbk.c
  * @author  Motor Control SDK Team, ST Microelectronics
  * @brief   This file provides firmware functions that implement the following features
  *          of the Encoder component of the Motor Control SDK:
  *           - computes and stores average mechanical speed
  *           - computes and stores average mechanical acceleration
  *           - computes and stores  the instantaneous electrical speed
  *           - calculates the rotor electrical and mechanical angle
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
  * @ingroup Encoder
  */

/* Includes ------------------------------------------------------------------*/
#include "encoder_speed_pos_fdbk.h"
#include "mc_type.h"
#include "mc_config.h"
#include "speed_pos_fdbk.h"

/** @addtogroup SpeednPosFdbk
  * @{
  */

/** @addtogroup Encoder Encoder Speed & Position Feedback
  * @brief Quadrature Encoder based Speed & Position Feedback implementation
  *
  * This component is used in applications controlling a motor equipped with a quadrature encoder.
  *
  * This component uses the output of a quadrature encoder to provide a measure of the speed and
  * the motor rotor position.
  *
  * More detail in [Encoder Speed & Position Feedback module](rotor_speed_pos_feedback_qenc.md).
  *
  * @{
  */

/* Private defines -----------------------------------------------------------*/

fixp30_t ENC_angle_delta(const fixp30_t angle_a_pu, const fixp30_t angle_b_pu);


/**
  * @brief  It initializes the hardware peripherals
            required for the speed position sensor management using ENCODER
            sensors.
  * @param  pHandle: handler of the current instance of the encoder component
  */
__weak void ENC_Init(ENCODER_Handle_t *pHandle, FLASH_Params_t const *flashParams)
{
#ifdef NULL_PTR_CHECK_ENC_SPD_POS_FDB
  if (NULL == pHandle)
  {
    /* Nothing to do */
  }
  else
  {
#endif
    TIM_TypeDef *TIMx = pHandle->TIMx;

    /* Reset counter */
    LL_TIM_SetCounter(TIMx, 0);

    pHandle->_Super.ElSpeedLP = FIXP30(0);
    FIXPSCALED_floatToFIXPscaled((flashParams->motor.polePairs * pHandle->isrFreq_Hz / flashParams->scale.frequency ), &pHandle->speed_gain);

    /* Set IC filter for both channel 1 & 2 */
    LL_TIM_IC_SetFilter(TIMx, LL_TIM_CHANNEL_CH1, ((uint32_t)pHandle->ICx_Filter));
    LL_TIM_IC_SetFilter(TIMx, LL_TIM_CHANNEL_CH2, ((uint32_t)pHandle->ICx_Filter));

#ifdef NULL_PTR_CHECK_ENC_SPD_POS_FDB
  }
#endif
}

/**
  * @brief  It calculates the rotor electrical and mechanical angle, on the basis
  *         of the instantaneous value of the timer counter.
  * @param  pHandle: handler of the current instance of the encoder component
  * @retval Measured electrical angle in [s16degree](measurement_units.md) format.
  */
__weak fixp30_t ENC_CalcAngle(ENCODER_Handle_t *pHandle)
{
#ifdef NULL_PTR_CHECK_ENC_SPD_POS_FDB
  if (NULL == pHandle)
  {
  }
  else
  {
#endif

    uint16_t TIM_Cnt;
    /* PR 52926 We need to keep only the 16 LSB, bit 31 could be at 1
     if the overflow occurs just after the entry in the High frequency task */
    TIM_Cnt =  (LL_TIM_GetCounter(pHandle->TIMx) & UINT16_MAX);
    
    fixp30_t prev_angle_el_pu = pHandle->MecAngle;

    fixp30_t encoder_raw_pu = FIXP_MPY(TIM_Cnt, FIXP30(1.0f/pHandle->PulseNumber), 0); /* Divide by PPR and convert to Q30 */
    pHandle->MecAngle = encoder_raw_pu; // mechanical angle 0..1
    pHandle->_Super.ElAngle = (pHandle->MecAngle * pHandle->bElToMecRatio) & (FIXP30(1.0f) - 1);

    /* Calculate speed from angle change */
    fixp30_t delta_angle = ENC_angle_delta(pHandle->MecAngle, prev_angle_el_pu);
    fixp30_t ElSpeed = FIXP_mpyFIXPscaled(delta_angle, &pHandle->speed_gain);
    pHandle->_Super.ElSpeedLP += FIXP30_mpy((ElSpeed - pHandle->_Super.ElSpeedLP), pHandle->fe_filter);
    pHandle->_Super.ElSpeed = pHandle->_Super.ElSpeedLP;

#ifdef NULL_PTR_CHECK_ENC_SPD_POS_FDB
  }
#endif
  /*Returns rotor electrical angle*/
  return (pHandle->_Super.ElAngle);
}

fixp30_t ENC_angle_delta(const fixp30_t angle_a_pu, const fixp30_t angle_b_pu)
{
	fixp30_t diff = angle_a_pu - angle_b_pu;
	if (diff > FIXP30(0.5f)) diff -= FIXP30(1.0f);
	if (diff < FIXP30(-0.5f)) diff += FIXP30(1.0f);
	return diff;
}

/**
  * @brief  It set instantaneous rotor mechanical angle.
  *         As a consequence, timer counter is computed and updated.
  * @param  pHandle: handler of the current instance of the encoder component
  * @param  MecAngle new value of rotor mechanical angle in pu format.
  */
__weak void ENC_SetMecAngle(ENCODER_Handle_t *pHandle, fixp30_t MecAngle_pu)
{
#ifdef NULL_PTR_CHECK_ENC_SPD_POS_FDB
  if (NULL == pHandle)
  {
    /* Nothing to do */
  }
  else
  {
#endif
    TIM_TypeDef *TIMx = pHandle->TIMx;

    uint16_t hAngleCounts = (uint16_t) (FIXP30_toF(MecAngle_pu) * pHandle->PulseNumber);
    TIMx->CNT = (uint16_t)hAngleCounts;

#ifdef NULL_PTR_CHECK_ENC_SPD_POS_FDB
  }
#endif
}

/**
  * @}
  */

/** @} */


/******************* (C) COPYRIGHT 2025 STMicroelectronics *****END OF FILE****/
