/**
  ******************************************************************************
  * @file    encoder_speed_pos_fdbk.h
  * @author  Motor Control SDK Team, ST Microelectronics
  * @brief   This file contains all definitions and functions prototypes for the
  *          Encoder Speed & Position Feedback component of the Motor Control SDK.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef ENCODER_SPEEDNPOSFDBK_H
#define ENCODER_SPEEDNPOSFDBK_H

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

/* Includes ------------------------------------------------------------------*/
#include "speed_pos_fdbk.h"
#include "flash_parameters.h"

/** @addtogroup SpeednPosFdbk
   * @{
   */

/** @addtogroup Encoder
  * @{
  */

/* Exported constants --------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/


/**
  * @brief  ENCODER class parameters definition
  */
typedef struct
{
  SpeednPosFdbk_Handle_t _Super;                     /*!< SpeednPosFdbk  handle definition. */
  TIM_TypeDef *TIMx;                                 /*!< Timer used for ENCODER sensor management.*/
  uint32_t ICx_Filter;                                /*!< Input Capture filter selection */
  fixp30_t isrFreq_Hz;
  fixp30_t fe_filter;
  FIXP_scaled_t speed_gain;
  fixp30_t MecAngle;                      
  uint16_t PulseNumber;                              /*!< Number of pulses per revolution, provided by each
                                                          of the two encoder signals, multiplied by 4 */
  uint8_t bElToMecRatio;   
} ENCODER_Handle_t;


/* It initializes the hardware peripherals (TIMx, GPIO and NVIC)
 * required for the speed position sensor management using ENCODER
 * sensors */
void ENC_Init(ENCODER_Handle_t *pHandle, FLASH_Params_t const *flashParams);

/* It calculates the rotor electrical and mechanical angle, on the basis
 * of the instantaneous value of the timer counter */
fixp30_t ENC_CalcAngle(ENCODER_Handle_t *pHandle);

/* It set instantaneous rotor mechanical angle */
void ENC_SetMecAngle(ENCODER_Handle_t *pHandle, fixp30_t MecAngle_pu);

/**
  * @}
  */

/**
  * @}
  */

#ifdef __cplusplus
}
#endif /* __cpluplus */

#endif /*ENCODER_SPEEDNPOSFDBK_H*/

/******************* (C) COPYRIGHT 2025 STMicroelectronics *****END OF FILE****/
