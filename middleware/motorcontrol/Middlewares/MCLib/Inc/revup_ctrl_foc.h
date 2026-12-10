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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef REVUP_CTRL_FOC_H
#define REVUP_CTRL_FOC_H

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

/* Includes ------------------------------------------------------------------*/

/** @addtogroup FOC_LLAPI
  * @{
  */

/** @addtogroup RevUpCtrlFOC
 * @{
 */
  
/* Includes ------------------------------------------------------------------*/
#include "mc_type.h"
#include "speed_torq_ctrl.h"


/* Exported constants --------------------------------------------------------*/
/* Exported constants --------------------------------------------------------*/
/**
  * @brief Maximum number of phases allowed for RevUp process.
  *
  */
#define RUC_MAX_PHASE_NUMBER 5u

/**
  * @brief RevUpCtrl_PhaseParams_t structure used for phases definition
  *
  */
typedef struct
{
uint16_t durationms;     /* @brief Duration of the RevUp phase. This parameter is expressed in millisecond.*/
float finalSpeed;        /* @brief Mechanical speed at the end of the RevUpphase.*/
float finalCurrent;      /* @brief Motor current reference imposed by STC at the end of
                            RevUp phase. This value represents actually the Iq current expressed in digit.*/
} RevUpCtrl_PhaseParams_t;

/**
  * @brief  Handle structure of the RevUpCtrl.
  *
  */

typedef struct
{
  RevUpCtrl_PhaseParams_t ParamsData[RUC_MAX_PHASE_NUMBER]; /*!< @brief Start up Phases sequences used by RevUp
                                                                 controller. Up to five phases can be used for the start-up. */
  STC_Handle_t *pSTC;                                       /*!< @brief Speed and torque controller object used by
                                                                 RevUpCtrl.*/
  FLASH_Params_t const *flashParams;                        /*!< Pointer on the scaling parameters. */  
  fixp30_t SpeedReference;                                  /*!< @brief Speed reference to be set at the end of the RevUp procedure. 
                                                                 Expressed in the unit defined by #SPEED_UNIT. */       
  fixp16_t SpeedRamp;                                       /*!< @brief Acceleration ramp to be set at the end of the RevUp procedure. 
                                                                 Expressed in the unit defined by #SPEED_UNIT/s. */
  fixp16_t IdRef;                                           /*!< @brief Id reference to be set at the end of the RevUp procedure. 
                                                                 Expressed in the unit defined by #CURRENT_UNIT. */
  fixp16_t IqRef;                                           /*!< @brief Iq reference to be set at the end of the RevUp procedure. 
                                                                 Expressed in the unit defined by #CURRENT_UNIT. */
  float prevfinalSpeed;                                     /*!< @brief Mechanical speed at the end of the previous RevUp phase. 
                                                                 Expressed in the unit defined by #SPEED_UNIT. 
                                                                 This parameter is used to compute the acceleration ramp. */
  float prevfinalCurrent;                                   /*!< @brief Current reference imposed by STC at the end of the previous RevUp phase. 
                                                                 Expressed in the unit defined by #CURRENT_UNIT. 
                                                                 This parameter is used to compute the current ramp. */
  fixp30_t Amp_ramp_pu_per_isr;                             /*!< @brief Current ramp per ISR in per-unit. */
  fixp30_t Id_ref_active_pu;                                /*!< @brief Active Id reference in per-unit. */
  fixp30_t Id_ref_ramped_pu;                                /*!< @brief Ramped Id reference in per-unit. */

  uint16_t RUCFrequencyHz;                                  /*!< Frequency call to main RevUp procedure RUC_Exec.
                                                                 This parameter is equal to speed loop frequency. */
  int16_t StartingMecAngle;                                 /*!< Starting angle of programmed RevUp.*/
  uint16_t PhaseRemainingTicks;                             /*!< Number of clock events remaining to complete the
                                                                 phase. */
  uint8_t Direction;                                        /*!< Motor direction.
                                                                 This parameter can be any value -1 or +1 */
  uint16_t MinStartUpValidSpeed;                            /*!< @brief Minimum rotor speed required to validate the
                                                                 startup.
                                                                 This parameter is expressed in SPEED_UNIT */
  uint8_t StageCnt;                                         /*!< @brief Counter of executed phases.
                                                                 This parameter can be any value from 0 to 5 */
} Revup_Handle_t;

/**
* Set Speed, Id Current and Ramp parameters for the current phase of the RevUp procedure
*/
void RUC_SetParams(Revup_Handle_t *pHandle);

/**
* Performs the revup procedure. It shall be called during the
* START state
* returns true if HSO has converged and speed exceeds
*/
bool RUC_run(Revup_Handle_t *pHandle);
/**
* Performs a reset of the component. It shall be called during the
* START state
* returns true if HSO has converged and speed exceeds
*/
void RUC_reset(Revup_Handle_t *pHandle, uint8_t Direction);

/**
  * @}
  */

/**
  * @}
  */


#ifdef __cplusplus
}
#endif /* __cpluplus */

#endif /* REVUP_CTRL_FOC_H */

/******************* (C) COPYRIGHT {{year}} STMicroelectronics *****END OF FILE****/
