/**
  ******************************************************************************
  * @file    pqd_motor_power_measurement.h
  * @author  Motor Control SDK Team, ST Microelectronics
  * @brief   This file contains all definitions and functions prototypes for the
  *          PQD Motor Power Measurement component of the Motor Control SDK.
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
  * @ingroup pqd_motorpowermeasurement
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef PQD_MOTORPOWERMEASUREMENT_H
#define PQD_MOTORPOWERMEASUREMENT_H

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

/* Includes ------------------------------------------------------------------*/
#include "flash_parameters.h"

/** @addtogroup FOC_LLAPI
  * @{
  */

/** @addtogroup pqd_motorpowermeasurement
  * @{
  */

/**
 * @brief Handle of a PQD Motor Power Measurement component
 * 
 * PQD Motor Power Measurement components compute a value of the average electrical power 
 * flowing into a motor from the QD-frame @f$I_{qd}@f$ and @f$V_{qd}@f$ values.
 * 
 */
typedef struct
{
  const scaleFlashParams_t *pScaling;    /**< @brief Pointer to scaling parameters. */
  pFOCVars_t pFOCVars;                   /**< @brief Pointer to FOC vars. */
  fixp30_t AvrgElMotorPower;             /**< @brief Average measured motor power expressed in per-unit (pu) */
} PQD_MotorPowMeas_Handle_t;


/* Updates the average electrical motor power measure with the latest values of the DQ currents and voltages */
void PQD_CalcElMotorPower(PQD_MotorPowMeas_Handle_t *pHandle);

/* Clears the the int16_t digit average motor power value stored in the handle */
void PQD_Clear(PQD_MotorPowMeas_Handle_t *pHandle);

/**
  * @brief Returns an average value of the measured motor power expressed in Watts
  * 
  * This function converts the int16_t digit average motor power value stored in the handle
  * in a floating point value in Watts.
  * 
  * @param pHandle pointer on the related component instance.
  * @retval float_t The average measured motor power expressed in Watts.
  */
static inline float_t PQD_GetAvrgElMotorPowerW(const PQD_MotorPowMeas_Handle_t *pHandle)
{
  float_t PowerW = 0.0f;

  PowerW =  FIXP30_toF(pHandle->AvrgElMotorPower) * pHandle->pScaling->current * pHandle->pScaling->voltage;

  return PowerW;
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

#endif /* PQD_MOTORPOWERMEASUREMENT_H */

/************************ (C) COPYRIGHT 2025 STMicroelectronics *****END OF FILE****/
