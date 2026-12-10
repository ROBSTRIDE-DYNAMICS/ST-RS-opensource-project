/**
  ******************************************************************************
  * @file    speed_pos_fdbk.c
  * @author  Motor Control SDK Team, ST Microelectronics
  * @brief   This file provides firmware functions that implement the  features
  *          of the Speed & Position Feedback component of the Motor Control SDK.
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
  */

/* Includes ------------------------------------------------------------------*/
#include "speed_pos_fdbk.h"

/** @addtogroup FOC_LLAPI
  * @{
  */

/** @addtogroup SpeednPosFdbk Speed & Position Feedback
  *
  * @brief Speed & Position Feedback components of the Motor Control SDK
  *
  * These components provide the speed and the angular position of the rotor of a motor (both
  * electrical and mechanical). These informations are expressed in units defined into [measurement units](measurement_units.md).
  *
  * Several implementations of the Speed and Position Feedback feature are provided by the Motor
  * to account for the specificities of the motor used on the application:
  *
  * - @ref hall_speed_pos_fdbk "Hall Speed & Position Feedback" for motors with Hall effect sensors.
  * - @ref Encoder "Encoder Speed & Position Feedback" for motors with a quadrature encoder.
  * - @ref HSO "Encoder Speed & Position Feedback" for sensor-less motors.
  *
  *   For more information see the user manual [Speed position and sensorless BEMF reconstruction](speed_pos_sensorless_bemf_reconstruction.md).
  * @{
  */

/**
  * @brief  Returns the last computed rotor mechanical angle, expressed in [s16degrees](measurement_units.md).
  * @note   Both Hall sensor and Sensor-less application do not implement either mechanical angle computation or
  *         acceleration computation.
  * @param  pHandle: handler of the current instance of the SpeednPosFdbk component.
  * @retval int16_t rotor mechanical angle.
  *
  * - Mechanical angle frame is based on parameter @ref SpeednPosFdbk_Handle_t::bElToMecRatio "bElToMecRatio"
  * and, if occasionally provided through Encoder function of a measured mechanical angle, on information computed
  * thereof.
  * - Called to set a mechanical position ot the rotor.
  */
__weak fixp30_t SPD_GetAngle(const SpeednPosFdbk_Handle_t *pHandle)
{
  return pHandle->ElAngle;
}

/**
  * @brief  Returns the last computed average mechanical speed, expressed in
  *         the unit defined by [SPEED_UNIT](measurement_units.md).
  * @param  pHandle: handler of the current instance of the SpeednPosFdbk component.
  */
__weak fixp30_t SPD_GetElSpeedLP(const SpeednPosFdbk_Handle_t *pHandle)
{
  return pHandle->ElSpeedLP;
}

/**
  * @brief  Returns the last computed electrical speed, expressed in [dpp](measurement_units.md).
  * @param  pHandle: handler of the current instance of the SpeednPosFdbk component.
  * @retval int16_t rotor electrical speed ([dpp](measurement_units.md)).
  *
  * - The control period is the period on which the rotor electrical angle is computed thanks
  *   to HALL effect sensor functions.
  * - Called during feed-forward controller computation and during Motor profiling.
  */
__weak fixp30_t SPD_GetElSpeed(const SpeednPosFdbk_Handle_t *pHandle)
{
  return pHandle->ElSpeed;
}

#if defined (CCMRAM)
#if defined (__ICCARM__)
#pragma location = ".ccmram"
#elif defined (__CC_ARM) || defined(__GNUC__)
__attribute__((section(".ccmram")))
#endif
#endif

/**
  * @brief  Computes and returns through parameter @ref SpeednPosFdbk_Handle_t::pMecSpeedUnit "pMecSpeedUnit",
  *         the rotor average mechanical speed, expressed in the unit defined by
  *         @ref SpeednPosFdbk_Handle_t::SpeedUnit "SpeedUnit".
  * @param  pHandle: handler of the current instance of the SpeednPosFdbk component.
  *
  */
__weak bool SPD_IsSpeedSensorReliable(const SpeednPosFdbk_Handle_t *pHandle)
{
  return pHandle->reliability;
}

/**
  * @}
  */

/**
  * @}
  */

/************************ (C) COPYRIGHT 2026 STMicroelectronics *****END OF FILE****/
