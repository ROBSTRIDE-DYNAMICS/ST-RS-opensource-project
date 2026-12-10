/**
  ******************************************************************************
  * @file    speed_pos_fdbk.h
  * @author  Motor Control SDK Team, ST Microelectronics
  * @brief   This file provides firmware functions that implement the  features
  *          of the Speed & Position Feedback component of the Motor Control SDK.
  *
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software component is licensed by ST under Ultimate Liberty license
  * SLA0044, the "License"; You may not use this file except in compliance with
  * the License. You may obtain a copy of the License at:
  *                             www.st.com/SLA0044
  *
  ******************************************************************************
  */
  
#ifndef SPEED_POS_FDBK_H
#define SPEED_POS_FDBK_H

#include "mc_type.h"

/** @addtogroup FOC_LLAPI
  * @{
  */

/** @addtogroup SpeednPosFdbk
  * @{
  */

/**
  * @brief  SpeednPosFdbk  handles definitions of mechanical and electrical speed, mechanical acceleration, 
  *  mechanical and electrical angle and all constants and scale values for a reliable measure and computation 
  *  in appropriated unit.
  */
typedef struct
{              
  fixp30_t ElAngle;   /* electrical angle in per-unit */
  fixp30_t ElSpeed;   /* electrical speed in per-unit */
  fixp30_t ElSpeedLP; /* low-passed electrical speed in per unit */ 
  bool reliability;   /* true if sensor is reliable, flase otherwise */
} SpeednPosFdbk_Handle_t;

fixp30_t SPD_GetAngle(const SpeednPosFdbk_Handle_t *pHandle);
fixp30_t SPD_GetElSpeedLP(const SpeednPosFdbk_Handle_t *pHandle);
fixp30_t SPD_GetElSpeed(const SpeednPosFdbk_Handle_t *pHandle);
bool SPD_IsSpeedSensorReliable(const SpeednPosFdbk_Handle_t *pHandle);

/**
  * @}
  */

/**
  * @}
  */

#endif

/************************ (C) COPYRIGHT 2026 STMicroelectronics *****END OF FILE****/