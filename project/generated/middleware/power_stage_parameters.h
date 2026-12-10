/**
  ******************************************************************************
  * @file    power_stage_parameters.h
  * @author  Motor Control SDK Team, ST Microelectronics
  * @brief   This file contains the parameters needed for the Motor Control SDK
  *          in order to configure a power stage.
  *
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software component is licensed by ST under Ultimate Liberty license
  * SLA0044, the "License"; You may not use this file except in compliance with
  * the License. You may obtain a copy of the License at:
  *                             www.st.com/SLA0044
  *
  ******************************************************************************
  */
  
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef POWER_STAGE_PARAMETERS_H
#define POWER_STAGE_PARAMETERS_H

#include "motor_parameters.h"


/***************************
 *** Motor M1 Parameters ***
 **************************/

/************* PWM Driving signals section **************/
#define HW_DEAD_TIME_NS_M1                  800 /*!< Dead-time inserted
                                                      by HW if low side signals
                                                      are not used */


/*********** Bus voltage sensing section ****************/
#define VBUS_PARTITIONING_FACTOR_M1          (10.0f / (402.0f + 10.0f))
#define NOMINAL_BUS_VOLTAGE_V_M1 MOTOR_RATED_BUS_V_M1
/******** Current reading parameters section ******/
/*** Topology ***/
#define THREE_SHUNT_M1 
#define RSHUNT_M1 0.002f
#define AMPLIFICATION_GAIN_M1 20.0f
#define VOLTAGE_FILTER_POLE_RPS_M1              3142 /*! @brief  Time constant of the  
                                                 hardware RC filter applied to the phase voltage */
#define PHASE_VOLTAGE_PARTITIONING_FACTOR_M1 0.01 /*! It expresses how 
                                                       much the phase voltage is attenuated  
                                                       before being converted into 
                                                       digital value */

#define BOARD_LIMIT_REGEN_HIGH_M1               (float_t)(0) /*!< @brief Bus voltage upper 
                                                                  limit for regenerative current control. */
#define BOARD_LIMIT_REGEN_LOW_M1                (float_t)(0) /*!< @brief  Bus voltage lower 
                                                                  limit for regenerative current control. */
#define BOARD_LIMIT_ACCEL_HIGH_M1               (float_t)(0) /*!< @brief DC bus voltage 
                                                                  threshold above which maximum current is allowed */
#define BOARD_LIMIT_ACCEL_LOW_M1               (float_t)(0) /*!< @brief DC bus voltage 
                                                                  threshold under which current needs to be limited */

/*** Noise parameters ***/
#define TNOISE_NS_M1                            500
#define TRISE_NS_M1                             500
#define MAX_TNTR_NS_M1                          TRISE_NS_M1



#endif /* POWER_STAGE_PARAMETERS_H */

/************************ (C) COPYRIGHT 2026 STMicroelectronics *****END OF FILE****/
