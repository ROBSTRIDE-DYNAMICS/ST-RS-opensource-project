
/**
  ******************************************************************************
  * @file    mc_parameters_foc.c
  * @author  Motor Control SDK Team, ST Microelectronics
  * @brief   This file provides definitions of HW parameters specific to the 
  *          configuration of the subsystem.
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

/* Includes ------------------------------------------------------------------*/
//cstat -MISRAC2012-Rule-21.1
#include "main.h" //cstat !MISRAC2012-Rule-21.1
//cstat +MISRAC2012-Rule-21.1
#include "parameters_conversion.h"
#include "hw_protection.h"
#include "flash_parameters.h"
#include "drive_parameters.h"
#include "motor_parameters.h"
#include "power_stage_parameters.h"


const FLASH_Global_Params_t  flashGlobalParams =
{

  .flashParams_M1 = {
    .motor = {
      .polePairs = POLE_PAIR_NUM_M1,
      .ratedFlux = MOTOR_RATED_FLUX_M1,
      .rs = RS_M1,
      .rsSkinFactor = MOTOR_RS_SKINFACTOR_M1,
      .ls = LS_M1,
      .maxCurrent = NOMINAL_CURRENT_A_M1,
      .mass_copper_kg = MOTOR_MASS_COPPER_KG_M1,
      .cooling_tau_s = MOTOR_COOLINGTAU_S_M1,
      .name = MOTOR_NAME_M1,
    },
    .polPulse =
    {
      .N  = NB_PULSE_PERIODS_M1,
      .Nd = NB_DECAY_PERIODS_M1,
      .PulseCurrentGoal = PULSE_CURRENT_GOAL_M1,
    },
    .zest =
    {
      .zestThresholdFreqHz = 0,
      .zestInjectFreq = 0,
      .zestInjectD = 0,
      .zestGainD = 0,
      .zestGainQ = 0,
    },
    .PIDSpeed =
    {
      .pidSpdKp = PID_SPD_KP_M1,
      .pidSpdKi = PID_SPD_KI_M1,
    },
    .board =
    {
     .limitOverVoltage = BOARD_LIMIT_OVERVOLTAGE_M1,
     .limitRegenHigh = BOARD_LIMIT_REGEN_HIGH_M1,
     .limitRegenLow = BOARD_LIMIT_REGEN_LOW_M1,
     .limitAccelHigh = BOARD_LIMIT_ACCEL_HIGH_M1,
     .limitAccelLow = BOARD_LIMIT_ACCEL_LOW_M1,
     .limitUnderVoltage = BOARD_LIMIT_UNDERVOLTAGE_M1,
     .maxModulationIndex = BOARD_MAX_MODULATION_M1,
     .softOverCurrentTrip = BOARD_SOFT_OVERCURRENT_TRIP_M1,
    },  
    .KSampleDelay = KSAMPLE_DELAY_M1,
    .throttle =
    {
      .offset = THROTTLE_OFFSET_M1, /*TODO: Tobe defined */
	    .gain = THROTTLE_GAIN_M1, /*TODO: Tobe defined */
	    .speedMaxRPM = MOTOR_MAX_SPEED_RPM_M1,
      .direction = 1,
    },
    .scale =
    {
      .voltage = VOLTAGE_SCALE_M1,
      .current = CURRENT_SCALE_M1,
      .frequency = FREQUENCY_SCALE_M1
    },
  },
};

/******************* (C) COPYRIGHT 2026 STMicroelectronics *****END OF FILE****/

