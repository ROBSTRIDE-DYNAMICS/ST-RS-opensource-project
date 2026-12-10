/*******************************************************************************
  * @file    mc_configuration_registers.c
  * @author  Motor Control SDK Team, ST Microelectronics
  * @brief   This file provides project configuration information registers.
  *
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
  
#include "mc_type.h"
#include "mc_configuration_registers.h"
#include "parameters_conversion.h"

#define FIRMWARE_NAME_STR "ST MC SDK\tVer.7.0.0-B1"

const char_t CTL_BOARD[] = "No Control name";
static const char_t PWR_BOARD_M1[] = "C552_DRIVE101";
const char_t FIRMWARE_NAME[] = FIRMWARE_NAME_STR;

const GlobalConfig_reg_t globalConfig_reg = 
{
  .SDKVersion         = SDK_VERSION,
  .MotorNumber        = 1,
  .MCP_Flag           = FLAG_MCP_OVER_STLINK + FLAG_MCP_OVER_UARTA + FLAG_MCP_OVER_UARTB,
  .MCPA_UARTA_LOG     = 0, /* Used by Motor Pilot to detect data log enabled. */
  .MCPA_UARTB_LOG     = 0,
  .MCPA_STLNK_LOG     = 0,
};
static const ApplicationConfig_reg_t ApplicationConfig_reg_M1 =
{
  .maxMechanicalSpeed = MAX_APPLICATION_SPEED_RPM_M1,
  .maxReadableCurrent = MAX_READABLE_CURRENT_M1,
  .nominalCurrent     = NOMINAL_CURRENT_A_M1,
  .nominalVoltage     = NOMINAL_BUS_VOLTAGE_V_M1,
  .driveType          = DRIVE_TYPE_M1,
};

//cstat !MISRAC2012-Rule-9.2
static const MotorConfig_reg_t MotorConfig_reg_M1 =
{
  .polePairs          = POLE_PAIR_NUM_M1,
  .ratedFlux          = MOTOR_RATED_FLUX_M1,
  .rs                 = RS_M1,
  .ls                 = LS_M1,
  .ld                 = LS_M1, /* 与当前单电感 FOC 模型一致。 */
  .maxCurrent         = NOMINAL_CURRENT_A_M1,
  .name               = MOTOR_NAME_M1
};
static const FOCFwConfig_reg_t FOCConfig_reg_M1 =
{
  .primarySensor      = (uint8_t)PRIM_SENSOR_M1,
  .auxiliarySensor    = (uint8_t)AUX_SENSOR_M1,
  .topology           = (uint8_t)TOPOLOGY_M1,
  .FOCRate            = (uint8_t)REGULATION_EXECUTION_RATE_M1,
  .PWMFrequency       = (uint32_t)PWM_FREQUENCY_M1,
  .MediumFrequency    = (uint16_t)MEDIUM_FREQUENCY_TASK_RATE_M1,
  .configurationFlag1 = (uint16_t)configurationFlag1_M1, //cstat !MISRAC2012-Rule-10.1_R6
  .configurationFlag2 = (uint16_t)configurationFlag2_M1, //cstat !MISRAC2012-Rule-10.1_R6
};
const FOCFwConfig_reg_t *FOCConfig_reg[1] = {&FOCConfig_reg_M1};
const MotorConfig_reg_t *MotorConfig_reg[1] = {&MotorConfig_reg_M1};
const ApplicationConfig_reg_t *ApplicationConfig_reg[1] = {&ApplicationConfig_reg_M1};
const char_t *PWR_BOARD_NAME[1] = {PWR_BOARD_M1};

/************************ (C) COPYRIGHT 2026 STMicroelectronics *****END OF FILE****/
