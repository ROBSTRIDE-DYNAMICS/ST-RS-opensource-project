/**
  ******************************************************************************
  * @file    mc_config.h 
  * @author  Motor Control SDK Team, ST Microelectronics
  * @brief   Motor Control Subsystem components configuration and handler 
  *          structures declarations.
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
  
#ifndef MC_CONFIG_H
#define MC_CONFIG_H


#include "ntc_temperature_sensor.h"
#include "mc_interface_foc.h"
#include "mc_configuration_registers.h"
#include "regular_conversion_manager.h"
#include "r_divider_bus_voltage_sensor.h" 
#include "virtual_bus_voltage_sensor.h"
#include "digital_output.h"

#include "enc_align_ctrl.h"
#include "encoder_speed_pos_fdbk.h"
#include "open_loop.h"
#include "speed_torq_ctrl.h"
#include "pwm_curr_fdbk.h"
#include "mc_curr_ctrl.h"
#include "mc_polpulse.h"
#include "pqd_motor_power_measurement.h"
#include "revup_ctrl_foc.h"


extern RegConv_t TempRegConv_M1;
extern RegConv_t MotorTempRegConv_M1;
extern NTC_Handle_t TempSensor_M1;
void R00_InitBoardTemperature(void);
bool R00_ReadMotorTemperature_dC(int16_t *temperature_dC);
extern RegConv_t VbusRegConv_M1;
extern RDivider_Handle_t BusVoltageSensor_M1;
    


extern PWMC_Handle_M1_t PWM_Handle_M1;
extern OL_Handle_t OL_Handle_M1;
extern PQD_MotorPowMeas_Handle_t PQD_MotorPowMeas_M1;
extern ENCODER_Handle_t ENCODER_M1;
extern EncAlign_Handle_t EncAlignCtrl_M1;
extern RsDCEstimation_Handle_t RsDCEst_M1;
extern STC_Handle_t STC_M1;
extern CurrCtrl_Handle_t CurrCtrl_M1;
extern POLPULSE_Params PolPulse_params_M1;
extern MC_PolPulse_Handle_t MC_PolPulse_M1;
extern Revup_Handle_t RevUpControlM1;
extern const FLASH_Global_Params_t  flashGlobalParams;
extern FOCVars_t FOCVars[NBR_OF_MOTORS];
extern PWMC_Handle_t* pwmcHandle[NBR_OF_MOTORS];
extern PQD_MotorPowMeas_Handle_t* pMPM[NBR_OF_MOTORS];
extern MCI_Handle_t Mci[NBR_OF_MOTORS];


#endif /* MC_CONFIG_H */
/******************* (C) COPYRIGHT 2026 STMicroelectronics *****END OF FILE****/
