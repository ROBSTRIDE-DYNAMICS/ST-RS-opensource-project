/**
  ******************************************************************************
  * @file    mc_config.c 
  * @author  Motor Control SDK Team,ST Microelectronics
  * @brief   Motor Control Subsystem components configuration and handler structures.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software component is licensed by ST under Ultimate Liberty license
  * SLA0044,the "License"; You may not use this file except in compliance with
  * the License. You may obtain a copy of the License at:
  *                             www.st.com/SLA0044
  *
  ******************************************************************************
  */

//cstat -MISRAC2012-Rule-21.1
#include "main.h" //cstat !MISRAC2012-Rule-21.1
//cstat +MISRAC2012-Rule-21.1
#include "mc_type.h"
#include "parameters_conversion.h"
#include "mc_parameters_foc.h"
#include "mc_config.h"
#include "../../board_config.h"
#include <math.h>

/* RT300 (TDK NTCG103JF103FT1), NTCG10 group H nominal R/T curve.
 * ADC16 = round(65536 * R_NTC / (20000 + R_NTC)), since R430 and VREF+ share 3V3A.
 * The table runs from -40 to 125 °C in steps of 5 °C. */
#define BOARD_TEMP_MIN_C  (-40)
#define BOARD_TEMP_MAX_C  125
#define BOARD_TEMP_STEP_C 5

static const uint16_t sBoardTempAdc16[] =
{
  59250U, 57558U, 55556U, 53236U, 50606U, 47693U, 44548U, 41232U, /* -40 to -5 °C */
  37813U, 34380U, 31007U, 27763U, 24691U, 21845U, 19237U, 16883U, /*   0 to 35 °C */
  14792U, 12918U, 11284U,  9855U,  8598U,  7514U,  6574U,  5740U, /*  40 to 75 °C */
   5051U,  4430U,  3913U,  3446U,  3046U,  2702U,  2399U,  2137U, /*  80 to 115 °C */
   1906U,  1704U                                                    /* 120 to 125 °C */
};

static int16_t BoardTempFromAdc16(uint16_t adc16)
{
  int16_t temperature_C = BOARD_TEMP_MIN_C;
  if (adc16 >= sBoardTempAdc16[0])
  {
    return temperature_C;
  }

  for (unsigned int i = 1U; i < sizeof(sBoardTempAdc16) / sizeof(sBoardTempAdc16[0]); ++i)
  {
    if (adc16 >= sBoardTempAdc16[i])
    {
      int32_t span = sBoardTempAdc16[i - 1U] - sBoardTempAdc16[i];
      int32_t offset = sBoardTempAdc16[i - 1U] - adc16;
      return (int16_t)(temperature_C + (offset * BOARD_TEMP_STEP_C + span / 2) / span);
    }
    temperature_C += BOARD_TEMP_STEP_C;
  }
  return BOARD_TEMP_MAX_C;
}

/* Protection and reported temperature use the same divider curve. */
static uint16_t BoardTempToAdc16(int16_t temperature_C)
{
  unsigned int offset_C = (unsigned int)(temperature_C - BOARD_TEMP_MIN_C);
  unsigned int index = offset_C / BOARD_TEMP_STEP_C;
  unsigned int remainder_C = offset_C % BOARD_TEMP_STEP_C;
  uint16_t adc16 = sBoardTempAdc16[index];
  if (remainder_C != 0U)
  {
    unsigned int span = adc16 - sBoardTempAdc16[index + 1U];
    adc16 -= (uint16_t)((span * remainder_C + BOARD_TEMP_STEP_C / 2U) / BOARD_TEMP_STEP_C);
  }
  return adc16;
}

#if (OV_TEMPERATURE_HYSTERESIS_C_M1 <= 0) || \
    (OV_TEMPERATURE_THRESHOLD_C_M1 > BOARD_TEMP_MAX_C) || \
    ((OV_TEMPERATURE_THRESHOLD_C_M1 - OV_TEMPERATURE_HYSTERESIS_C_M1) < BOARD_TEMP_MIN_C)
#error Board temperature protection thresholds must be ordered and within the RT300 curve
#endif

/* PA5 / ADC1_IN5, board temperature sensor RT300. */
RegConv_t TempRegConv_M1 =
{
  .regADC                = ADC1,
  .channel               = BOARD_TEMP_ADC_CHANNEL,
  .samplingTime          = TEMP_SAMPLING_TIME_M1,
  .data                  = UINT16_MAX
};  
  
NTC_Handle_t TempSensor_M1 =
{
  .bSensorType = REAL_SENSOR,
  .hSensitivity = -1, /* ADC code decreases as RT300 heats up. */
  .convertToC = BoardTempFromAdc16,
};

void R00_InitBoardTemperature(void)
{
  TempSensor_M1.hOverTempThreshold = BoardTempToAdc16(OV_TEMPERATURE_THRESHOLD_C_M1);
  TempSensor_M1.hOverTempDeactThreshold =
    BoardTempToAdc16(OV_TEMPERATURE_THRESHOLD_C_M1 - OV_TEMPERATURE_HYSTERESIS_C_M1);
  NTC_Init(&TempSensor_M1);
}

/* PA3 / ADC1_IN3, J201: R210 10 kΩ pull-up, R211 1 kΩ series, C213 100 nF. */
RegConv_t MotorTempRegConv_M1 =
{
  .regADC = ADC1,
  .channel = MOTOR_TEMP_ADC_CHANNEL,
  .samplingTime = TEMP_SAMPLING_TIME_M1,
  .data = 0
};

bool R00_ReadMotorTemperature_dC(int16_t *temperature_dC)
{
  const uint16_t adc16 = MotorTempRegConv_M1.data;
  /* ADC1 shifts by four bits. Reject the 16 native codes nearest each rail. */
  if (adc16 < 256U || adc16 >= 65280U)
  {
    return false;
  }
  const float resistanceRatio = (10000.0f / BOARD_MOTOR_NTC_R25_OHM) *
      (float)adc16 / (65536.0f - (float)adc16);
  const float inverseKelvin = (1.0f / 298.15f) + logf(resistanceRatio) / BOARD_MOTOR_NTC_BETA_K;
  if (!(inverseKelvin > 0.0f))
  {
    return false;
  }
  const float deciC = roundf((1.0f / inverseKelvin - 273.15f) * 10.0f);
  if (!(deciC >= INT16_MIN && deciC <= INT16_MAX))
  {
    return false;
  }
  *temperature_dC = (int16_t)deciC;
  return true;
}

/**
  * Bus voltage sensor parameters Motor M1.
  */
RegConv_t VbusRegConv_M1 =
{
  .regADC                   = ADC1,
  .channel                  = VBUS_SENSE_ADC_CHANNEL,
  .samplingTime             = VBUS_SAMPLING_TIME_M1,
  .data                     = 1 + (uint16_t)((NOMINAL_BUS_VOLTAGE_V_M1 * 65536) / (ADC_REFERENCE_VOLTAGE / VBUS_PARTITIONING_FACTOR_M1))
};
    
RDivider_Handle_t BusVoltageSensor_M1 =
{
  ._Super =
  {
    .SensorType               = REAL_SENSOR,
    .ConversionFactor         = (uint16_t)(ADC_REFERENCE_VOLTAGE / VBUS_PARTITIONING_FACTOR_M1),

    .convFactorPU             = FIXP30(ADC_BUSVOLTAGE_SCALE_M1/VOLTAGE_SCALE_M1),
  },
  
  .OverVoltageThreshold       = OVERVOLTAGE_THRESHOLD_d_M1,
  .OverVoltageThresholdLow    = OVERVOLTAGE_THRESHOLD_d_M1,
  .OverVoltageHysteresisUpDir = true,
  .UnderVoltageThreshold      =  UNDERVOLTAGE_THRESHOLD_d_M1,
};





FOCVars_t FOCVars[NBR_OF_MOTORS];


PWMC_Handle_M1_t PWM_Handle_M1 = 
{
  ._Super = 
  {
    .TIMx = TIM1,
    .pScaling = &flashGlobalParams.flashParams_M1.scale, 
    .pwm_en_u_port     = MC_NULL,
    .pwm_en_u_pin      = (uint16_t)0,
    .pwm_en_v_port     = MC_NULL,
    .pwm_en_v_pin      = (uint16_t)0,
    .pwm_en_w_port     = MC_NULL,
    .pwm_en_w_pin      = (uint16_t)0, 
    .softOvercurrentTripLevel_pu = FIXP30(BOARD_SOFT_OVERCURRENT_TRIP_M1 / CURRENT_SCALE_M1),
    .wPhaseOffsetFilterConst = FIXP31(200.0f / PWM_FREQUENCY_M1),  /* Set filter cutoff frequency to 200 rad/s */
    .Offset_U_R = 0,                      
    .Offset_U_S = 0,                       
    .Offset_U_T = 0,                                           
    .CntPhA = PWM_PERIOD_CYCLES_M1 >> 2,                        
    .CntPhB = PWM_PERIOD_CYCLES_M1 >> 2,                           
    .CntPhC = PWM_PERIOD_CYCLES_M1 >> 2,                           
    .SWerror = 0,                          
    .OffCalibrWaitTimeCounter = 0,                                        
    .OffCalibrWaitTicks = (uint16_t)((SPEED_LOOP_FREQUENCY_HZ_M1 * OFFCALIBRWAIT_MS_M1)/ 1000),               
    .QuarterPeriodCnt = PWM_PERIOD_CYCLES_M1 >> 2,                 
    .Half_PWMPeriod = PWM_PERIOD_CYCLES_M1 / 2,                                    
    .LowSideOutputs = LOW_SIDE_SIGNALS_ENABLING_M1,                 
    .modulationMode = FOC_MODULATIONMODE_Centered,
    .Motor = M1,                           
    .isMeasuringOffset = false,                
    .isShorting = false,                       
    .currentsamplingfault = false,                                        
    .OverCurrentFlag = false,                  
    .OverVoltageFlag = false,                  
    .driverProtectionFlag = false,             
    .BrakeActionLock =false,                  
    .TurnOnLowSidesAction = false             
  },
  .Offset_I_R = 0,
  .Offset_I_S = 0,
  .Offset_I_T = 0,
  .maxTicksCurrentReconstruction = (uint16_t)(MAX_TICKS_CURRENT_RECONSTRUCTION_THRESHOLD_M1),
  .flagEnableCurrentReconstruction = true,
};

PQD_MotorPowMeas_Handle_t PQD_MotorPowMeas_M1 =
{
  .pFOCVars = &FOCVars[M1],
  .pScaling = &flashGlobalParams.flashParams_M1.scale,
};


STC_Handle_t STC_M1 =
{
  .pCtrlFlag = &FOCVars[M1].ctrlFlag,
  .pCurrCtrl = &CurrCtrl_M1,
  .active_limits.u16			  = 0,
  .speedref_source          = FOC_SPEED_SOURCE_Default,
  .Enable_InjectBoost = false,
  .pidSpeed_rate_hz = SPEED_LOOP_FREQUENCY_HZ_M1,
};

/**
  * @brief  SpeedNPosition sensor parameters Motor 1 - Encoder.
  */
ENCODER_Handle_t ENCODER_M1 =
{
  .isrFreq_Hz                  = TF_REGULATION_RATE_M1,
  .bElToMecRatio               = POLE_PAIR_NUM_M1,
  .fe_filter                   = FIXP30(SPEED_POLE_RPS_M1 / TF_REGULATION_RATE_M1),
  .PulseNumber                 = 400 * 4,
  .TIMx                        = TIM5,
  .ICx_Filter                  = ENC_IC_FILTER_M1,
};

/**
  * @brief  Encoder Alignment Controller parameters Motor 1.
  */
EncAlign_Handle_t EncAlignCtrl_M1 =
{
  .hEACFrequencyHz = SPEED_LOOP_FREQUENCY_HZ_M1,
  .hFinalTorque    = FIXP30(FINAL_I_ALIGNMENT_A_M1/CURRENT_SCALE_M1),
  .ElAngle_pu      = FIXP30((float_t)ALIGNMENT_ANGLE_DEG_M1 / 360.0f),
  .hDurationms     = ALIGNMENT_DURATION_M1,
  .bElToMecRatio   = POLE_PAIR_NUM_M1,
  .hRemainingTicks = 0,
};



OL_Handle_t OL_Handle_M1 =
{
  .isrTime_s = 1.0 / TF_REGULATION_RATE_M1,
  .duty = FIXP30(0.0f),
  .VFOffset = FIXP30(0.0f),
  .VFSlope = FIXP30(0.0f),
  .VFMode = false,
};

CurrCtrl_Handle_t CurrCtrl_M1 =
{
  .pCtrlFlag = &FOCVars[M1].ctrlFlag,
  .isrFreq_Hz            = TF_REGULATION_RATE_M1,
  .busVoltageCompEnable  = true, 
  .busVoltageComp        = FIXP24(1.0f),
  .busVoltageCompMax     = FIXP24(20.0f),
  .busVoltageCompMin     = FIXP24(1.0f),
  .Ddq_ref_pu =
  {
    .Q = 0,
    .D = 0,
  },
  .pid_IdIqX_obj =
  {
    .KpAlign = MOTOR_CURRENT_KP_ALIGN_M1,
  }
    
};


Revup_Handle_t RevUpControlM1 =
{
  .RUCFrequencyHz         = MEDIUM_FREQUENCY_TASK_RATE_M1,
  .StartingMecAngle       = STARTING_ANGLE_DEG_M1,
  .MinStartUpValidSpeed   = (OBS_MINIMUM_SPEED_RPM_M1*POLE_PAIR_NUM_M1)/U_RPM,
  .pSTC= &STC_M1,
  .flashParams =&flashGlobalParams.flashParams_M1,
  .ParamsData =
  {
    {(uint16_t)PHASE1_DURATION_M1, (PHASE1_FINAL_SPEED_RPM_M1*POLE_PAIR_NUM_M1)/U_RPM, PHASE1_FINAL_CURRENT_A_M1 },
    {(uint16_t)PHASE2_DURATION_M1, (PHASE2_FINAL_SPEED_RPM_M1*POLE_PAIR_NUM_M1)/U_RPM, PHASE2_FINAL_CURRENT_A_M1 },
    {(uint16_t)PHASE3_DURATION_M1, (PHASE3_FINAL_SPEED_RPM_M1*POLE_PAIR_NUM_M1)/U_RPM, PHASE3_FINAL_CURRENT_A_M1 },
    {(uint16_t)PHASE4_DURATION_M1, (PHASE4_FINAL_SPEED_RPM_M1*POLE_PAIR_NUM_M1)/U_RPM, PHASE4_FINAL_CURRENT_A_M1 },
    {(uint16_t)PHASE5_DURATION_M1, (PHASE5_FINAL_SPEED_RPM_M1*POLE_PAIR_NUM_M1)/U_RPM, PHASE5_FINAL_CURRENT_A_M1 },
  },
};

MCI_Handle_t Mci[NBR_OF_MOTORS] = 
{
{
    .flashParams = &flashGlobalParams.flashParams_M1,      
    .pPWM = &PWM_Handle_M1._Super,                   
    .pSTC = &STC_M1,             
    .pCurrCtrl = &CurrCtrl_M1,       
    .CurrentFaults = 0,                 
    .PastFaults = 0,                    
  },
};


PQD_MotorPowMeas_Handle_t* pMPM[NBR_OF_MOTORS] = {
  &PQD_MotorPowMeas_M1,
};

PWMC_Handle_t* pwmcHandle[NBR_OF_MOTORS] = {
  &PWM_Handle_M1._Super,
};



/******************* (C) COPYRIGHT 2026 STMicroelectronics *****END OF FILE****/
