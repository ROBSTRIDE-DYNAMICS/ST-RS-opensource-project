
/**
  ******************************************************************************
  * @file    parameters_conversion.h
  * @author  Motor Control SDK Team, ST Microelectronics
  * @brief   This file includes the proper Parameter conversion on the base
  *          of stdlib for the first drive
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef PARAMETERS_CONVERSION_H
#define PARAMETERS_CONVERSION_H

#include "drive_parameters.h"
#include "power_stage_parameters.h"
#include "motor_parameters.h"
#include "mc_math.h"

/************************* CPU & ADC PERIPHERAL CLOCK CONFIG ******************/
#define SYSCLK_FREQ                      144000000uL
#define ADC_REFERENCE_VOLTAGE            3.3
#define SYS_TICK_FREQUENCY               (uint16_t)2000





#define TIM_CLOCK_DIVIDER_M1                1 
#define ADV_TIM_CLK_MHz_M1                  (144000000uL/1000000uL)
#define ADC_CLK_MHz_M1                      (36000000uL/1000000uL)

#define HALL_TIM_CLK_M1                     144000000uL
#define LF_TIM_FREQ_M1                      144000000uL
#define MEDIUM_FREQUENCY_TASK_RATE_M1          (uint16_t)SPEED_LOOP_FREQUENCY_HZ_M1
#define MF_TASK_OCCURENCE_TICKS_M1             (SYS_TICK_FREQUENCY / SPEED_LOOP_FREQUENCY_HZ_M1) - 1u



#define OVERVOLTAGE_THRESHOLD_d_M1             (uint16_t)(OV_VOLTAGE_THRESHOLD_V_M1 * 65535 /\
                                            (ADC_REFERENCE_VOLTAGE / VBUS_PARTITIONING_FACTOR_M1))
#define OVERVOLTAGE_THRESHOLD_LOW_d_M1         (uint16_t)(OV_VOLTAGE_THRESHOLD_V_M1 * 65535 /\
                                            (ADC_REFERENCE_VOLTAGE / VBUS_PARTITIONING_FACTOR_M1))
#define UNDERVOLTAGE_THRESHOLD_d_M1            (uint16_t)((UD_VOLTAGE_THRESHOLD_V_M1 * 65535) /\
                                            ((uint16_t)(ADC_REFERENCE_VOLTAGE / VBUS_PARTITIONING_FACTOR_M1)))
/* M1 UI settings */

#define FW_ENABLE

#define DIFFTERM_ENABLE


/**********  ENCODER TIMER MOTOR 1 *************/
#define ENC_IC_FILTER_M1   LL_TIM_IC_FILTER_FDIV1

#define ADC_TRIG_CONV_LATENCY_CYCLES     3.5
#define ADC_SAR_CYCLES                   12.5
#define SAMPLING_CYCLE_CORRECTION         0

#define LL_ADC_SAMPLINGTIME_1CYCLES_5       LL_ADC_SAMPLINGTIME_1CYCLE_5



#define MAX_READABLE_CURRENT_M1  (ADC_REFERENCE_VOLTAGE / (2 * RSHUNT_M1 * AMPLIFICATION_GAIN_M1))
/************************* CONTROL FREQUENCIES & DELAIES **********************/
#define TF_REGULATION_RATE_M1                  (uint32_t)((uint32_t)(PWM_FREQUENCY_M1) / (REGULATION_EXECUTION_RATE_M1))

/* TF_REGULATION_RATE_SCALED is TF_REGULATION_RATE divided by PWM_FREQ_SCALING to allow more dynamic */ 
#define TF_REGULATION_RATE_SCALED_M1           (uint16_t)((uint32_t)(PWM_FREQUENCY_M1) / (REGULATION_EXECUTION_RATE_M1\
                                            * PWM_FREQ_SCALING_M1))

#define REP_COUNTER_M1                         (uint16_t)((REGULATION_EXECUTION_RATE_M1 * 2u) - 1u)

/*************** Timer for PWM generation & currenst sensing parameters  ******/
#define PWM_PERIOD_CYCLES_M1                   (uint16_t)(((uint32_t)ADV_TIM_CLK_MHz_M1 * (uint32_t)1000000u\
                                            / ((uint32_t)(PWM_FREQUENCY_M1))) & (uint16_t)0xFFFE)
#define DEADTIME_NS_M1                         SW_DEADTIME_NS_M1

#define DEAD_TIME_ADV_TIM_CLK_MHz_M1           (ADV_TIM_CLK_MHz_M1 * TIM_CLOCK_DIVIDER_M1)
#define DEAD_TIME_COUNTS_1_M1                  (DEAD_TIME_ADV_TIM_CLK_MHz_M1 * DEADTIME_NS_M1 / 1000uL)
#if (DEAD_TIME_COUNTS_1_M1 <= 255)
#define DEAD_TIME_COUNTS_M1                    (uint16_t)DEAD_TIME_COUNTS_1_M1
#elif (DEAD_TIME_COUNTS_1_M1 <= 508)
#define DEAD_TIME_COUNTS_M1                    (uint16_t)(((DEAD_TIME_ADV_TIM_CLK_MHz_M1 * DEADTIME_NS_M1/2) /1000uL) + 128)
#elif (DEAD_TIME_COUNTS_1_M1 <= 1008)
#define DEAD_TIME_COUNTS_M1                    (uint16_t)(((DEAD_TIME_ADV_TIM_CLK_MHz_M1 * DEADTIME_NS_M1/8) /1000uL) + 320)
#elif (DEAD_TIME_COUNTS_1_M1 <= 2015)
#define DEAD_TIME_COUNTS_M1                    (uint16_t)(((DEAD_TIME_ADV_TIM_CLK_MHz_M1 * DEADTIME_NS_M1/16) /1000uL) + 384)
#else
#define DEAD_TIME_COUNTS_M1 510
#endif

#define DTCOMPCNT_M1                           (uint16_t)((DEADTIME_NS_M1 * ADV_TIM_CLK_MHz_M1) / 2000)
#define TON_NS_M1                              500
#define TOFF_NS_M1                             500
#define TON_M1                                 (uint16_t)((TON_NS_M1 * ADV_TIM_CLK_MHz_M1)  / 2000)
#define TOFF_M1                                (uint16_t)((TOFF_NS_M1 * ADV_TIM_CLK_MHz_M1) / 2000)

/**********************/
/* MOTOR M1 ADC Timing */
/**********************/
/* In ADV_TIMER CLK cycles*/
#define SAMPLING_TIME_M1                       ((ADC_SAMPLING_CYCLES_M1 * ADV_TIM_CLK_MHz_M1) / ADC_CLK_MHz_M1) 

#define TRISE_M1                               ((TRISE_NS_M1 * ADV_TIM_CLK_MHz_M1)/1000uL)
#define TDEAD_M1                               ((uint16_t)((DEADTIME_NS_M1 * ADV_TIM_CLK_MHz_M1)/1000))
#define TNOISE_M1                              ((uint16_t)((TNOISE_NS_M1 * ADV_TIM_CLK_MHz_M1)/1000))
#define HTMIN_M1 1 /* Required for generated interfaces; CCR4 remains at its fixed center-sampling point. */
#define TW_AFTER_M1                            ((uint16_t)(((DEADTIME_NS_M1 +MAX_TNTR_NS_M1)*ADV_TIM_CLK_MHz_M1)/1000UL))
#define MAX_TWAIT_M1                           ((uint16_t)((TW_AFTER_M1 - SAMPLING_TIME_M1)/2))
#define TW_BEFORE_M1                          ((uint16_t)((ADC_TRIG_CONV_LATENCY_CYCLES_M1 + ADC_SAMPLING_CYCLES_M1)\
                                            * ADV_TIM_CLK_MHz_M1) / ADC_CLK_MHz_M1  + 1u)

/* Number of Timer ticks above which low a side current shunt sample is disqualified 
 * and needs to be reconstructed. 
 * Duty cycle fraction converted into ticks in the same scale as PWM duty */
#define MAX_TICKS_CURRENT_RECONSTRUCTION_THRESHOLD_M1 ((((CURRENT_RECONSTRUCTION_THRESHOLD_M1 + 1.0) / 2.0))\
                                                    * PWM_PERIOD_CYCLES_M1 / 2)

 #define ADC_CURRENT_SCALE_M1                    (-(float_t)ADC_REFERENCE_VOLTAGE / (float_t)AMPLIFICATION_GAIN_M1\
                                             / (float_t)RSHUNT_M1)
#define ADC_VOLTAGE_SCALE_M1                    ((float_t)ADC_REFERENCE_VOLTAGE\
                                             / (float_t)PHASE_VOLTAGE_PARTITIONING_FACTOR_M1)
#define ADC_BUSVOLTAGE_SCALE_M1                 ((float_t)ADC_REFERENCE_VOLTAGE / (float_t)VBUS_PARTITIONING_FACTOR_M1)
#define CURRENT_FACTOR_M1(CurrentScale)         (ADC_CURRENT_SCALE_M1/(CurrentScale))
#define VOLTAGE_FACTOR_M1(VoltageScale)         (ADC_VOLTAGE_SCALE_M1/(VoltageScale))
#define BUSVOLTAGE_FACTOR_M1(VoltageScale)      (ADC_BUSVOLTAGE_SCALE_M1/(VoltageScale))
#define OVS_COUNT_M1                            (1) /*!< @brief  Oversampling level. default value is 4 */

/* Factor for one sample per period for shunt */
#define OVERSAMPLING_FIXP_CURRENT_FACTOR_M1(Currentscale) (FIXP30(CURRENT_FACTOR_M1(Currentscale)\
                                                       / REGULATION_EXECUTION_RATE_M1))
#define OVERSAMPLING_FIXP_VOLTAGE_FACTOR_M1(VoltageScale) (FIXP30(VOLTAGE_FACTOR_M1(VoltageScale)\
                                                       / (OVS_COUNT_M1 * REGULATION_EXECUTION_RATE_M1)))
#define OVERSAMPLING_FIXP_BUSVOLTAGE_FACTOR_M1(VoltageScale) (FIXP30(BUSVOLTAGE_FACTOR_M1(VoltageScale)\
                                                       / (OVS_COUNT_M1 * REGULATION_EXECUTION_RATE_M1)))

#define BOARD_SHUNT_SAMPLE_SELECT_M1 (0)	

#endif /*PARAMETERS_CONVERSION_H*/

/************************ (C) COPYRIGHT 2026 STMicroelectronics *****END OF FILE****/
