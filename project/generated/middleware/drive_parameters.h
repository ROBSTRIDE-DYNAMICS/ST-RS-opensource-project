
/**
  ******************************************************************************
  * @file    drive_parameters.h
  * @author  Motor Control SDK Team, ST Microelectronics
  * @brief   This file contains the parameters needed for the Motor Control SDK
  *          in order to configure a motor drive.
  *
  ******************************************************************************
  * @attention
  *
  *  Copyright (c) 2026 STMicroelectronics.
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
#ifndef DRIVE_PARAMETERS_H
#define DRIVE_PARAMETERS_H

#include "../../board_config.h"
#include "motor_parameters.h"

/***************************
 *** Motor M1 Parameters ***
 **************************/

/******** MAIN AND AUXILIARY SPEED/POSITION SENSOR(S) SETTINGS SECTION ********/

/*** Speed measurement settings ***/
#define MAX_APPLICATION_SPEED_RPM_M1 MOTOR_MAX_SPEED_RPM_M1
#define MIN_APPLICATION_SPEED_RPM_M1           0 /*! rpm, mechanical, absolute value */
#define SS_MEAS_ERRORS_BEFORE_FAULTS_M1        100 /*! Number of speed measurement errors before main sensor goes in fault */
#define MAX_APPLICATION_SPEED_UNIT_M1          ((MAX_APPLICATION_SPEED_RPM_M1 * SPEED_UNIT) / U_RPM)
#define MIN_APPLICATION_SPEED_UNIT_M1          ((MIN_APPLICATION_SPEED_RPM_M1* SPEED_UNIT) / U_RPM)


/**************************    DRIVE SETTINGS SECTION   **********************/
/* PWM generation and current reading */
#define PWM_FREQUENCY_M1                       20000

#define PWM_FREQ_SCALING_M1                    1   
#define LOW_SIDE_SIGNALS_ENABLING_M1           LS_PWM_TIMER
#define SW_DEADTIME_NS_M1                      800 /*! Dead-time to be inserted by FW, only if low side signals are enabled */

/* Speed control loop */ 
#define SPEED_LOOP_FREQUENCY_HZ_M1             (uint16_t)1000 /*!Execution rate of speed regulation loop (Hz) */

/* Default settings */
#define DEFAULT_CONTROL_MODE_M1 MCM_OPEN_LOOP_VOLTAGE_MODE
#define DEFAULT_TARGET_SPEED_RPM_M1          60
#define DEFAULT_TARGET_SPEED_UNIT_M1         (DEFAULT_TARGET_SPEED_RPM_M1 * SPEED_UNIT / U_RPM)

/**************************    FIRMWARE PROTECTIONS SECTION   *****************/
#define OV_VOLTAGE_THRESHOLD_V_M1              60 /*! Over-voltage threshold */
#define UD_VOLTAGE_THRESHOLD_V_M1              15 /*! Under-voltage threshold */
#ifdef NOT_IMPLEMENTED
#define ON_OVER_VOLTAGE_M1                     TURN_OFF_PWM /*! TURN_OFF_PWM, TURN_ON_R_BRAKE or TURN_ON_LOW_SIDES */
#endif /* NOT_IMPLEMENTED */
#define OV_TEMPERATURE_THRESHOLD_C_M1          110 /*! Celsius degrees */
#define OV_TEMPERATURE_HYSTERESIS_C_M1         10 /*! Celsius degrees */
#define HW_OV_CURRENT_PROT_BYPASS_M1           DISABLE /*! In case ON_OVER_VOLTAGE is set to TURN_ON_LOW_SIDES this 
                                                         feature may be used to bypass HW over-current protection
                                                         (if supported by power stage) */
#define OVP_INVERTINGINPUT_MODE_M1             INT_MODE
#define OVP_SELECTION_M1                       COMP_Selection_COMP1

/******************************   BUS VOLTAGE Motor 1  **********************/
#define  VBUS_SAMPLING_TIME_M1              LL_ADC_SAMPLINGTIME_48CYCLES
/******************************   Temperature sensing Motor 1  **********************/
#define  TEMP_SAMPLING_TIME_M1              LL_ADC_SAMPLINGTIME_48CYCLES
/******************************   Current sensing Motor 1   **********************/
#define ADC_SAMPLING_CYCLES_M1                 (8 + SAMPLING_CYCLE_CORRECTION)

/*******************************
 *** FOC Motor M1 Parameters ***
 ******************************/
#define IQMAX_A_M1 NOMINAL_CURRENT_A_M1
 
/*** Encoder **********************/
#define ENC_AVERAGING_FIFO_DEPTH_M1            16 /*! depth of the FIFO used to average mechanical speed in 0.1Hz resolution */
#define ENCODER_PULSES_M1                      (4U * 400)
/* Encoder alignment */
#define ALIGNMENT_DURATION_M1               700 /*! milliseconds */
#define ALIGNMENT_ANGLE_DEG_M1              0 /*! degrees [0...359], positive Id locks to the alpha axis */
#define FINAL_I_ALIGNMENT_A_M1 1.0f /* 待编码器和电机标定后验证。 */
/* Park convention: at 0 degrees, positive Id produces positive alpha current. */
/* phase current = (FINAL_I_ALIGNMENT_M1 * 1.65/ Av)/(32767 * Rshunt) */
/* being Av the voltage gain between Rshunt and A/D input */
/******************************   START-UP PARAMETERS   **********************/

/* Phase 1 */
#define PHASE1_DURATION_M1                     0 /*milliseconds */
#define PHASE1_FINAL_SPEED_RPM_M1              0
#define PHASE1_FINAL_CURRENT_A_M1              0 

/* Phase 2 */
#define PHASE2_DURATION_M1                     300 /*milliseconds */
#define PHASE2_FINAL_SPEED_RPM_M1              0
#define PHASE2_FINAL_CURRENT_A_M1              0.72

/* Phase 3 */
#define PHASE3_DURATION_M1                     100 /*milliseconds */
#define PHASE3_FINAL_SPEED_RPM_M1              133
#define PHASE3_FINAL_CURRENT_A_M1              0.72

/* Phase 4 */
#define PHASE4_DURATION_M1                     2900 /*milliseconds */
#define PHASE4_FINAL_SPEED_RPM_M1              4000
#define PHASE4_FINAL_CURRENT_A_M1              0.72

/* Phase 5 */
#define PHASE5_DURATION_M1                     0 /* milliseconds */
#define PHASE5_FINAL_SPEED_RPM_M1              4000
#define PHASE5_FINAL_CURRENT_A_M1              0.72

#define ENABLE_SL_ALGO_FROM_PHASE_M1           3

/* Sensor-less rev-up sequence */
#define STARTING_ANGLE_DEG_M1                  90  /*! degrees [0...359] */                                                             

/* Observer start-up output conditions  */
#define OBS_MINIMUM_SPEED_RPM_M1               1000



#define OFFCALIBRWAIT_MS_M1     100
#define CURRENT_RECONSTRUCTION_THRESHOLD_M1    0.8660254 /*! @brief Duty cycle above which low a side current shunt sample
                                                           is disqualified and needs to be reconstructed. 
                                                           Should be sqrt(3)/2 => 0.8660254. */
#define CURRENT_SCALE_M1                       (float_t)(128) /*! @brief Current calculation scale */
#define VOLTAGE_SCALE_M1 160.0f /* ADC 满量程 135.96 V，比例需小于 1 pu。 */
#define FREQUENCY_SCALE_M1                     (float_t)(1000) /*! @brief Frequency calculation scale */

#define SPEED_POLE_RPS_M1                      (float_t)(400) /*! @brief Used for speed filtering in the HSO */
#define KSAMPLE_DELAY_M1                       0.21 /*! @brief Compensation factor to mitigate the difference between voltage sampling instant and current sampling instant */
/** @brief 角补偿对比试验关闭：系数置0，使PWM输出角等于Park角，VOFA I2为0；原值2。 */
#define ANGLE_COMPENSATION_FACTOR_M1           (float_t)0
#define BOARD_SOFT_OVERCURRENT_TRIP_M1 BOARD_OPEN_LOOP_PHASE_TRIP_A
#define BOARD_MAX_CURRENT_M1                   (float_t)(0) /*! @brief Maximum current reference the user wants to ask from the board. */
#define BOARD_LIMIT_OVERVOLTAGE_M1             (float_t)(60) /*! Over-voltage threshold */
#define BOARD_LIMIT_UNDERVOLTAGE_M1            (float_t)(15) /*! @brief under voltage threshold */
#define BOARD_MAX_MODULATION_M1                (float_t)(0.95f)

/* Encoder hardware/direction configuration lives with the encoder module. */
#include "../../Encoder/encoder_config.h"
#define NB_PULSE_PERIODS_M1                    (1) /*! @brief number of PWM periods to reach the current goal during PolPulse. */ 
#define NB_DECAY_PERIODS_M1                    (1) /*! @brief number of PWM periods for the current to decay during PolPulse. */
#define PULSE_CURRENT_GOAL_M1                  (0) /*! @brief pulse current goal. */

#define RSDC_TOTAL_MEASURE_TIME_MS_M1  1000    /* milli-seconds */
#define RSDC_SLOP_MS_M1                 250    /* milli-seconds */
#define RSDC_TOTAL_MEASURE_TIME_TICKS_M1 (uint32_t) (RSDC_TOTAL_MEASURE_TIME_MS_M1 * SPEED_LOOP_FREQUENCY_HZ_M1 /1000)
#define RSDC_SLOP_TICKS_M1               (uint32_t) (RSDC_SLOP_MS_M1 * SPEED_LOOP_FREQUENCY_HZ_M1 /1000)

/* config for fast RsDC */
#define FAST_RSDC_TOTAL_MEASURE_TIME_MS_M1  10    /* milli-seconds */
#define FAST_RSDC_SLOP_MS_M1                 1    /* milli-seconds */
#define FAST_RSDC_TOTAL_MEASURE_TIME_TICKS_M1 (uint32_t) (FAST_RSDC_TOTAL_MEASURE_TIME_MS_M1 * SPEED_LOOP_FREQUENCY_HZ_M1 /1000)
#define FAST_RSDC_SLOP_TICKS_M1               (uint32_t) (FAST_RSDC_SLOP_MS_M1 * SPEED_LOOP_FREQUENCY_HZ_M1 /1000)

#define REGULATION_EXECUTION_RATE_M1           1 /*! FOC execution rate in number of PWM cycles */
#define ISR_FREQUENCY_HZ_M1                    (PWM_FREQUENCY_M1/REGULATION_EXECUTION_RATE_M1) /*! @brief FOC execution rate in Hz */

/* Id/Iq 电流环：等效相 Rs/Ls 模型，首测取 64 个 FOC 周期（20 kHz 时约 50 Hz）。 */
#define CURRENT_PI_TIME_CONSTANT_TICKS_M1       64.0f
#define CURRENT_PI_BANDWIDTH_RAD_PER_S_M1       ((float_t)ISR_FREQUENCY_HZ_M1 / CURRENT_PI_TIME_CONSTANT_TICKS_M1)
#define CURRENT_PI_KP_V_PER_A_M1                (LS_M1 * CURRENT_PI_BANDWIDTH_RAD_PER_S_M1)
#define CURRENT_PI_KI_V_PER_AS_M1               (RS_M1 * CURRENT_PI_BANDWIDTH_RAD_PER_S_M1)
/* SDK 使用串联 PI，并将 Wi 除以实际 FOC 频率得到每拍积分系数。 */
#define CURRENT_PI_WI_PER_S_M1                  (CURRENT_PI_KI_V_PER_AS_M1 / CURRENT_PI_KP_V_PER_A_M1)
/* 使能母线补偿时，PWM 将 duty 乘 Vbus/2 还原为相电压。 */
#define CURRENT_PI_KP_SDK_M1                    (2.0f * CURRENT_PI_KP_V_PER_A_M1)

#define DEFAULT_TORQUE_COMPONENT_A_M1          0
#define DEFAULT_FLUX_COMPONENT_A_M1            0

#endif /*DRIVE_PARAMETERS_H*/
/******************* (C) COPYRIGHT 2026 STMicroelectronics *****END OF FILE****/
