/**
  ******************************************************************************
  * @file    motor_parameters.h
  * @author  Motor Control SDK Team, ST Microelectronics
  * @brief   This file contains the parameters needed for the Motor Control SDK
  *          in order to configure the motor to drive.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef MOTOR_PARAMETERS_H
#define MOTOR_PARAMETERS_H

/***************************
 *** Motor M1 Parameters ***
 **************************/
/* RobStride 00 原厂公开参数。转速常数定义在转子轴，输出转速乘减速比。 */
#define POLE_PAIR_NUM_M1             14U
#define MOTOR_GEAR_RATIO_M1          10U
#define MOTOR_RATED_BUS_V_M1         48U
#define MOTOR_RATED_OUTPUT_RPM_M1    100U
#define MOTOR_NO_LOAD_OUTPUT_RPM_M1  315U
#define MOTOR_PEAK_CURRENT_A_M1      15.5f /* 相电流峰值，非首测限流。 */
#define MOTOR_BACK_EMF_VRMS_KRPM_M1  9.5f
#define MOTOR_OUTPUT_KT_NM_ARMS_M1   1.48f

/* RS00 规格书（2026-12-08，第 3 页）。FOC 使用由线间标称值换算的等效相值。 */
#define MOTOR_LINE_RESISTANCE_OHM_M1 1.5f
#define MOTOR_LINE_INDUCTANCE_H_M1   0.000750f
#define RS_M1                       (MOTOR_LINE_RESISTANCE_OHM_M1 / 2.0f)
#define LS_M1                       (MOTOR_LINE_INDUCTANCE_H_M1 / 2.0f)

/* When using Id = 0, NOMINAL_CURRENT is utilized to saturate the output of the
   PID for speed regulation (i.e. reference torque).
   Transformation of real currents (A) into int16_t format must be done accordingly with
   formula:
   Phase current (int16_t 0-to-peak) = (Phase current (A 0-to-peak)* 32767 * Rshunt *
                                   *Amplifying network gain)/(MCU supply voltage/2)
*/
#define MOTOR_NAME_M1 "RobStride00"
#define MOTOR_RATED_FLUX_M1        0.0f /* V/Hz，待实测确认反电势的线/相口径后填写。 */
#define PID_SPD_KP_M1              (float_t)(0.0006f) /*! @brief RS00 低速整定，A/电 Hz。 */
#define PID_SPD_KI_M1              (float_t)(0.004f)  /*! @brief RS00 低速首测，A/(电 Hz·s)。 */
#define SPEED_FRICTION_IQ_A_M1     (0.10f)         /*! @brief 摩擦前馈幅值，A；置0关闭，不提高总限流。 */
#define SPEED_FRICTION_FULL_RPM_M1 (5.0f)          /*! @brief 前馈达到全量的转子机械速度，rpm。 */
#define MOTOR_RS_SKINFACTOR_M1     (float_t)(1.03)  /*! @brief factor to compensate motor skin effect. */
#define MOTOR_MASS_COPPER_KG_M1    (float_t)(0.2) /*! @brief This is the total copper mass of the windings. */
#define MOTOR_COOLINGTAU_S_M1      (float_t)(100)  /*! @brief Thermal time constant of copper */

#define MOTOR_CURRENT_KP_ALIGN_M1  (RS_M1/4)  
#define THROTTLE_OFFSET_M1         0.0f
#define THROTTLE_GAIN_M1          1.0f
#define MOTOR_MAX_SPEED_RPM_M1 (MOTOR_NO_LOAD_OUTPUT_RPM_M1 * MOTOR_GEAR_RATIO_M1)
#define NOMINAL_CURRENT_A_M1 4.7f /* 原厂额定相电流峰值。 */
#define ID_DEMAG_A_M1 (-NOMINAL_CURRENT_A_M1)

/***************** MOTOR SENSORS PARAMETERS  ******************************/
/* Motor sensors parameters are always generated but really meaningful only
   if the corresponding sensor is actually present in the motor         */


#define ENCODER_PPR_M1          400  /*! Number of pulses per revolution */
#define PULSE_NBR_M1            ((4 * (400)) - 1)

#endif /* MOTOR_PARAMETERS_H */
/******************* (C) COPYRIGHT 2026 STMicroelectronics *****END OF FILE****/
