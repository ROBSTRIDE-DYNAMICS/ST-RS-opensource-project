
/**
  ******************************************************************************
  * @file    mc_api_foc.h
  * @author  Motor Control SDK Team, ST Microelectronics
  * @brief   This file defines the high level interface of the Motor Control SDK.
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
  * @ingroup FOCAPI
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef MC_API_FOC_H
#define MC_API_FOC_H

#include "mc_type.h"
#include "mc_interface_foc.h"

#ifdef __cplusplus
 extern "C" {
#endif /* __cplusplus */

/** @addtogroup MCSDK
  * @{
  */

/** @addtogroup FOC
  * @{
  */

/** @addtogroup MCCockpitFOC
  * @{
  */

/** @addtogroup FOCAPI
  * @{
  */

extern MCI_Handle_t * pMCI[NBR_OF_MOTORS];

/* Initiates the start-up procedure for Motor M1 */
MC_RetStatus_t MC_StartMotor_M1(void);

/* Initiates the start-up procedure for Motor M1 and the polarization offsets measurement procedure if needed */
MC_RetStatus_t MC_StartWithPolarizationMotor_M1(void);

/* Initiates the polarization offsets measurement procedure */
MC_RetStatus_t MC_StartOffsetMeasurmentsMotor_M1(void);

/* Initiates the stop procedure for Motor M1 */
MC_RetStatus_t MC_StopMotor_M1(void);

/* Sets the acceleration to apply on Motor M1 when its speed reference is changed */
void MC_SetAccelerationMotor_M1( fixp16_t Acceleration );

/* Sets the acceleration to apply on Motor M1 in float when its speed reference is changed */
void MC_SetAccelerationMotor_M1_F( float Acceleration );

/* Sets the electrical acceleration to apply on Motor M1 when its speed reference is changed
  *        expressed in "Per Unit" and per PWM period */
void MC_SetAccelerationMotor_M1_PU( fixp30_t Acceleration  );

/* Sets the torque ramp to apply on Motor M1 when its torque reference is changed */
void MC_SetTorqueRampMotor_M1( fixp16_t TorqueRamp );

/* Sets the torque ramp to apply on Motor M1 in float when its torque reference is changed */
void MC_SetTorqueRampMotor_M1_F( float TorqueRamp );

/* Returns the electrical acceleration applied on Motor M1 when its speed reference is changed  */
fixp16_t MC_GetAccelerationMotor_M1(void);

/* Returns the electrical acceleration applied on Motor M1 when its speed reference is changed  */
float MC_GetAccelerationMotor_M1_F(void);

/* Returns the electrical acceleration applied on Motor M1 when its speed reference is changed */
fixp30_t MC_GetAccelerationMotor_M1_PU(void);

/* Sets the electrical rotation speed of Motor M1 */
void MC_SetSpeedReferenceMotor_M1( fixp16_t Speed );

/* Sets the electrical rotation speed of Motor M1 in float. */
void MC_SetSpeedReferenceMotor_M1_F( float Speed );

/* Sets the electrical rotation speed of Motor M1 expressed in "Per-Unit" */
void MC_SetSpeedReferenceMotor_M1_PU( fixp30_t Speed );

/* Returns the electrical rotor speed reference set for Motor M1 */
fixp16_t MC_GetSpeedReferenceMotor_M1(void);

/* Returns the electrical rotor speed reference set for Motor M1 */
float MC_GetSpeedReferenceMotor_M1_F(void);

/* Returns the electrical rotor speed reference set for Motor M1 */
fixp30_t MC_GetSpeedReferenceMotor_M1_PU(void);

/* Returns the average electrical rotor speed for Motor M1 */
fixp16_t MC_GetSpeedMotor_M1(void);

/* Returns the average electrical rotor speed for Motor M1 */
float MC_GetSpeedMotor_M1_F(void);

/* Returns the average electrical rotor speed for Motor M1 */
fixp30_t MC_GetSpeedMotor_M1_PU(void);

/* Returns the magnitude of EMF Electro Motive Force for Motor M1 */
float MC_GetEmfMagnitudeMotor_M1_F(void);

/* Returns the magnitude of EMF Electro Motive Force for Motor M1 */
fixp30_t MC_GetEmfMagnitudeMotor_M1_PU(void);

/* Sets the track angle flag for Motor M1 */
void MC_SetFlagFreezeTrackAngle_M1(bool value);

/* Sets the rated flux for Motor M1 */
void MC_SetRatedFluxMotor_M1(fixp24_t flux_VpHz);

/* Sets the torque produced on the shaft of Motor M1 */
void MC_SetTorqueReferenceMotor_M1( fixp16_t Torque );

/* Sets the torque produced on the shaft of Motor M1 in float */
void MC_SetTorqueReferenceMotor_M1_F( float Torque );

/* Sets the mechanical torque to produce on the shaft of Motor M1 expressed in "Per Unit" */
void MC_SetTorqueReferenceMotor_M1_PU( fixp30_t Torque );

/* Returns the torque reference for Motor M1 */
fixp16_t MC_GetTorqueReferenceMotor_M1(void);

/* Returns the torque reference for Motor M1 */
float MC_GetTorqueReferenceMotor_M1_F(void);

/* Returns the torque reference for Motor M1 */
fixp30_t MC_GetTorqueReferenceMotor_M1_PU(void);

/* Returns the torque currently produced on the shaft of Motor M1 */
fixp16_t MC_GetTorqueMotor_M1( void );

/* Returns the torque currently produced on the shaft of Motor M1 */
float MC_GetTorqueMotor_M1_F(void);

/* Returns the torque currently produced on Motor M1 */
fixp30_t MC_GetTorqueMotor_M1_PU(void);

/* Programs the current reference to Motor M1 for later or immediate execution */
void MC_SetCurrentReferenceMotor_M1( dq_fixp16_t Idqref );

/* Programs the current reference to Motor M1 for later or immediate execution in float */
void MC_SetCurrentReferenceMotor_M1_F( dq_float_t Idqref );

/* Programs the current reference for Motor M1 for later or immediate execution, in "Per Unit" */
void MC_SetCurrentReferenceMotor_M1_PU( dq_fixp30_t Idqref );

/* Returns the Current reference set for Motor M1 */
dq_fixp16_t MC_GetCurrentReferenceMotor_M1(void);

/* Returns the Current reference set for Motor M1 */
dq_float_t MC_GetCurrentReferenceMotor_M1_F(void);

/* Returns the Current measured for Motor M1 */
dq_fixp30_t MC_GetCurrentReferenceMotor_M1_PU(void);

/* Returns the Current measured for Motor M1 */
dq_fixp16_t MC_GetCurrentMotor_M1(void);

/* Returns the Current reference set for Motor M1*/
dq_float_t MC_GetCurrentMotor_M1_F(void);

/* Returns the Current reference set for Motor M1  */
dq_fixp30_t MC_GetCurrentMotor_M1_PU(void);

/* Specifies the duty cycles to apply on the phase voltages in the DQ frame */
void MC_SetDutyCycleMotor_M1_PU( dq_fixp30_t DutyCycle );

/* Returns the duty cycles applied on the phase voltages in the DQ frame */
dq_fixp30_t MC_GetDutyCycleMotor_M1_PU(void);

/* Returns the Control Mode used for Motor M1. */
MC_ControlMode_t MC_GetControlModeMotor_M1(void);

/* Returns the average measured motor power expressed in watt for Motor M1. */
float_t MC_GetAveragePowerMotor_M1_F(void);

/* Sets the control mode for Motor M1 to @p mode and returns true on success */
bool MC_SetControlModeMotor_M1( MC_ControlMode_t mode );

/* Sets the polarization offset values to use for Motor M1 */
MC_RetStatus_t MC_SetPolarizationOffsetsMotor_M1( PolarizationOffsets_t * PolarizationOffsets );

/* Returns the polarization offset values measured or set for Motor M1 */
MC_RetStatus_t MC_GetPolarizationOffsetsMotor_M1( PolarizationOffsets_t * PolarizationOffsets );

/* Returns the state of the polarization offsets measurement procedure */
PolarizationState_t MC_GetPolarizationStateMotor_M1( void );

/* Acknowledges Motor Control faults that occurred on Motor M1 */
bool MC_AcknowledgeFaultsMotor_M1( void );

/* Returns a bit-field showing non acknowledged faults that occurred on Motor M1 */
uint32_t MC_GetOccurredFaultsMotor_M1(void);

/* Returns a bit-field showing any currently active fault on Motor M1 */
uint32_t MC_GetCurrentFaultsMotor_M1(void);

/* Returns the current state of Motor M1 state machine */
MCI_State_t  MC_GetSTMStateMotor_M1(void);

/* Sets HSO minimum crossover frequency */
void MC_SetMinHSOCrossoverFreqMotor_M1(float frequency);

 
/* Sets HSO crossover frequency */
void MC_SetHSOCrossoverFreqMotor_M1(float frequency);

/* Configures RsDC estimation procedure, full procedure (Rs estimation and motor aligment) or only motor aligment */
void MC_SetRsDCEstimationAlignOnlyMotor_M1(bool value);

/* Enables RsDC estimation procedure. to be done before doing an FOC mode transition */
void MC_SetRsDCEstimationEnableMotor_M1(void);

/* Disables RsDC estimation procedure. to be done before doing an FOC mode transition */
void MC_SetRsDCEstimationDisableMotor_M1(void);

/* Returns the state of the RsDC estimation procedure */
RsDC_estimationState_t MC_GetRsDCEstimationStateMotor_M1(void);

/* Enables angle estimation procedure at startup. To be done before doing a FOC mode transition */
void MC_EnablePulseMotor_M1(void);

/* Disables angle estimation procedure at startup. To be done before doing a FOC mode transition */
void MC_DisablePulseMotor_M1(void);

/* Indicates whether pulses processing is completed */
bool MC_IsPulseBusyMotor_M1(void);

/* Not implemented MC_Profiler function */
uint8_t MC_ProfilerCommand (uint16_t rxLength, uint8_t *rxBuffer, int16_t txSyncFreeSpace, uint16_t *txLength, uint8_t *txBuffer);

/* returns the current position of Motor M1. */
float_t MC_GetCurrentPosition_M1(void);

/* returns the target position of Motor M1. */
float_t MC_GetTargetPosition_M1(void);

/* returns the total movement duration to reach the target position of Motor M1. */
float_t MC_GetMoveDuration_M1(void);

/* returns the current angle of position control algorithm of Motor M1. */
float_t MC_GetCtrlPositionAngle_M1(void);

/* sets the current angle of position control algorithm of Motor M1. */
void MC_SetCtrlPositionAngle_M1(float_t fCurrentPosition);

/* sets the application position origin offset of Motor M1. */
void MC_SetPositionOriginOffset_M1(float_t fOriginOffset);

/* returns the application position origin offset of Motor M1. */
float_t MC_GetPositionOriginOffset_M1(void);

/* Sets the proportional gain of the Position Regulator PID for Motor M1 */
void MC_SetPositionRegulatorKp_M1(float_t fKp_si);

/* Sets the integral gain of the Position Regulator PID for Motor M1 */
void MC_SetPositionRegulatorKi_M1(float_t fKi_si);

/* Sets the derivative gain of the Position Regulator PID for Motor M1 */
void MC_SetPositionRegulatorKd_M1(float_t fKd_si);

/* Returns the proportional gain of the Position Regulator PID for Motor M1 */
float_t MC_GetPositionRegulatorKp_M1(void);

/* Returns the integral gain of the Position Regulator PID for Motor M1 */
float_t MC_GetPositionRegulatorKi_M1(void);

/* Returns the derivative gain of the Position Regulator PID for Motor M1 */
float_t MC_GetPositionRegulatorKd_M1(void);

/**
  * @}
  */

/**
  * @}
  */

/**
  * @}
  */
  
/**
  * @}
  */
#ifdef __cplusplus
}
#endif /* __cpluplus */

#endif /* MC_API_FOC_H */


/************************ (C) COPYRIGHT 2025 STMicroelectronics *****END OF FILE****/