/**
  ******************************************************************************
  * @file    profiler_inertiaestim.h
  * @author  Motor Control SDK Team, ST Microelectronics
  * @brief   This file contains all definitions and functions prototypes for the
  *          profiler DC/AC component of the Motor Control SDK.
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
  *
  */

#ifndef _PROFILER_INERTIAESTIM_H_
#define _PROFILER_INERTIAESTIM_H_

#include "profiler_types.h"

#define INERTIAESTIM_NUMSPDS 		6 // How many constant speed steps to measure the friction coefficients
#define ONE_BY_NUMSPDS_MINUS_ONE	(1.0f/(INERTIAESTIM_NUMSPDS - 1.0f))
#define SPEED_CONTROL_CROSSOVER_FREQ_RPS 	(10.0f * M_TWOPI)
#define SPEED_CONTROL_PHASE_MARGIN			(60.0f*M_TWOPI/360.0f)

typedef enum _PROFILER_INERTIAESTIM_State_e_
{
	PROFILER_INERTIAESTIM_STATE_Idle,
	PROFILER_INERTIAESTIM_STATE_Align,
	PROFILER_INERTIAESTIM_STATE_FirstTorqueStep,
	PROFILER_INERTIAESTIM_STATE_FirstSpeedDecay,
	PROFILER_INERTIAESTIM_STATE_ConstSpd,
	PROFILER_INERTIAESTIM_STATE_SecondSpeedDecay,
	PROFILER_INERTIAESTIM_STATE_SecondTorqueStep,
	PROFILER_INERTIAESTIM_STATE_SpeedDecayToStandstill,
	PROFILER_INERTIAESTIM_STATE_Complete,
	PROFILER_INERTIAESTIM_STATE_Error,
} PROFILER_INERTIAESTIM_State_e;

typedef enum _PROFILER_INERTIAESTIM_Error_e_
{
	PROFILER_INERTIAESTIM_ERROR_None,
	PROFILER_INERTIAESTIM_ERROR_SpeedNotReached,
	PROFILER_INERTIAESTIM_ERROR_InertiaNotValid,
} PROFILER_INERTIAESTIM_Error_e;

typedef struct _PROFILER_INERTIAESTIM_FrictionData_
{
	fixp30_t		Spd_pu;
	fixp30_t		Iq_pu;

} PROFILER_INERTIAESTIM_FrictionData;

typedef struct _PROFILER_INERTIAESTIM_Obj_
{
	PROFILER_INERTIAESTIM_State_e	state;
	PROFILER_INERTIAESTIM_Error_e	error;

	/* inputs */
	uint16_t	NbSpdSteps;
	fixp30_t	MaxSpd_ref_pu;
	float_t		Flux_VpHz;
	float_t 	Flux_Wb;
	/* outputs */
	float_t 	inertia;
	float_t		Kps;
	float_t		Kis;

	/* configuration */
	uint32_t	measurement_counts;
	uint32_t	max_error_counts;
	float_t		measurement_time_s;
	float_t		DecayTimeEstim_s;
	fixp30_t     CurToRamp_sf_pu;
	fixp30_t		Id_ref_pu;
	fixp30_t		Iq_ref_pu;
	fixp30_t		ramp_rate_A_pu_per_cycle;
	fixp24_t		ChargeScale_pu;
	fixp30_t		WetFrictionScale_pu;
	fixp30_t		QuadraticFrictionScale_pu;
	fixp30_t		DryFrictionCnt;

	float_t		background_rate_hz;
	float_t		isrFreq_Hz;
    float_t 	fullScaleCurrent_A;
    float_t 	fullScaleVoltage_V;
    float_t		fullScaleFreq_Hz;
    float_t		Polepairs;

	/* InertiaEstim state data */
	uint32_t 	counter;
	uint32_t	error_counter;
	uint16_t	N_spd;
	float_t		QuadraticFrictionCoef;
	float_t 	WetFrictionCoef;
	float_t		DryFrictionCoef;
	float_t		SpeedPole_rps;
	fixp30_t		ActiveSpdRef_pu;
	fixp24_t		Charge_Q_LP_pu;
	fixp30_t		SpeedPoleTs;
	fixp30_t		I_prev;
	fixp30_t		W_prev;
	fixp30_t		spdSquared_prev;
	fixp24_t		FrictionImpulse;
	fixp30_t		spdStart_pu;
	fixp30_t		Iq_LP;
	fixp30_t		dither;
	PROFILER_INERTIAESTIM_FrictionData	Spds[INERTIAESTIM_NUMSPDS];

} PROFILER_INERTIAESTIM_Obj;

typedef PROFILER_INERTIAESTIM_Obj *PROFILER_INERTIAESTIM_Handle;

void PROFILER_INERTIAESTIM_init(PROFILER_INERTIAESTIM_Handle handle);

void PROFILER_INERTIAESTIM_setParams(PROFILER_INERTIAESTIM_Handle handle, PROFILER_Params *pParams);

void PROFILER_INERTIAESTIM_run(PROFILER_INERTIAESTIM_Handle handle, MOTOR_Handle motor);

void PROFILER_INERTIAESTIM_runBackground(PROFILER_INERTIAESTIM_Handle handle, MOTOR_Handle motor);

void PROFILER_INERTIAESTIM_reset(PROFILER_INERTIAESTIM_Handle handle, MOTOR_Handle motor);

/* Accessors */
void PROFILER_INERTIAESTIM_setMeasurementTime(PROFILER_INERTIAESTIM_Handle handle, const float_t time_seconds);

#endif /* _PROFILER_INERTIAESTIM_H_ */
/* end of profiler_inertiaestim.h */
