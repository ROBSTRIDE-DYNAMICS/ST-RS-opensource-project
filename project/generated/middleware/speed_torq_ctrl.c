/**
 ******************************************************************************
 * @file    speed_torq_ctrl.c
 * @author  Motor Control SDK Team, ST Microelectronics
 * @brief   This file provides firmware functions of the speed and torque control
 *          HSO component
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
  * @ingroup speed_torq_ctrl_hso
  */

/* Includes ------------------------------------------------------------------*/
#include "speed_torq_ctrl.h"
#include "parameters_conversion.h"
#include "motor_parameters.h"

/** @addtogroup FOC_LLAPI
  * @{
  */

/** @addtogroup SpeednTorqCtrl Speed & torque control
  *
  * @brief speed and torque control component for the High Sensitivity Observer
  *
  * The aim of this component is to compute a @f$Iqd@f$ reference in order to maintain 
  * the targeted speed when closed loop speed control is activated or maintain the targeted 
  * torque if the closed loop torque control is activated.
  *
  * For speed regulation it uses the PID speed regulator as shown in the picture below. It 
  * also embeds a [DC bus protection](bus_protection.md) feature that acts on the torque when DC bus reaches
  * the upper or lower DC bus boundaries.
  *  
  * ![](speed_torque_ctrl.png)
  *
  * The speed and torque control component embeds a DC bus protection feature useful during development phase.
  * Iq reference current limitation (minimum and  maximum) are computed dynamically considering the level of measured Bus voltage, the HW board limitations and
  * maximum allowed current. At low speed (below 1Hz), baseline current limit is used. In Close Loop speed, those limitations are used in PI Speed to limit the computed output Iq reference. 
  * In Open loop and Close loop current, used also to limit the Iq reference.
  *
  * As shown in the picture below:
  *  - the acceleration torque will be limited if the measured DC bus is within the range acceleration limit range
  *  - the regenerative torque will be limited if the measured DC bus is within the range regeneration limit range
  *
  *  ![](dc_bus_protection.png)
  *
  * |                   | Iq reference Min                          | Iq Reference Max                         | 
  * | ----------------- | ----------------------------------------- | ---------------------------------------- |
  * | Running forwards  | - (Regenerative factor) * Maximum Current | (Acceleration factor ) * Maximum Current |
  * | Running backwards | -(Acceleration factor )* Maximum Current  | (Regenerative factor) * Maximum Current  |
  *
  * @{
  */
  
/* Private define ------------------------------------------------------------*/

/* Private variables----------------------------------------------------------*/

/* Performs the CPU load measure of FOC main tasks. */

/* Private functions ---------------------------------------------------------*/

static fixp30_t CircleLimitation(fixp30_t reference, const fixp30_t limit);


/**
  * @brief  Initializes speed & torque control component.
  *         It Should be called during Motor control middleware initialization
  * @param  pHandle speed & torque control handler
  */
void STC_Init(STC_Handle_t* pHandle, FLASH_Params_t const *flashParams)
{
  float maxCurrent_A 	= flashParams->motor.maxCurrent;
  float pid_freq_hz 	= (float_t)pHandle->pidSpeed_rate_hz;

  fixp30_t current_limit = FIXP30(maxCurrent_A / flashParams->scale.current);
  PIDREG_SPEED_init(&pHandle->PIDSpeed, flashParams->scale.current, flashParams->scale.frequency, pid_freq_hz);
  PIDREG_SPEED_setKp_si(&pHandle->PIDSpeed, flashParams->PIDSpeed.pidSpdKp);
  PIDREG_SPEED_setKi_si(&pHandle->PIDSpeed, flashParams->PIDSpeed.pidSpdKi);

  pHandle->friction_iq_amplitude_pu = FIXP30(SPEED_FRICTION_IQ_A_M1 / flashParams->scale.current);
  pHandle->friction_full_speed_pu = FIXP30(SPEED_FRICTION_FULL_RPM_M1 *
      flashParams->motor.polePairs / (60.0f * flashParams->scale.frequency));
  pHandle->friction_iq_pu = 0;


  /* Speedramp to 1Hz/s */
  fixp24_t hz_pu_psec = FIXP_MPY(100, FIXP24(1.0f / flashParams->scale.frequency), 0); // 24 = 0 x 24
  pHandle->speed_ramp_pu_per_isr = FIXP24_mpy(hz_pu_psec, FIXP30(1.0f / pid_freq_hz)); // 30 = 24 x 30 >> 24
  
  /* Torque ramp to 1A/s */
  fixp24_t Amp_pu_psec = FIXP_MPY(1.0, FIXP24(1.0f / flashParams->scale.current), 0); 
  pHandle->torque_ramp_pu_per_isr = FIXP24_mpy(Amp_pu_psec, FIXP30(1.0f / pid_freq_hz)); 

  /* Initialize current limiting */
  pHandle->I_max_pu = FIXP30( maxCurrent_A / flashParams->scale.current );
  pHandle->OneOverMaxIq_pu = FIXP24(1.0f / FIXP30_toF(pHandle->I_max_pu));
  PIDREG_SPEED_setOutputLimits(&pHandle->PIDSpeed, current_limit, -current_limit);
}

#if defined (CCMRAM)
#if defined (__ICCARM__)
#pragma location = ".ccmram"
#elif defined (__CC_ARM) || defined(__GNUC__)
__attribute__((section (".ccmram")))
#endif
#endif
/**
  * @brief  Performs speed and torque control.
  *         
  * @param  pHandle speed & torque control handler
  * @param  In input data structure 
  */
void STC_Run(STC_Handle_t* pHandle, STC_input_t *In)
{
  /* Speed reference ramping */
  fixp30_t speed_ramp = pHandle->speed_ramp_pu_per_isr;
  fixp30_t speed_delta_pu = pHandle->speed_ref_active_pu - pHandle->speed_ref_ramped_pu;
  pHandle->speed_ref_ramped_pu += FIXP_sat(speed_delta_pu, speed_ramp, -speed_ramp);

  /* Torque reference ramping */
  fixp30_t torque_ramp = pHandle->torque_ramp_pu_per_isr;
  fixp30_t torque_delta_pu = pHandle->Iq_ref_active_pu - pHandle->Iq_ref_ramped_pu;
  pHandle->Iq_ref_ramped_pu += FIXP_sat(torque_delta_pu, torque_ramp, -torque_ramp);  

  /* speed feedback */
  fixp30_t Fe_pu        = In->emfSpeed; /* Electrical frequency based on EMF magnitude */
  fixp30_t Fe_AngSpd_pu = In->SpeedLP;  /* Electrical frequency based on angle change */
  Currents_Idq_t Idq_ref_pu;            /* Current reference from speed controller */
  pHandle->friction_iq_pu = 0;

  /* Current Reference Calculation */
  /* (Calculate Id_ref, Iq_ref for the current controller, based on
   * setpoints, speed, bus voltage and maximum current)
   */

  if ((pHandle->pCtrlFlag->SpeedControlEnabled) && ( true == pHandle->pCtrlFlag->pwmControlEnable))
  {
    /* 仅速度闭环/PWM有效时按斜坡给定建立奇对称前馈；零给定为零。
     * 先将前馈夹在当前Iq边界内，再为PI保留剩余输出空间，避免相加绕过限流。
     * 中频任务独占更新；最终Id/Iq圆限幅仍由STC_Limit执行。 */
    fixp30_t ff = 0;
    if ((pHandle->friction_iq_amplitude_pu > 0) && (pHandle->friction_full_speed_pu > 0))
    {
      fixp30_t ref = FIXP_sat(pHandle->speed_ref_ramped_pu,
          pHandle->friction_full_speed_pu, -pHandle->friction_full_speed_pu);
      ff = (fixp30_t)(((int64_t)pHandle->friction_iq_amplitude_pu * ref) /
          pHandle->friction_full_speed_pu);
    }
    ff = FIXP_sat(ff, pHandle->Iq_max_pu, pHandle->Iq_min_pu);
    pHandle->friction_iq_pu = ff;
    PIDREG_SPEED_setOutputLimits(&pHandle->PIDSpeed,
        pHandle->Iq_max_pu - ff, pHandle->Iq_min_pu - ff);
    /* Run the speed PID controller */
    if (pHandle->PIDSpeed.Ki_fps.value == 0) PIDREG_SPEED_setUi_pu(&pHandle->PIDSpeed, FIXP30(0.0f)); /* Clear speed integrator if Ki == 0 */
    Idq_ref_pu.Q = PIDREG_SPEED2_run(&pHandle->PIDSpeed, pHandle->speed_ref_ramped_pu - Fe_pu, pHandle->speed_ref_ramped_pu - Fe_AngSpd_pu);
    Idq_ref_pu.Q = FIXP_sat(Idq_ref_pu.Q + ff, pHandle->Iq_max_pu, pHandle->Iq_min_pu);
    pHandle->Idq_ref_spd_pu.Q = Idq_ref_pu.Q;
    pHandle->Idq_ref_spd_pu.D = pHandle->Idq_ref_pu.D; /* D current reference is not modified by speed controller, but can be used for flux weakening and MTPA, or set by user */
  }
  else if ((pHandle->pCtrlFlag->currentControlEnabled) && ( true == pHandle->pCtrlFlag->pwmControlEnable))
  {
    /* While speed PID is not in control, set the integrator to present q-current */
    PIDREG_SPEED_setUi_pu(&pHandle->PIDSpeed, In->Iq_pu);
    pHandle->Idq_ref_spd_pu.D = pHandle->Idq_ref_pu.D;
    /* Use the ramped torque directly as Q current reference */
    pHandle->Idq_ref_spd_pu.Q = pHandle->Iq_ref_ramped_pu;
  }
  else{
    /* While speed PID is not in control, set the integrator to present q-current */
    PIDREG_SPEED_setUi_pu(&pHandle->PIDSpeed, In->Iq_pu);
    if (true == pHandle->pCtrlFlag->closedLoopAngleEnabled)
    {
      pHandle->Idq_ref_spd_pu.D = FIXP30(0.0f); /* Closed loop angle control, speed reference is set to 0 */
      pHandle->Idq_ref_spd_pu.Q = FIXP30(0.0f);
      pHandle->speed_ref_ramped_pu = Fe_AngSpd_pu; /* copy present speed to ramp generator */
      pHandle->Iq_ref_ramped_pu = FIXP30(0.0f);
    }
  }
} /* end of STC_Run() */

void STC_Limit(STC_Handle_t* pHandle)
{
  fixp30_t Id_ref_active_pu = FIXP30(0.0f);
  fixp30_t Iq_ref_active_pu = FIXP30(0.0f);
  fixp30_t I_max_pu = pHandle->I_max_pu;

  /* Select the Q-current reference and limit where required */
  if ((true == pHandle->pCtrlFlag->SpeedControlEnabled) || \
  ((pHandle->pCtrlFlag->currentControlEnabled) && ( true == pHandle->pCtrlFlag->pwmControlEnable)))
  {
    /* Use Q-current reference from speed controller */
    Iq_ref_active_pu = pHandle->Idq_ref_spd_pu.Q; /* Already limited by Iq_max, Iq_min by PID */
    Id_ref_active_pu = pHandle->Idq_ref_spd_pu.D; /* D-current reference from MCI, or from MTPA and/or flux weakening if enabled */
  }
  else
  {
    /* No speed control */
    Id_ref_active_pu = pHandle->Idq_ref_pu.D; /* D-current reference from MCI */
    if (true == pHandle->pCtrlFlag->closedLoopAngleEnabled)
    {
      /* Closed loop current */
      /* Use Q-current reference from MCI or throttle input */
      Iq_ref_active_pu = FIXP_sat(pHandle->Iq_ref_active_pu, pHandle->Iq_max_pu, pHandle->Iq_min_pu);
    }
    else
    {
      /* Open loop current */
      /* Use Q-current reference from MCI */
      Iq_ref_active_pu = FIXP_sat(pHandle->Idq_ref_pu.Q, pHandle->Iq_max_pu, pHandle->Iq_min_pu);
    }
  }

  /* Limit the D-current reference */
  fixp30_t Id_ref_limited_pu = FIXP_sat(Id_ref_active_pu, I_max_pu, -I_max_pu);

  /* Calculate Q-current remaining in circle */
  fixp30_t Iq_ref_circle_max = CircleLimitation(Id_ref_limited_pu, I_max_pu);

  /* Actual Q-current reference is the active reference limited by the circle */
  fixp30_t Iq_ref_limited_pu = FIXP_sat(Iq_ref_active_pu, Iq_ref_circle_max, -Iq_ref_circle_max);

  /* Store the limited references */
  pHandle->Idq_ref_limited_pu.D = Id_ref_limited_pu;
  pHandle->Idq_ref_limited_pu.Q = Iq_ref_limited_pu;
} /* end of STC_Limit() */



/**
  * @brief  Set speed ramp value.
  * @param  pHandle speed & torque control handler
  * @param  flashParams flash parameters
  * @param  Delta Speed in float 
  * @param  time in ms
  */
void STC_SetSpeedRamp(STC_Handle_t* pHandle, FLASH_Params_t const *flashParams, float DeltaSpeed, float Durationms)
{
  if (Durationms > 0.0f)
  {
    pHandle->speed_ramp_pu_per_isr = FIXP30((DeltaSpeed / flashParams->scale.frequency) /
        ((Durationms / 1000.0f) * pHandle->PIDSpeed.pid_freq_hz));
  }
  else
  {
    /* MCSDK6-compatible zero-duration ramp: apply the target immediately. */
    pHandle->speed_ref_ramped_pu = pHandle->speed_ref_active_pu;
    pHandle->speed_ramp_pu_per_isr = FIXP30(1.0f);
  }
} /* end of STC_SetSpeedRamp() */

/**
  * @brief  Set torque ramp value.
  * @param  pHandle speed & torque control handler
  * @param  flashParams flash parameters
  * @param  Delta Torque in float 
  * @param  time in ms
  */
void STC_SetTorqueRamp(STC_Handle_t* pHandle, FLASH_Params_t const *flashParams, float DeltaTorque, float Durationms)
{
  if (Durationms > 0.0f)
  {
    pHandle->torque_ramp_pu_per_isr = FIXP30((DeltaTorque / flashParams->scale.current) /
        ((Durationms / 1000.0f) * pHandle->PIDSpeed.pid_freq_hz));
  }
  else
  {
    /* MCSDK6-compatible zero-duration ramp: apply the target immediately. */
    pHandle->Iq_ref_ramped_pu = pHandle->Iq_ref_active_pu;
    pHandle->torque_ramp_pu_per_isr = FIXP30(1.0f);
  }
} /* end of STC_SetTorqueRamp() */

#if defined (CCMRAM)
#if defined (__ICCARM__)
#pragma location = ".ccmram"
#elif defined (__CC_ARM) || defined(__GNUC__)
__attribute__((section (".ccmram")))
#endif
#endif
static inline fixp30_t CircleLimitation(fixp30_t reference, const fixp30_t limit)
{
  fixp30_t limit_squared = FIXP30_mpy(limit, limit);
  fixp30_t reference_squared = FIXP30_mpy(reference, reference);
  fixp30_t remainder_squared = limit_squared - reference_squared;
  remainder_squared = FIXP_sat(remainder_squared, FIXP30(1.0f), FIXP30(0.0f));
  return FIXP30_sqrt(remainder_squared);
} /* end of CircleLimitation() */

/**
  * @}
  */

/**
  * @}
  */

/**
  * @}
  */

/************************ (C) COPYRIGHT 2026 STMicroelectronics *****END OF FILE****/
