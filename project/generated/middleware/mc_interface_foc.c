/**
  ******************************************************************************
  * @file    mc_interface_foc.c
  * @author  Motor Control SDK Team, ST Microelectronics
  * @brief   This file provides firmware functions that implement the features
  *          of the MC Interface component of the Motor Control SDK.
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
  * @ingroup MCInterfaceFOC
  */

/* Includes ------------------------------------------------------------------*/
#include "mc_math.h"
#include "mc_interface_foc.h"
#include "drive_parameters.h" 
#include "parameters_conversion.h"
#include "mc_parameters_foc.h"
#include "../../Encoder/encoder_feedback.h"


/** @addtogroup MCCockpitFOC 
  * @{
  */

/** @addtogroup MCInterfaceFOC Motor Control Interface for FOC
  * @brief MC Interface component of the Motor Control SDK for FOC applications
  *
  *  This interface allows for performing basic operations on the motor driven by a
  *  Motor Control SDK based application. With it, motors can be started and stopped, speed or
  *  torque ramps can be programmed and executed and information on the state of the motor can
  *  be retrieved, among others.
  *
  *  These functions aims at being the main interface used by an application to control the motor.
  * 
  * @{
  */

/* Private macros ------------------------------------------------------------*/

/* Private functions ---------------------------------------------------------*/
/**
  * @brief  Limits an electrical speed reference when the drive is in speed mode.
  * @param  pHandle Pointer on the target motor drive structure.
  * @param  speedHz Electrical speed reference expressed in Hz.
  * @retval Limited electrical speed reference expressed in Hz.
  */
static float_t MCI_LimitSpeedReferenceHz(const MCI_Handle_t *pHandle, float_t speedHz)
{
  float_t limitedSpeedHz = speedHz;

  if (MCM_SPEED_MODE == pHandle->pFOCVars->controlMode)
  {
    const float_t maxSpeedHz = ((float_t)MAX_APPLICATION_SPEED_RPM_M1
                              * (float_t)pHandle->pFOCVars->polePairs) / 60.0f;
    if (limitedSpeedHz > maxSpeedHz)
    {
      limitedSpeedHz = maxSpeedHz;
    }
    else if (limitedSpeedHz < -maxSpeedHz)
    {
      limitedSpeedHz = -maxSpeedHz;
    }
    else
    {
      /* Speed reference is already inside the application limits. */
    }
  }

  return limitedSpeedHz;
}

/* Functions -----------------------------------------------*/

/**
  * @brief  Initializes all the object variables, usually it has to be called
  *         once right after object creation. It is also used to assign the FOC
  *         drive object to be used by MC Interface.
  * @param  pHandle pointer on the component instance to initialize.
  * @param  pFOCVars pointer to FOC vars to be used by MCI.
  */
__weak void MCI_Init( MCI_Handle_t * pHandle, pFOCVars_t pFOCVars, FLASH_Params_t const *flashParams)
{
  pHandle->flashParams = flashParams;
  pHandle->pFOCVars = pFOCVars;
  pHandle->flashParams = flashParams;
  pHandle->DirectCommand = MCI_NO_COMMAND;
  pHandle->State = IDLE;
  pHandle->CurrentFaults = MC_NO_FAULTS;
  pHandle->PastFaults = MC_NO_FAULTS;

}

/**
  * @brief  Sets the motor current references $I_q$ and $I_d$ directly.
  *
  * $I_d$ and $I_q$ are provided in floating point format an in Amperes. 
  *
  * @param pHandle handle on the targer motor
  * @param Idq the current references
  */
void MCI_SetCurrentReferences_F( MCI_Handle_t * pHandle, dq_float_t Idq )
{
    fixp30_t Id_ref_pu, Iq_ref_pu;
    fixp30_t I_max_pu = pHandle->pSTC->I_max_pu;

    Id_ref_pu = FIXP30( Idq.D / pHandle->flashParams->scale.current );
    Id_ref_pu = FIXP_sat( Id_ref_pu, I_max_pu, -I_max_pu );

    Iq_ref_pu = FIXP30( Idq.Q / pHandle->flashParams->scale.current );
    Iq_ref_pu = FIXP_sat( Iq_ref_pu, I_max_pu, -I_max_pu );

    /* TODO: Protect with a critical section */
    pHandle->pSTC->Idq_ref_pu.D = Id_ref_pu;
    pHandle->pSTC->Idq_ref_pu.Q = Iq_ref_pu;
}

/**
  * @brief  Sets the motor current references $I_q$ and $I_d$ directly.
  *
  * $I_d$ and $I_q$ are provided in in Per Unit using a fixed point format. 
  *
  * @param pHandle handle on the targer motor
  * @param Idq the current references
  */
void MCI_SetCurrentReferences_PU( MCI_Handle_t * pHandle, Currents_Idq_t Idq )
{
    /* TODO: Protect with a critical section */
    pHandle->pSTC->Idq_ref_pu.D = Idq.D;
    pHandle->pSTC->Idq_ref_pu.Q = Idq.Q;
}

/**
  * @brief  Sets the motor current references $I_q$ and $I_d$ directly.
  *
  * $I_d$ and $I_q$ are provided in Amperes using the Q16 format. 
  *
  * @param pHandle handle on the targer motor
  * @param Idq the current references
  */
void MCI_SetCurrentReferences( MCI_Handle_t * pHandle, dq_fixp16_t Idq )
{
    /* Convert from fixp16_t A to fixp30_t _pu_A */
    fixp30_t Id_ref_pu, Iq_ref_pu;
    fixp30_t I_max_pu = pHandle->pSTC->I_max_pu;

    Id_ref_pu = FIXP16_mpy(Idq.D, FIXP30(1.0f / pHandle->flashParams->scale.current));
    Id_ref_pu = FIXP_sat(Id_ref_pu, I_max_pu, -I_max_pu);

    Iq_ref_pu = FIXP16_mpy(Idq.Q, FIXP30(1.0f / pHandle->flashParams->scale.current));
    Iq_ref_pu = FIXP_sat( Iq_ref_pu, I_max_pu, -I_max_pu );

    /* TODO: Protect with a critical section */
    pHandle->pSTC->Idq_ref_pu.D = Id_ref_pu;
    pHandle->pSTC->Idq_ref_pu.Q = Iq_ref_pu;
}

/**
  * @brief  Initiates the start-up procedure for a Motor
  *
  *  The MCI_StartMotor() function triggers the start-up procedure of the target motor
  * and returns immediately. It returns true if successful, or an error
  * code identifying the reason for failure if not.
  *
  *  This function is not blocking: it only initiates the start-up procedure. When
  * the procedure completes, the state machine of the motor goes to the #RUN state.
  * The state of the motor can be queried with the MCI_GetSTMState() function.
  *
  *  At the end of the start-up procedure, the motor is ready to be controlled by the
  * application.
  *
  *  The state machine of the motor must be in the #IDLE state for this function to
  * succeed. If it is not the case, the start-up procedure is not triggered and
  * the false status is returned.
  *
  * @param  pHandle Pointer on the component instance to work on.
  * @retval returns true if successfully executed, or an error code otherwise.
  * 
  */
__weak bool MCI_StartMotor( MCI_Handle_t * pHandle )
{
  bool RetVal = false;

  if ((IDLE == MCI_GetSTMState(pHandle)) &&
            (MC_NO_FAULTS == MCI_GetOccurredFaults(pHandle)) &&
            (MC_NO_FAULTS == MCI_GetCurrentFaults(pHandle)))
  {
    pHandle->DirectCommand = MCI_START;
    RetVal = true;
  }

  return (RetVal);
}

/**
  * @brief  Initiates the polarization offsets measurement procedure
  *
  *  The MCI_StartOffsetMeasurments() function triggers the polarization offsets 
  * measurement procedure and returns immediately. It returns true if successful, 
  * or an error code identifying the reason for failure if not.
  *
  *  This function is not blocking: it only initiates the polarization offsets measurement. 
  * When the procedure completes, the state machine of the motor goes to the #IDLE state.
  * The state of the motor can be queried with the MCI_GetSTMState() function.
  *
  *  The state machine of the motor must be in the #IDLE state for this function to
  * succeed. If it is not the case, the start-up procedure is not triggered and
  * the false status is returned.
  * 
  * @param  pHandle Pointer on the component instance to work on.
  * @retval returns true if successfully executed, or an error code otherwise.
  * 
  */
__weak bool MCI_StartOffsetMeasurments(MCI_Handle_t *pHandle)
{
  bool RetVal;

  if ((IDLE == MCI_GetSTMState(pHandle)) &&
      (MC_NO_FAULTS == MCI_GetOccurredFaults(pHandle)) &&
      (MC_NO_FAULTS == MCI_GetCurrentFaults(pHandle)))
  {
    pHandle->DirectCommand = MCI_MEASURE_OFFSETS;
    pHandle->pFOCVars->PolarizationState = NOT_DONE;
    RetVal = true;
  }
  else
  {
    /* reject the command as the condition are not met */
    RetVal = false;
  }

  return (RetVal);
}

/**
  * @brief  Initiates the start-up procedure for a Motor and the polarization offsets
  *         measurement procedure if needed
  *
  *  The MCI_StartWithPolarizationMotor() function triggers the start-up procedure of 
  * the target motor and returns immediately. It returns true if successful, or 
  * an error code identifying the reason for failure if not.
  *
  *  This function is not blocking: it only initiates the start-up procedure. When
  * the procedure completes, the state machine of the motor goes to the #RUN state.
  * The state of the motor can be queried with the MCI_GetSTMState() function.
  *
  *  At the end of the start-up procedure, the motor is ready to be controlled by the
  * application.
  *
  *  The state machine of the motor must be in the #IDLE state for this function to
  * succeed. If it is not the case, the start-up procedure is not triggered and
  * the false status is returned.
  *
  *  If the polarization offsets have not been either measured by or provided to the
  * Motor Control subsystem before this function is called, the polarization offsets
  * measurement procedure is executed before the motor is started. See
  * MC_StartPolarizationOffsetsMeasurementMotor1() for the polarization offsets
  * measurements procedure and the MC_SetPolarizationOffsetsMotor1() function.
  * 
  * @param  pHandle Pointer on the component instance to work on.
  * @retval bool returns true if successfully executed, or an
  *         false otherwise.
  */
__weak bool MCI_StartWithPolarizationMotor( MCI_Handle_t * pHandle )
{
  bool RetVal = false;

  if ((IDLE == MCI_GetSTMState(pHandle)) &&
            (MC_NO_FAULTS == MCI_GetOccurredFaults(pHandle)) &&
            (MC_NO_FAULTS == MCI_GetCurrentFaults(pHandle)))
  {
    pHandle->DirectCommand = MCI_START;
    pHandle->pFOCVars->flagStartWithCalibration = true;
    pHandle->pFOCVars->PolarizationState = NOT_DONE;

    RetVal = true;
  }

  return (RetVal);
}

/**
  * @brief  Initiates the stop procedure for a Motor.
  *
  *  The MCI_StopMotor() function triggers the stop procedure of the motor
  * and returns immediately. It returns true if successful, or an error
  * code identifying the reason for failure if not.
  *
  *  This function is not blocking: it only initiates the stop procedure. When
  * this procedure completes, the state machine of the motor goes to the #IDLE state.
  * The state of the motor can be queried with the MCI_GetSTMState() function.
  *
  *  At the end of the stop procedure, the motor is not under control anymore.
  *
  *  The state machine of the motor can be in be in the #RUN, #CHARGE_BOOT_CAP,
  * #OFFSET_CALIB or #STATE_RSDCESTIMATE states for this function to
  * succeed. If it is not the case, the stop procedure is not triggered and
  * the false status is returned.
  * 
  * @param  pHandle Pointer on the component instance to work on.
  * @retval returns true if successfully executed, or an error code otherwise.
  */
__weak bool MCI_StopMotor( MCI_Handle_t * pHandle )
{
  bool RetVal;
  bool status;
  MCI_State_t State;

  State = MCI_GetSTMState(pHandle);
  if (IDLE == State  || ICLWAIT == State)
  {
    status = false;
  }
  else
  {
    status = true;
  }

  if ((MC_NO_FAULTS == MCI_GetOccurredFaults(pHandle)) &&
      (MC_NO_FAULTS == MCI_GetCurrentFaults(pHandle)) &&
       status == true )
  {
    pHandle->DirectCommand = MCI_STOP;
    RetVal = true;
  }
  else
  {
    /* reject the command as the condition are not met */
    RetVal = false;
  }
  return(RetVal);
}

/**
  * @brief Returns current state of the state machine of the target motor.
  *
  * @param  pHandle Pointer on the target motor drive structure.
  */
__weak MCI_State_t  MCI_GetSTMState( MCI_Handle_t * pHandle )
{
  return pHandle->State;
}

/**
  * @brief Returns the lists of current and past faults that occurred on the target motor
  *
  *  This function returns two bitfields containing information about the faults currently 
  * present and the faults occurred since the state machine has been moved into the #FAULT_NOW 
  * state. 
  *
  * These two bitfields are 16 bits wide each and are concatenated into the 32-bit data. The 
  * 16 most significant bits contains the status of the current faults while that of the 
  * past faults is in the 16 least significant bits. 
  * 
  * @sa MCI_GetOccurredFaults, MCI_GetCurrentFaults
  *
  * @param  pHandle Pointer on the target motor drive structure.
  */
__weak uint32_t MCI_GetFaultState(MCI_Handle_t *pHandle)
{
  uint32_t LocalFaultState;

  LocalFaultState = (uint32_t)(pHandle->PastFaults);
  LocalFaultState |= (uint32_t)(pHandle->CurrentFaults) << 16;

  return (LocalFaultState);
}

/**
 * @brief Acknowledges Motor Control faults that occurred on the target motor 1.
 *
 *  This function must be called before the motor can be started again when a fault 
 * condition has occured. It clears the faults status and resets the state machine 
 * of the target motor to the #IDLE state provided that there is no active fault 
 * condition anymore.
 *
 *  If the state machine of the target motor is in the #FAULT_OVER state, the function
 * clears the list of past faults, transitions to the #IDLE state and returns true.
 * Otherwise, it oes nothing and returns false.
 *
 * @param  pHandle Pointer on the target motor drive structure.
 */
__weak bool MCI_FaultAcknowledged( MCI_Handle_t * pHandle )
{
  bool RetVal;

  if ((FAULT_OVER == MCI_GetSTMState(pHandle)) && (MC_NO_FAULTS == MCI_GetCurrentFaults(pHandle)))
  {
    pHandle->PastFaults = MC_NO_FAULTS;
    pHandle->DirectCommand = MCI_ACK_FAULTS;
    RetVal = true;
  }
  else
  {
    /* reject the command as the conditions are not met */
    RetVal = false;
  }
  return (RetVal);
}

/**
  * @brief Upadtes the fault status of the target motor  
  *
  *  The faults indicated in the @p hSetErrors parameter are added to the list of 
  * currently active faults conditions while those indicated in the @p hResetErrors 
  * parameter are removed from it. 
  *
  * The list of past faults (non active faults that occured in the past and that have 
  * not been cleared) is also updated with the @p hSetErrors parameter.
  *
  * @note This function is not meant to be called by the application.
  *
  * @param  pHandle Pointer on the target motor drive structure.
  * @param  hSetErrors Bit field reporting faults currently present
  * @param  hResetErrors Bit field reporting faults to be cleared
  */
__weak void MCI_FaultProcessing(MCI_Handle_t *pHandle, uint16_t hSetErrors, uint16_t hResetErrors)
{
  /* Set current errors */
  pHandle->CurrentFaults = (pHandle->CurrentFaults | hSetErrors ) & (~hResetErrors);
  pHandle->PastFaults |= hSetErrors;

  return;
}

/**
  * @brief Returns the list of non-acknowledged faults that occured on the target motor
  *
  * This function returns a bitfield indicating the faults that occured since the state machine
  * of the target motor has been moved into the #FAULT_NOW state.
  *
  * Possible error codes are listed in the @ref fault_codes "Fault codes" section.
  *
  * @param  pHandle Pointer on the target motor drive structure.
  */
uint32_t MCI_GetOccurredFaults( MCI_Handle_t * pHandle )
{
    /* For the time being, faults are still internally stored on 16 bits. */
  return ((uint16_t)pHandle->PastFaults);
}

/**
  * @brief Returns the list of faults that are currently active on the target motor
  *
  * Possible error codes are listed in the @ref fault_codes "Fault codes" section.
  *
  * @param  pHandle Pointer on the target motor drive structure.
  */
uint32_t MCI_GetCurrentFaults( MCI_Handle_t * pHandle )
{
    /* For the time being, faults are still internally stored on 16 bits. */
  return ((uint16_t)pHandle->CurrentFaults);
}

/** @brief Sets the control mode of the motor represented by @p pHandle to @p mode. */
bool MCI_SetControlMode( MCI_Handle_t * pHandle, MC_ControlMode_t mode )
{
  bool ret_val = true;
  FOCVars_t* pFOCVars = pHandle->pFOCVars;

  switch ( mode )
  {
    case MCM_OBSERVING_MODE:
    case MCM_OPEN_LOOP_VOLTAGE_MODE:
    case MCM_OPEN_LOOP_CURRENT_MODE:
    case MCM_PROFILING_MODE:      
    case MCM_SHORTED_MODE:      
      pFOCVars->controlMode = mode;      
      break;

    case MCM_TORQUE_MODE:
    case MCM_POSITION_MODE:
      if (!R00_RotorReady()) return false;
      pFOCVars->controlMode = mode;
      break;

    case MCM_SPEED_MODE:
      if (!R00_RotorReady()) return false;
      pFOCVars->controlMode = mode;
      /* Re-apply the limit when entering speed mode. This also covers a speed
       * reference that was written while another control mode was active. */
      MCI_SetSpeedReference_PU(pHandle, pHandle->pSTC->speed_ref_pu);
      break;

    default:
      /* Incorrect control mode set */
      pHandle->pFOCVars->ctrlFlag.SpeedControlEnabled = false;
      pHandle->pFOCVars->ctrlFlag.PositionControlEnabled = false;
      pHandle->pFOCVars->ctrlFlag.currentControlEnabled = false;
      pHandle->pFOCVars->ctrlFlag.forceZeroPwm = true;
      ret_val = false;
    }

    return ret_val;
}

/** @brief Returns the Control Mode used for the motor represented by @p pHandle. */
MC_ControlMode_t MCI_GetControlMode( MCI_Handle_t * pHandle )
{
  MC_ControlMode_t current_mode = pHandle->pFOCVars->controlMode;

  if (pHandle->pFOCVars->controlMode_prev != pHandle->pFOCVars->controlMode)
  {
    current_mode = pHandle->pFOCVars->controlMode_prev;
  }
  return current_mode;
}

void MCI_ExecSpeedRamp_F(MCI_Handle_t *pHandle, const float_t FinalSpeedRpm, uint16_t hDurationms)
{
  float_t pp = MCI_GetPolePairs(pHandle);
  float_t FinalSpeedInHz = (FinalSpeedRpm / 60.0f) * pp;
  FinalSpeedInHz = MCI_LimitSpeedReferenceHz(pHandle, FinalSpeedInHz);
  float_t delta_speed = fabsf(FinalSpeedInHz - ((FIXP30_toF(pHandle->pSTC->speed_ref_ramped_pu) * pHandle->flashParams->scale.frequency)));
  MCI_SetSpeedReference_F(pHandle, FinalSpeedInHz);
  STC_SetSpeedRamp(pHandle->pSTC, pHandle->flashParams, delta_speed, (float_t)hDurationms);
}

void MCI_ExecSpeedHzRamp_F(MCI_Handle_t *pHandle, const float_t FinalSpeedHz, uint16_t hDurationms)
{
  const float_t limitedSpeedHz = MCI_LimitSpeedReferenceHz(pHandle, FinalSpeedHz);
  float_t delta_speed = fabsf(limitedSpeedHz - ((FIXP30_toF(pHandle->pSTC->speed_ref_ramped_pu) * pHandle->flashParams->scale.frequency)));
  MCI_SetSpeedReference_F(pHandle, limitedSpeedHz);
  STC_SetSpeedRamp(pHandle->pSTC, pHandle->flashParams, delta_speed, (float_t)hDurationms);
}

/** @brief returns the $I_d$ and $I_q$ current references set to the motor represented by @p pHandle in Amperes using the Q16 format. */
dq_fixp16_t MCI_GetCurrentReferences( MCI_Handle_t * pHandle )
{
    dq_fixp16_t ret_val;

    ret_val.D = FIXP16( FIXP30_toF( pHandle->pSTC->Idq_ref_pu.D ) * pHandle->flashParams->scale.current);
    ret_val.Q = FIXP16( FIXP30_toF( pHandle->pSTC->Idq_ref_pu.Q ) * pHandle->flashParams->scale.current);

    return ret_val;
}

/** @brief returns the $I_d$ and $I_q$ current references set to the motor represented by @p pHandle in Amperes using the float format. */
dq_float_t MCI_GetCurrentReferences_F( MCI_Handle_t * pHandle )
{
    dq_float_t ret_val;

    ret_val.D = FIXP30_toF( pHandle->pSTC->Idq_ref_pu.D ) * pHandle->flashParams->scale.current;
    ret_val.Q = FIXP30_toF( pHandle->pSTC->Idq_ref_pu.Q ) * pHandle->flashParams->scale.current;

    return ret_val;
}

/** @brief returns the $I_d$ and $I_q$ current references set to the motor represented by @p pHandle in "Per Unit". */
Currents_Idq_t MCI_GetCurrentReferences_PU( MCI_Handle_t * pHandle )
{
    return pHandle->pSTC->Idq_ref_pu;
}

/** @brief returns the last $I_d$ and $I_q$ currents measured on the motor represented by @p pHandle in Amperes using the Q16 format. */
dq_fixp16_t MCI_GetCurrent( MCI_Handle_t * pHandle )
{
    dq_fixp16_t ret_val;

    ret_val.D = FIXP16( FIXP30_toF( pHandle->pFOCVars->Idq_pu.D ) * pHandle->flashParams->scale.current);
    ret_val.Q = FIXP16( FIXP30_toF( pHandle->pFOCVars->Idq_pu.Q ) * pHandle->flashParams->scale.current);

    return ret_val;
}

/** @brief returns the last $I_d$ and $I_q$ currents measured on the motor represented by @p pHandle in Amperes using the float format. */
dq_float_t MCI_GetCurrent_F( MCI_Handle_t * pHandle )
{
    dq_float_t ret_val;

    ret_val.D = FIXP30_toF( pHandle->pFOCVars->Idq_pu.D ) * pHandle->flashParams->scale.current;
    ret_val.Q = FIXP30_toF( pHandle->pFOCVars->Idq_pu.Q ) * pHandle->flashParams->scale.current;

    return ret_val;
}

/** @brief returns the last $I_d$ and $I_q$ currents measured on the motor represented by @p pHandle in "Per Unit". */
Currents_Idq_t MCI_GetCurrent_PU( MCI_Handle_t * pHandle )
{
    return pHandle->pFOCVars->Idq_pu;
}

/** @brief Sets the phase voltage duty cycles for the motor represented by @p pHandle to @p DutyCycle. */
void MCI_SetDutyCycle_PU(  MCI_Handle_t * pHandle, Duty_Ddq_t DutyCycle )
{
    pHandle->pCurrCtrl->Ddq_ref_pu = DutyCycle;
}

/** @brief Returns the phase voltage duty cycles set for the motor represented by @p pHandle. */
Voltages_Udq_t MCI_GetDutyCycle_PU( const  MCI_Handle_t * pHandle )
{
    return pHandle->pCurrCtrl->Ddq_ref_pu;
}

/* Local helper functions */

static fixp24_t MCI_ConvertL_pu_fps_to_fixp24(const MCI_Handle_t* pHandle, const FIXP_scaled_t* pFps)
{
  return FIXP24(0);
}


/* Accessors for motor control */


/** @brief Returns the flux of the motor represented by @p pHandle in Weber using the Q24 format */
fixp24_t MCI_GetActiveFlux(const MCI_Handle_t* pHandle)
{
  return FIXP24(0);
}

/** @brief Returns the phase inductance of the motor represented by @p pHandle in Henry using the Q24 format */
fixp24_t MCI_GetActiveLs(const MCI_Handle_t* pHandle)
{
  return FIXP24(0);
}

/** @brief Returns the phase resistance of the motor represented by @p pHandle in Ohm using the Q20 format */
fixp20_t MCI_GetActiveRs(const MCI_Handle_t* pHandle)
{
  return FIXP20(0);
}

fixp20_t MCI_GetActiveRsTemp(const MCI_Handle_t* pHandle)
{
  return FIXP20(0);
}
fixp20_t MCI_GetActiveRsEst(const MCI_Handle_t* pHandle)
{
  return FIXP20(0);
}


/** @brief Returns the control mode of the motor represented by @p pHandle. */
uint8_t MCI_GetFocControlMode(const MCI_Handle_t* pHandle)
{
  return pHandle->pFOCVars->controlMode;
}

/** @brief Returns the $I_d$ current reference set to the motor represented by @p pHandle in Ampere using Q16 format. */
fixp16_t MCI_GetIdRef(const MCI_Handle_t* pHandle)
{
  return FIXP30_mpy(pHandle->pSTC->Idq_ref_pu.D, FIXP16(pHandle->flashParams->scale.current));
}

/** @brief Returns the $I_q$ current reference set to the motor represented by @p pHandle in Ampere using Q16 format. */
fixp16_t MCI_GetIqRef(const MCI_Handle_t* pHandle)
{
  return FIXP30_mpy(pHandle->pSTC->Idq_ref_pu.Q, FIXP16(pHandle->flashParams->scale.current));
}

/** @brief Returns the $I_q$ current reference set by the speed controler to the motor represented by @p pHandle in Ampere using Q16 format. */
fixp16_t MCI_GetIqRefSpeed(const MCI_Handle_t* pHandle)
{
  return FIXP30_mpy(pHandle->pSTC->Idq_ref_spd_pu.Q, FIXP16(pHandle->flashParams->scale.current));
}

/** @brief Returns the maximum allowed current set on the motor represented by @p pHandle in Ampere using Q16 format. */
fixp16_t MCI_GetMaxCurrent(const MCI_Handle_t* pHandle)
{
  /* Convert per-unit maximum to _fixp16 Ampere */
  return FIXP30_mpy(pHandle->pSTC->I_max_pu, FIXP16(pHandle->flashParams->scale.current));
}

/** @brief Returns the maximum modulation index on the motor represented by @p pHandle. */
fixp30_t MCI_GetMaxModulation(const MCI_Handle_t* pHandle)
{
  return pHandle->pCurrCtrl->maxModulation;
}

float_t MCI_GetPidCurrentKp(const MCI_Handle_t *pHandle)
{
  return PIDREGDQX_CURRENT_getKp_si(&pHandle->pCurrCtrl->pid_IdIqX_obj);
}

float_t MCI_GetPidCurrentWi(const MCI_Handle_t *pHandle)
{
  return PIDREGDQX_CURRENT_getWi_si(&pHandle->pCurrCtrl->pid_IdIqX_obj);
}

float_t MCI_GetPidSpeedKi(const MCI_Handle_t *pHandle)
{
  return PIDREG_SPEED_getKi_si(&pHandle->pSTC->PIDSpeed);
}

float_t MCI_GetPidSpeedKp(const MCI_Handle_t *pHandle)
{
  return PIDREG_SPEED_getKp_si(&pHandle->pSTC->PIDSpeed);
}

float_t MCI_GetPolePairs(const MCI_Handle_t *pHandle)
{
  return pHandle->pFOCVars->polePairs;
}

float_t MCI_GetProfilerFlux_Wb(const MCI_Handle_t *pHandle)
{
  return 0.0f;
}

float_t MCI_GetProfilerFluxEstFreq_Hz(const MCI_Handle_t* pHandle)
{
  return 0.0f;  
 /* PROFILER_DISABLE */
}

float_t MCI_GetProfilerLd_H(const MCI_Handle_t *pHandle)
{
  return 0.0f;
}

float_t MCI_GetProfilerPowerMinGoal_W(const MCI_Handle_t *pHandle)
{
  return 0.0f;
}

float_t MCI_GetProfilerPowerMaxGoal_W(const MCI_Handle_t *pHandle)
{
  return 0.0f;
}

float_t MCI_GetProfilerRs_DC(const MCI_Handle_t *pHandle)
{
  return 0.0f;
}

float_t MCI_GetProfilerRs_AC(const MCI_Handle_t *pHandle)
{
  return 0.0f;
}

uint8_t MCI_GetProfilerState(const MCI_Handle_t* pHandle)
{
  return 0;
}

float_t MCI_GetProfilerInertia(const MCI_Handle_t* pHandle)
{
  return 0.0f;
}

float_t MCI_GetProfilerQuadraticFriction(const MCI_Handle_t* pHandle)
{
  return 0.0f;  
}

float_t MCI_GetProfilerWetFriction(const MCI_Handle_t* pHandle)
{
  return 0.0f;
}

float_t MCI_GetProfilerDryFriction(const MCI_Handle_t* pHandle)
{
  return 0.0f;
}

fixp24_t MCI_GetRatedFlux(const MCI_Handle_t* pHandle)
{
  return pHandle->pFOCVars->Flux_Rated_VpHz;
}

fixp24_t MCI_GetRatedLs(const MCI_Handle_t* pHandle)
{
  return MCI_ConvertL_pu_fps_to_fixp24(pHandle, &pHandle->pFOCVars->Ls_Rated_pu_fps);
}

fixp20_t MCI_GetRatedRs(const MCI_Handle_t* pHandle)
{
  return pHandle->pFOCVars->Rs_Rated_Ohm;
}

float MCI_GetSpeedRamp_F( const MCI_Handle_t * pHandle )
{
    float pu_hz_per_isr = FIXP30_toF(pHandle->pSTC->speed_ramp_pu_per_isr);
    float hz_per_isr = pu_hz_per_isr * pHandle->flashParams->scale.frequency;
    float hz_elec_per_sec = hz_per_isr * pHandle->pSTC->PIDSpeed.pid_freq_hz;

    return hz_elec_per_sec;
}

fixp16_t MCI_GetSpeedRamp(  const MCI_Handle_t * pHandle )
{
    return FIXP16( MCI_GetSpeedRamp_F( pHandle ) );
}

// PU and electrical
fixp30_t MCI_GetSpeedRamp_PU( const MCI_Handle_t * pHandle )
{
    return ( pHandle->pSTC->speed_ramp_pu_per_isr );
}

float MCI_GetTorqueRamp_F( const MCI_Handle_t * pHandle )
{
    float pu_Amp_per_isr = FIXP30_toF(pHandle->pSTC->torque_ramp_pu_per_isr);
    float Amp_per_isr = pu_Amp_per_isr * pHandle->flashParams->scale.current;
    float Amp_elec_per_sec = Amp_per_isr * pHandle->pSTC->PIDSpeed.pid_freq_hz;
    return Amp_elec_per_sec;
}

fixp16_t MCI_GetTorqueRamp(  const MCI_Handle_t * pHandle )
{
    return FIXP16( MCI_GetSpeedRamp_F( pHandle ) );
}

fixp30_t MCI_GetTorqueRamp_PU( const MCI_Handle_t * pHandle )
{
    return ( pHandle->pSTC->speed_ramp_pu_per_isr );
}

/** 
  * @brief Sets the electrical rotation speed of the target motor (Per Unit version).
  *
  * If the motor's state machine is in the #RUN state, the electrical speed of the
  * motor is set to @p Speed, otherwise the function does nothing.
  *
  *  The new Speed is reached with the acceleration set thanks to the MCI_SetSpeedRamp(),
  * MCI_SetSpeedRamp_F() or MCI_SetSpeedRamp_PU() functions. If no acceleration was set, 
  * the default one, set in the application's parameters is used.
  *
  * The sign of the @p Speed parameter indicates the direction of the rotation.
  *
  * @sa MCI_SetSpeedReference_F, MCI_SetSpeedReference
  *
  * @param pHandle handle on the targer motor
  * @param  Speed Electrical rotor speed reference. Expressed in "Per Unit".
  */
void MCI_SetSpeedReference_PU( const MCI_Handle_t* pHandle, const fixp30_t Speed )
{
    const float_t speedHz = FIXP30_toF(Speed) * pHandle->flashParams->scale.frequency;
    const float_t limitedSpeedHz = MCI_LimitSpeedReferenceHz(pHandle, speedHz);
    pHandle->pSTC->speed_ref_pu = FIXP30(limitedSpeedHz / pHandle->flashParams->scale.frequency);
    pHandle->pSTC->speed_ref_active_pu = pHandle->pSTC->speed_ref_pu;
}

/** 
  * @brief Sets the electrical rotation speed of the target motor (floating point version).
  *
  * If the motor's state machine is in the #RUN state, the electrical speed of the
  * motor is set to @p Speed, otherwise the function does nothing.
  *
  *  The new Speed is reached with the acceleration set thanks to the MCI_SetSpeedRamp(),
  * MCI_SetSpeedRamp_F() or MCI_SetSpeedRamp_PU() functions. If no acceleration was set, 
  * the default one, set in the application's parameters is used.
  *
  * The sign of the @p Speed parameter indicates the direction of the rotation.
  *
  * @sa MCI_SetSpeedReference, MCI_SetSpeedReference_PU
  *
  * @param pHandle handle on the targer motor
  * @param  Speed Electrical rotor speed reference. Expressed in Hz.
  */
void MCI_SetSpeedReference_F( const MCI_Handle_t* pHandle, const float Speed )
{
    const float_t limitedSpeedHz = MCI_LimitSpeedReferenceHz(pHandle, Speed);
    pHandle->pSTC->speed_ref_pu = FIXP30( limitedSpeedHz / pHandle->flashParams->scale.frequency );
    pHandle->pSTC->speed_ref_active_pu = pHandle->pSTC->speed_ref_pu;
}

/** 
  * @brief Sets the electrical rotation speed of the target motor.
  *
  * If the motor's state machine is in the #RUN state, the electrical speed of the
  * motor is set to @p Speed, otherwise the function does nothing.
  *
  *  The new Speed is reached with the acceleration set thanks to the MCI_SetSpeedRamp(),
  * MCI_SetSpeedRamp_F() or MCI_SetSpeedRamp_PU() functions. If no acceleration was set, 
  * the default one, set in the application's parameters is used.
  *
  * The sign of the @p Speed parameter indicates the direction of the rotation.
  *
  * @sa MCI_SetSpeedReference_F, MCI_SetSpeedReference_PU
  *
  * @param pHandle handle on the targer motor
  * @param  Speed Electrical rotor speed reference. Expressed in Hzn, using the Q16 format.
  */
void MCI_SetSpeedReference( const MCI_Handle_t* pHandle, const fixp16_t Speed )
{
    MCI_SetSpeedReference_F( pHandle, FIXP16_toF(Speed) );
}

/**
  * @brief  It returns the motor direction imposed by the last command
  *         (MCI_ExecSpeedRamp, MCI_ExecTorqueRamp or MCI_SetCurrentReferences).
  * @param  pHandle Pointer on the component instance to work on.
  * @retval uint8_t It returns 1 (+) or 0 (-) according the sign of speed_ref_pu,
  *         Idq_ref_pu.Q.
  */
uint8_t MCI_GetImposedMotorDirection(MCI_Handle_t *pHandle) 
{
  uint8_t retVal = 1;

#ifdef NULL_PTR_CHECK_MC_INT
  if (MC_NULL == pHandle)
  {
    /* Nothing to do */
  }
  else
  {
#endif
    switch (pHandle->pFOCVars->controlMode)
    {
      case MCM_SPEED_MODE:
      {
        if (pHandle->pSTC->speed_ref_pu < 0)
        {
          retVal = 0;
        }
        else
        {
          /* Nothing to do */
        }
        break;
      }

      case MCM_TORQUE_MODE:
      {
        if (pHandle->pSTC->Idq_ref_pu.Q < 0)
        {
          retVal = 0;
        }
        else
        {
          /* Nothing to do */
        }
        break;
      }
      default:
        break;
    }
#ifdef NULL_PTR_CHECK_MC_INT
  }
#endif
  return (retVal);
}


// Per Unit and Electrical
fixp30_t MCI_GetSpeedReference_PU( const MCI_Handle_t* pHandle )
{
    return pHandle->pSTC->speed_ref_pu;
}

float MCI_GetSpeedReference_F( const MCI_Handle_t* pHandle )
{
    return FIXP30_toF(pHandle->pSTC->speed_ref_pu) * pHandle->flashParams->scale.frequency;
}

fixp16_t MCI_GetSpeedReference( const MCI_Handle_t* pHandle )
{
    return FIXP16( MCI_GetSpeedReference_F( pHandle ) );
}

// PU and electrical
fixp30_t MCI_GetAvrgSpeed_PU( MCI_Handle_t * pHandle )
{
  return pHandle->mainSensor->ElSpeedLP;
}

float MCI_GetAvrgSpeed_F( MCI_Handle_t * pHandle )
{
  fixp30_t speed =  pHandle->mainSensor->ElSpeedLP;
  return FIXP30_toF(speed) * pHandle->flashParams->scale.frequency;  
}

fixp16_t MCI_GetAvrgSpeed( MCI_Handle_t * pHandle )
{
    return FIXP16( MCI_GetAvrgSpeed_F( pHandle ) );
}

float MCI_GetEmfMagnitude_F( MCI_Handle_t * pHandle )
{
  return 0.0;
}

// PU
fixp30_t MCI_GetEmfMagnitude_PU( MCI_Handle_t * pHandle )
{
  return 0;
}

void MCI_SetFlagFreezeTrackAngle( MCI_Handle_t * pHandle, bool value )
{
}

// PU and per pole
void MCI_SetTorqueReference_PU( const MCI_Handle_t *pHandle, fixp30_t Torque )
{
    pHandle->pSTC->Idq_ref_pu.Q = Torque;
}

//
void MCI_SetTorqueReference_F( const MCI_Handle_t *pHandle, float Torque )
{
    float iqref = Torque * pHandle->pFOCVars->Kt;  /* Kt in Ampere/Nm */
    pHandle->pSTC->Idq_ref_pu.Q = FIXP30(iqref / pHandle->flashParams->scale.current);
}

void MCI_SetTorqueReference( const MCI_Handle_t *pHandle, fixp16_t Torque )
{
    MCI_SetTorqueReference_F( pHandle, FIXP16_toF( Torque ) );
}

// PU & per pole
fixp30_t MCI_GetTorqueReference_PU( const MCI_Handle_t *pHandle )
{
    return ( pHandle->pSTC->Idq_ref_pu.Q );
}

float MCI_GetTorqueReference_F( const MCI_Handle_t *pHandle )
{
    return 0.0;
}

fixp16_t MCI_GetTorqueReference( const MCI_Handle_t *pHandle )
{
    return FIXP16( MCI_GetTorqueReference_F( pHandle ) );
}

fixp16_t MCI_GetTorque_Nm(const MCI_Handle_t *pHandle)
{
    return 0;
}

float MCI_GetTorque_Nm_F( const MCI_Handle_t *pHandle )
{
    return 0.0;
}

// PU and per pole
fixp30_t MCI_GetTorque_PU( const MCI_Handle_t *pHandle )
{
    return 0;
}

void MCI_SetActiveLs(MCI_Handle_t* pHandle, const fixp24_t ls_henry)
{
}

void MCI_SetActiveRs(MCI_Handle_t* pHandle, const fixp20_t rs_ohm)
{
}

void MCI_SetIdRef(MCI_Handle_t* pHandle, const fixp16_t id_ref_A)
{
  /* Set user's D-current reference */

  /* Convert from _fixp16 A to fixp30_t _pu_A */
  fixp30_t Id_ref_pu = FIXP16_mpy(id_ref_A, FIXP30(1.0f / pHandle->flashParams->scale.current));
  fixp30_t I_max_pu = pHandle->pSTC->I_max_pu;
  Id_ref_pu = FIXP_sat(Id_ref_pu, I_max_pu, -I_max_pu);
  pHandle->pSTC->Idq_ref_pu.D = Id_ref_pu;
}

void MCI_SetIqRef(MCI_Handle_t* pHandle, const fixp16_t iq_ref_A)
{
  /* Set user's Q-current reference */

  /* Convert from _fixp16 A to fixp30_t _pu_A */
  fixp30_t Iq_ref_pu = FIXP16_mpy(iq_ref_A, FIXP30(1.0f / pHandle->flashParams->scale.current));
  fixp30_t I_max_pu = pHandle->pSTC->I_max_pu;
  Iq_ref_pu = FIXP_sat(Iq_ref_pu, I_max_pu, -I_max_pu);
  pHandle->pSTC->Idq_ref_pu.Q = Iq_ref_pu;
}

void MCI_SetMaxCurrent(MCI_Handle_t* pHandle, const fixp16_t I_max_A)
{
  fixp16_t I_max_fixp16;
  /* Limit the current to the allowable global maximum */
  {
    I_max_fixp16 = FIXP_sat(I_max_A, FIXP16(NOMINAL_CURRENT_A_M1), FIXP16(0.0f));
  }
 
  /* Convert to per unit */
  pHandle->pSTC->I_max_pu = FIXP16_mpy(I_max_fixp16, FIXP30(1.0f / pHandle->flashParams->scale.current));
  /* Q24 cannot represent reciprocals >=128 (e.g. a 1 A limit / 128 A scale).
   * This legacy diagnostic reciprocal is not used by the current limiter. */
  const float inverse = (I_max_fixp16 > 0) ?
      1.0f / FIXP30_toF(pHandle->pSTC->I_max_pu) : 0.0f;
  pHandle->pSTC->OneOverMaxIq_pu = FIXP24((inverse > 127.0f) ? 127.0f : inverse);
  PIDREG_SPEED_setOutputLimits(&pHandle->pSTC->PIDSpeed,
      pHandle->pSTC->I_max_pu, -pHandle->pSTC->I_max_pu);

}

fixp24_t MCI_GetOneOverMaxIq(MCI_Handle_t* pHandle)
{
  return (pHandle->pSTC->OneOverMaxIq_pu);
}


void MCI_SetMaxModulation(MCI_Handle_t* pHandle, const fixp30_t maxModulation)
{
  /* 1.15f = (a bit less than) maximum duty using space vector modulation, 2/sqrt(3) */

  fixp30_t ModulationLimit = FIXP30(pHandle->flashParams->board.maxModulationIndex);

  if (pHandle->pPWM->modulationMode == FOC_MODULATIONMODE_Sine)
  {
    ModulationLimit = FIXP30(0.999f);
  }

  fixp30_t DutyLimit = FIXP_sat(maxModulation, ModulationLimit, FIXP30(0.0f));
  pHandle->pCurrCtrl->maxModulation = DutyLimit;

  /* set current regulator limits */
  float_t DutyLimit_f = FIXP30_toF(DutyLimit);
  PIDREGDQX_CURRENT_setOutputLimitsD(&pHandle->pCurrCtrl->pid_IdIqX_obj, FIXP30(DutyLimit_f*0.95f), FIXP30(-DutyLimit_f*0.95f));
  PIDREGDQX_CURRENT_setOutputLimitsQ(&pHandle->pCurrCtrl->pid_IdIqX_obj, FIXP30(DutyLimit_f), FIXP30(-DutyLimit_f));
  PIDREGDQX_CURRENT_setMaxModulation_squared(&pHandle->pCurrCtrl->pid_IdIqX_obj, DutyLimit_f);
}

void MCI_SetPidCurrentKp(MCI_Handle_t *pHandle, const float_t kp_si)
{
  PIDREGDQX_CURRENT_setKp_si(&pHandle->pCurrCtrl->pid_IdIqX_obj, kp_si);
}

void MCI_SetPidCurrentWi(MCI_Handle_t *pHandle, const float_t wi_si)
{
  PIDREGDQX_CURRENT_setWi_si(&pHandle->pCurrCtrl->pid_IdIqX_obj, wi_si);
}

void MCI_SetPidSpeedKi(MCI_Handle_t *pHandle, const float_t ki_si)
{
  PIDREG_SPEED_setKi_si(&pHandle->pSTC->PIDSpeed, ki_si);
}

void MCI_SetPidSpeedKp(MCI_Handle_t *pHandle, const float_t kp_si)
{
  PIDREG_SPEED_setKp_si(&pHandle->pSTC->PIDSpeed, kp_si);
}

void MCI_SetPolePairs(MCI_Handle_t *pHandle, const float_t pp)
{
  /* Gearbox on motor may result in non-integer polepair count being convenient */
  pHandle->pFOCVars->polePairs = pp;
}

void MCI_SetProfilerCommand(MCI_Handle_t* pHandle, const uint8_t command)
{
}

void MCI_SetProfilerFluxEstFreq_Hz(MCI_Handle_t* pHandle, const float_t fluxEstFreq_Hz)
{
}

void MCI_SetProfilerPowerMinGoal_W(MCI_Handle_t* pHandle, const float_t powerGoal_W)
{
}

void MCI_SetProfilerPowerMaxGoal_W(MCI_Handle_t* pHandle, const float_t powerGoal_W)
{
}

void MCI_SetProfilerStateIdle(MCI_Handle_t* pHandle)
{
}

void MCI_SetRatedFlux(MCI_Handle_t* pHandle, const fixp24_t flux_VpHz)
{
}

void MCI_SetRatedLs(MCI_Handle_t* pHandle, const fixp24_t ls_henry)
{
}

void MCI_SetRatedRs(MCI_Handle_t* pHandle, const fixp20_t rs_ohm)
{
}

void MCI_SetSpeedRamp_F( MCI_Handle_t* pHandle, const float RampHzPerSec )
{
    float hz_per_isr = RampHzPerSec / pHandle->pSTC->PIDSpeed.pid_freq_hz;
    float pu_hz_per_isr = hz_per_isr / pHandle->flashParams->scale.frequency;

    pHandle->pSTC->speed_ramp_pu_per_isr = FIXP30(pu_hz_per_isr);
}

void MCI_SetSpeedRamp(MCI_Handle_t* pHandle, const fixp16_t RampHzPerSec )
{
    /* fixp16_t gives a range of 2^15 => 32768 Hz/s,
     * and a resolution of 2^-16 =~ 0.0000152 Hz/sec */

    MCI_SetSpeedRamp_F( pHandle, FIXP16_toF(RampHzPerSec) );
}

/// PU and electrical
void MCI_SetSpeedRamp_PU( MCI_Handle_t* pHandle, const fixp30_t Acceleration_pu )
{
    pHandle->pSTC->speed_ramp_pu_per_isr = Acceleration_pu;
}

void MCI_SetTorqueRamp_F( MCI_Handle_t* pHandle, const float RampAmpPerSec )
{
    float Amp_per_isr = RampAmpPerSec / pHandle->pSTC->PIDSpeed.pid_freq_hz;
    float pu_Amp_per_isr = Amp_per_isr / pHandle->flashParams->scale.current;

    pHandle->pSTC->torque_ramp_pu_per_isr = FIXP30(pu_Amp_per_isr);
}

void MCI_SetTorqueRamp(MCI_Handle_t* pHandle, const fixp16_t RampAmpPerSec )
{
    /* fixp16_t gives a range of 2^15 => 32768 Hz/s,
     * and a resolution of 2^-16 =~ 0.0000152 Hz/sec */

    MCI_SetTorqueRamp_F( pHandle, FIXP16_toF(RampAmpPerSec) );
}

void MCI_SetTorqueRamp_PU( MCI_Handle_t* pHandle, const fixp30_t Acceleration_pu )
{
    pHandle->pSTC->torque_ramp_pu_per_isr = Acceleration_pu;
}

bool MCI_StopRamp(MCI_Handle_t* pHandle)
{
  bool retval = true;

  switch (MCI_GetControlMode(pHandle))
  {
    case MCM_SPEED_MODE:
      pHandle->pSTC->speed_ref_active_pu = pHandle->pSTC->speed_ref_ramped_pu;
      pHandle->pSTC->speed_ref_pu = pHandle->pSTC->speed_ref_ramped_pu;
      break;

    case MCM_TORQUE_MODE:
      pHandle->pSTC->Iq_ref_active_pu = pHandle->pSTC->Iq_ref_ramped_pu;      
      pHandle->pSTC->Idq_ref_pu.Q = pHandle->pSTC->Iq_ref_ramped_pu;
      break;

    default:
      retval = false;
      break;
  }
  return retval;
}

void MCI_SetMaxAcceleration(MCI_Handle_t* pHandle, fixp16_t Acceleration)
{
  float acc;
  
  acc = FIXP16_toF(Acceleration);
  MCI_SetMaxAcceleration_F(pHandle, acc);
}


void MCI_SetMaxAcceleration_F(MCI_Handle_t* pHandle, float Acceleration)
{
  float acc;
  
  acc = Acceleration/pHandle->flashParams->scale.frequency;
  MCI_SetMaxAcceleration_PU(pHandle, FIXP30(acc));
}

void MCI_SetMaxAcceleration_PU(MCI_Handle_t* pHandle, fixp30_t Acceleration)
{
  float acc = FIXP30_toF(Acceleration)/pHandle->pSTC->PIDSpeed.pid_freq_hz;
  pHandle->pSTC->max_accel_pu_per_isr = FIXP30(acc);
}

fixp16_t MCI_GetMaxAcceleration(MCI_Handle_t* pHandle)
{
  float acc;

  acc = MCI_GetMaxAcceleration_F(pHandle);
  return FIXP16(acc);
}

float  MCI_GetMaxAcceleration_F(MCI_Handle_t* pHandle)
{
  float acc;

  acc = FIXP30_toF(MCI_GetMaxAcceleration_PU(pHandle))*pHandle->flashParams->scale.frequency;
  return acc;
}

fixp30_t MCI_GetMaxAcceleration_PU(MCI_Handle_t* pHandle)
{
  float acc;

  acc = FIXP30_toF(pHandle->pSTC->max_accel_pu_per_isr)*pHandle->pSTC->PIDSpeed.pid_freq_hz;
  return FIXP30(acc);
}

void MCI_SetCurrentPIDByRsLs(MCI_Handle_t* pHandle, const float_t rs, const float_t ls)
{
  /* 旧接口恢复按 RS00 标称 Rs/Ls 计算的默认电流环增益。 */
  (void)rs;
  (void)ls;
  const float kp_idq = CURRENT_PI_KP_SDK_M1;
  const float wi_idq = CURRENT_PI_WI_PER_S_M1;

  pHandle->pCurrCtrl->pid_IdIqX_obj.Kp = kp_idq;
  PIDREGDQX_CURRENT_setKp_si(&pHandle->pCurrCtrl->pid_IdIqX_obj, kp_idq);
  PIDREGDQX_CURRENT_setWi_si(&pHandle->pCurrCtrl->pid_IdIqX_obj, wi_idq);
}

PolarizationState_t MCI_GetOffsetsCalibrationState( MCI_Handle_t* pHandle )
{
  return (pHandle->pFOCVars->PolarizationState);
}

MC_RetStatus_t MCI_GetCalibratedOffsetsMotor(MCI_Handle_t* pHandle, PolarizationOffsets_t * PolarizationOffsets)
{
  uint32_t RetVal = MC_NO_POLARIZATION_OFFSETS_ERROR;

  if ( MCI_GetOffsetsCalibrationState(pHandle) ==  COMPLETED ) {
    //PWMC_GetOffsets(pHandle->pPWM, PolarizationOffsets); 
    RetVal = MC_SUCCESS;
  }

  return(RetVal);
}

bool MCI_SetCalibratedOffsetsMotor( MCI_Handle_t* pHandle, PolarizationOffsets_t * PolarizationOffsets)
{
  bool RetVal = false;

  if ( IDLE == pHandle->State)
  {
      //PWMC_SetOffsets(pHandle->pPWM, PolarizationOffsets); 
      pHandle->pFOCVars->PolarizationState = COMPLETED;
      RetVal = true;
  }

    return(RetVal);
}




/**
  * @brief  It re-initializes Iqdref variables with their default values.
  * @param  pHandle Pointer on the component instance to work on.
  */
__weak void MCI_Clear_Iqdref(MCI_Handle_t *pHandle)
{
  pHandle->pSTC->Idq_ref_pu.D = 0;
  pHandle->pSTC->Idq_ref_pu.Q = 0;
}




/**
  * @}
  */

/**
  * @}
  */

/************************ (C) COPYRIGHT 2026 STMicroelectronics *****END OF FILE****/
