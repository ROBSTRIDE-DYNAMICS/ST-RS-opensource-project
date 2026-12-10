/**
  ******************************************************************************
  * @file    trajectory_ctrl.h
  * @author  Motor Control SDK Team, ST Microelectronics
  * @brief   This file provides all definitions and functions prototypes for the
  *          the Position Control component of the Motor Control SDK.
  *
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under Ultimate Liberty license
  * SLA0044, the "License"; You may not use this file except in compliance with
  * the License. You may obtain a copy of the License at:
  *                             www.st.com/SLA0044
  *
  ******************************************************************************
  * @ingroup PositionControl
  */

/* Define to prevent recursive inclusion -------------------------------------*/

#ifndef TRAJCTRL_H
#define TRAJCTRL_H

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

/* Includes ------------------------------------------------------------------*/
#include "mc_type.h"
#include "speed_torq_ctrl.h"
#include "enc_align_ctrl.h"
#include "pidreg_position.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

#define Z_ALIGNMENT_DURATION  2.0f                     /* 2 seconds */
#define Z_ALIGNMENT_NB_ROTATION (2.0f * M_PI)       /* 1 turn in 2 seconds allowed to find the "Z" signal  */

/** @addtogroup FOC_LLAPI
  * @{
  */

/** @addtogroup PositionControl
  * @{
  */

typedef enum
{
  TC_READY_FOR_COMMAND  = 0,
  TC_MOVEMENT_ON_GOING = 1,
  TC_TARGET_POSITION_REACHED = 2,
  TC_FOLLOWING_ON_GOING = 3
} PosCtrlStatus_t;

typedef enum
{
  TC_AWAITING_FOR_ALIGNMENT = 0,
  TC_ZERO_ALIGNMENT_START = 1,
  TC_ALIGNMENT_COMPLETED = 2,
  TC_ABSOLUTE_ALIGNMENT_NOT_SUPPORTED = 3,   /* Encoder sensor without "Z" output signal */
  TC_ABSOLUTE_ALIGNMENT_SUPPORTED = 4,
  TC_ALIGNMENT_ERROR = 5,
} AlignStatus_t;

  /**
  * @brief Handle of a Position Control component
  */
typedef struct
{
  float PositionScale;                 /**< @brief FIXP30 per-unit scale in turns. Must satisfy FREQUENCY_SCALE/(2π×PolePairs)
                                                   (velocity constraint only). No position range limit is enforced;
                                                   float Theta/Omega/Acceleration accumulate without bound and
                                                   Theta_pu is re-derived by wrapping, consistent with the encoder path. */
  float PolePairs;                     /**< @brief Number of polepairs */
  float SamplingTime;                  /**< @brief Base sampling time used by trajectory generation
                                                   (speed-loop tick; movement regulation runs on this tick) */
  float omegaToSpeedScale;             /**< @brief Conversion factor to convert Omega_pu to electrical speed pu */
  float elSpeedToMecPosScale;          /**< @brief Conversion from electrical speed pu to mechanical position accumulator increment */
  AlignStatus_t AlignmentCfg;          /**< @brief Indicates that zero index is supported for absolute alignment */

  /* Command and trajectory parameters */
    float PositionOriginOffset_rad;    /**< @brief Origin offset [rad]. Subtracted from all
                                                   incoming position commands in MCI_ExecPositionCommand to implement window-offset rebase
                                                   for absolute ranges beyond position limits. Default: 0.0f. */
  float MovementDuration;              /**< @brief Total duration of the programmed movement */
  float StartingAngle;                 /**< @brief Current mechanical position */
  float FinalAngle;                    /**< @brief Target mechanical position including start position */
  float AngleStep;                     /**< @brief Target mechanical position */
  float SubStep[6];                    /**< @brief Sub step interval time of acceleration and deceleration phases */
  float SubStepDuration;               /**< @brief Sub step time duration of sequence : acceleration / cruise /
                                                   deceleration */
  float ElapseTime;                    /**< @brief Elapse time during trajectory movement execution */

  float Jerk;                          /**< @brief Angular jerk, rate of change of the angular acceleration with respect
                                                   to time */
  float CruiseSpeed;                   /**< @brief Angular velocity during the time interval after acceleration and
                                                   before deceleration */
  float Acceleration;                  /**< @brief Angular acceleration in rad/s^2 */
  fixp30_t Jerk_pu;                    /**< @brief Angular jerk in per-unit internal format */
  fixp30_t CruiseSpeed_pu;             /**< @brief Cruise angular speed in per-unit internal format */
  fixp30_t Acceleration_pu;            /**< @brief Angular acceleration in per-unit internal format */
  float Omega;                         /**< @brief Estimated angular speed in rad/s */
  float OmegaPrev;                     /**< @brief Previous estimated angular speed of frame (N-1) */
  float Theta;                         /**< @brief Current angular position */
  float ThetaPrev;                     /**< @brief Angular position of frame (N-1) */
  fixp30_t Omega_pu;                   /**< @brief Runtime speed integrator state in per-unit */
  fixp30_t Theta_pu;                   /**< @brief Runtime position integrator state in per-unit */

  /* Follow-mode timing */
  uint8_t ReceivedTh;                  /**< @brief At startup of follow mode, need to receive two angles to compute the
                                                   speed and acceleration */
  uint32_t TcTick;                     /**< @brief Tick counter in follow mode */
  int16_t MecAngleOffset;              /**< @brief Store rotor mechanical angle offset */

  float EstimatedElecPositionAcc;      /**< @brief Electrical position accumulator */
  PosCtrlStatus_t PositionCtrlStatus;  /**< @brief Trajectory execution status */
  AlignStatus_t AlignmentStatus;       /**< @brief Alignment procedure status */

  /* Control flags */
  bool PositionControlRegulation;      /**< @brief Flag to activate the position control regulation */
  bool EncoderAbsoluteAligned;         /**< @brief Flag to indicate that absolute zero alignment is done */
  
  bool EnablePositionRegulator;        /**< @brief Enable/disable cascaded position regulator (outer loop PID) */
  bool EnableTrajectoryGeneration;     /**< @brief Enable/disable trapezoidal trajectory generation */
  uint16_t PositionRegulationDivider;  /**< @brief Run position regulator every N medium-frequency ticks */
  uint16_t PositionRegulationTick;     /**< @brief Position regulator decimation counter */

  /* Component handles */
  ENCODER_Handle_t *pENC;              /**< @brief Pointer on handler of the current instance of the encoder component */
  STC_Handle_t *pSTC;                  /**< @brief Speed and torque controller object used by the Position Regulator */
  PIDREG_POSITION_s *pPosReg;          /**< @brief Position regulator (outer cascaded loop) for accurate position control */
  
} PosCtrl_Handle_t;

/* Exported functions ------------------------------------------------------- */

/* Initializes Trajectory Control component handler */
void TC_Init(PosCtrl_Handle_t *pHandle, PIDREG_POSITION_s *pPosReg, STC_Handle_t *pSTC, ENCODER_Handle_t *pENC);

/* Configures the trapezoidal speed trajectory */
bool TC_MoveCommand(PosCtrl_Handle_t *pHandle, float startingAngle, float angleStep, float movementDuration);

/* Follows an angular position command */
void TC_FollowCommand(PosCtrl_Handle_t *pHandle, float Angle);

/* Proceeds on the position control loop */
void TC_PositionRegulation(PosCtrl_Handle_t *pHandle);

/* Executes the programmed trajectory movement */
void TC_MoveExecution(PosCtrl_Handle_t *pHandle);

/* Handles the alignment phase at starting before any position commands */
void TC_EncAlignmentCommand(PosCtrl_Handle_t *pHandle);

/* Triggers encoder alignment (absolute or relative) on POSITION_MODE entry */
void TC_TriggerEncoderAlignment(PosCtrl_Handle_t *pHandle);

/* Sets the absolute zero mechanical position */
void TC_EncoderReset(PosCtrl_Handle_t *pHandle);

/* Returns the current rotor mechanical angle, expressed in radiant */
float TC_GetCurrentPosition(PosCtrl_Handle_t *pHandle);

/* Returns the current estimated mechanical angular position, expressed in radiant */
float TC_GetCtrlPositionAngle(PosCtrl_Handle_t *pHandle);

/* Returns the target rotor mechanical angle, expressed in radiant */
float TC_GetTargetPosition(PosCtrl_Handle_t *pHandle);

/* Returns the duration used to execute the movement, expressed in seconds */
float TC_GetMoveDuration(PosCtrl_Handle_t *pHandle);

/* Returns the status of the position control execution */
PosCtrlStatus_t TC_GetControlPositionStatus(PosCtrl_Handle_t *pHandle);

/* Returns the status after the rotor alignment phase */
AlignStatus_t TC_GetAlignmentStatus(PosCtrl_Handle_t *pHandle);

/* Sets the current estimated mechanical angular position */
void TC_SetCtrlPositionAngle(PosCtrl_Handle_t *pHandle, float fCurrentPosition);

/* Increments Tick counter used in follow mode */
void TC_IncTick(PosCtrl_Handle_t *pHandle);

/* Position Regulator Control Functions (Cascaded Loop) */

/* Enables/disables the cascaded position regulator (outer loop PID) */
void TC_EnablePositionRegulator(PosCtrl_Handle_t *pHandle, bool enable);

/* Sets the position regulator proportional gain (bandwidth control) */
void TC_SetPositionRegulatorKp(PosCtrl_Handle_t *pHandle, float Kp_si);

/* Sets the position regulator integral gain */
void TC_SetPositionRegulatorKi(PosCtrl_Handle_t *pHandle, float Ki_si);

/* Sets the position regulator derivative gain (damping) */
void TC_SetPositionRegulatorKd(PosCtrl_Handle_t *pHandle, float Kd_si);

/* Sets the application origin offset used to rebase the firmware position window */
void TC_SetPositionOriginOffset(PosCtrl_Handle_t *pHandle, float offsetRad);

/* Returns the current application origin offset in radians */
float TC_GetPositionOriginOffset(const PosCtrl_Handle_t *pHandle);

/* Gets the current position error from the regulator */
float TC_GetPositionError(PosCtrl_Handle_t *pHandle);

/* Enables/disables trajectory generation (can be used with position regulator alone) */
void TC_EnableTrajectoryGeneration(PosCtrl_Handle_t *pHandle, bool enable);

/**
  * @}
  */

/**
  * @}
  */

#ifdef __cplusplus
}
#endif /* __cpluplus */

#endif /* TRAJCTRL_H */

/************************ (C) COPYRIGHT 2025 STMicroelectronics *****END OF FILE****/
