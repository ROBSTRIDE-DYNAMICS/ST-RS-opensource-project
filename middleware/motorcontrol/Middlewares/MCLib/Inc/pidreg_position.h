/********************************************************************************
  * @file    pidreg_position.h
  * @author  Motor Control SDK Team, ST Microelectronics
  * @brief   This file contains all definitions and functions prototypes for the
  *          PID position regulator of the Motor Control SDK.
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under Ultimate Liberty license
  * SLA0044, the "License"; You may not use this file except in compliance with
  * the License. You may obtain a copy of the License at:
  *                             www.st.com/SLA0044
  *
  ******************************************************************************
  * @ingroup PIDRegPosition
  */

#ifndef _PIDREG_POSITION_H_
#define _PIDREG_POSITION_H_

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

/* Includes ------------------------------------------------------------------*/
#include "fixpmath.h"

/** @addtogroup FOC_LLAPI
  * @{
  */

/** @addtogroup PIDRegPosition
  * @{
  */

/**
  * @brief  PID position regulator handler definition
  * @details This regulator compares target position with estimated position
  *          and generates speed reference to minimize the position error.
  *          Used as outer loop in cascaded position control architecture.
  */
typedef struct _PIDREG_POSITION_s_
{
  /* configuration */
  FIXP_scaled_t  Kp_fps;              /*!< @brief Kp gain expressed in fps (position to speed conversion) */
  FIXP_scaled_t  Ki_fps;              /*!< @brief Ki gain expressed in fps (integral action) */
  FIXP_scaled_t  Kd_fps;              /*!< @brief Kd gain expressed in fps (derivative action for damping) */
  fixp24_t       dither;              /*!< @brief dithering variable */
  float          frequency_scale;     /*!< @brief frequency scaling factor */
  float          position_scale;      /*!< @brief position scaling factor in radians */
  float          pid_freq_hz;         /*!< @brief Frequency at which the PID is called */

  /* limits */
  fixp30_t       MaxSpeedRef;         /*!< @brief upper position-to-speed limit in Hz_pu (max speed output) */
  fixp30_t       MinSpeedRef;         /*!< @brief lower position-to-speed limit in Hz_pu (min speed output) */
  fixp24_t       MaxUi;               /*!< @brief upper PID integrator limit in Hz_pu */
  fixp24_t       MinUi;               /*!< @brief lower PID integrator limit in Hz_pu */

  /* process */
  fixp30_t       PositionError;       /*!< @brief Current position error (target - estimated) in radians */
  fixp24_t       Up;                  /*!< @brief proportional result */
  fixp24_t       Ui;                  /*!< @brief integral result */
  fixp24_t       Ud;                  /*!< @brief derivative result */
  fixp30_t       SpeedRef;            /*!< @brief Output speed reference in Hz_pu */
  bool           clipped;             /*!< @brief clipping status flag */
  bool           saturated;           /*!< @brief saturation status flag */
} PIDREG_POSITION_s;

/**
  * @brief  Initializes the PID position regulator
  * @param  pHandle Pointer to position regulator handler
  * @param  frequency_scale Frequency scaling factor
  * @param  position_scale Position scaling factor
  * @param  pid_freq_hz PID execution frequency in Hz
  */
void PIDREG_POSITION_init(
    PIDREG_POSITION_s* pHandle,
    const float frequency_scale,
    const float position_scale,
    const float pid_freq_hz
);

/**
  * @brief  Executes position regulation using per-unit FIXP30 position inputs
  * @details Preferred fixed-point runtime API. Both inputs are mechanical positions
  *          normalized to the configured position window and expressed in FIXP30 per-unit.
  * @param  pHandle Pointer to position regulator handler
  * @param  targetPosition_pu Target mechanical position in FIXP30 per-unit
  * @param  estimatedPosition_pu Estimated mechanical position in FIXP30 per-unit
  * @return Speed reference in per-unit (Hz_pu) to be applied to speed regulator
  */
fixp30_t PIDREG_POSITION_run(
    PIDREG_POSITION_s* pHandle,
    const fixp30_t targetPosition_pu,
    const fixp30_t estimatedPosition_pu
);

/**
  * @brief  Gets the current position error
  * @param  pHandle Pointer to position regulator handler
  * @return Position error in radians
  */
float PIDREG_POSITION_getError(PIDREG_POSITION_s* pHandle);

/**
  * @brief  Gets the Kp gain (position to speed proportional gain)
  * @param  pHandle Pointer to position regulator handler
  * @return Kp gain in SI units (Hz/rad)
  */
float PIDREG_POSITION_getKp_si(PIDREG_POSITION_s* pHandle);

/**
  * @brief  Sets the Kp gain (position to speed proportional gain)
  * @param  pHandle Pointer to position regulator handler
  * @param  Kp_si Kp gain in SI units (Hz/rad)
  */
void PIDREG_POSITION_setKp_si(PIDREG_POSITION_s* pHandle, const float Kp_si);

/**
  * @brief  Gets the Ki gain (position to speed integral gain)
  * @param  pHandle Pointer to position regulator handler
  * @return Ki gain in SI units (Hz/(rad*s))
  */
float PIDREG_POSITION_getKi_si(PIDREG_POSITION_s* pHandle);

/**
  * @brief  Sets the Ki gain (position to speed integral gain)
  * @param  pHandle Pointer to position regulator handler
  * @param  Ki_si Ki gain in SI units (Hz/(rad*s))
  */
void PIDREG_POSITION_setKi_si(PIDREG_POSITION_s* pHandle, const float Ki_si);

/**
  * @brief  Gets the Kd gain (position to speed derivative gain for damping)
  * @param  pHandle Pointer to position regulator handler
  * @return Kd gain in SI units (Hz*s/rad)
  */
float PIDREG_POSITION_getKd_si(PIDREG_POSITION_s* pHandle);

/**
  * @brief  Sets the Kd gain (position to speed derivative gain for damping)
  * @param  pHandle Pointer to position regulator handler
  * @param  Kd_si Kd gain in SI units (Hz*s/rad)
  */
void PIDREG_POSITION_setKd_si(PIDREG_POSITION_s* pHandle, const float Kd_si);

/**
  * @brief  Sets the output limits (max/min speed reference)
  * @param  pHandle Pointer to position regulator handler
  * @param  max_pu Maximum speed reference in per-unit
  * @param  min_pu Minimum speed reference in per-unit
  */
void PIDREG_POSITION_setOutputLimits(
    PIDREG_POSITION_s* pHandle,
    const fixp30_t max_pu,
    const fixp30_t min_pu
);

/**
  * @brief  Gets the maximum output limit (max speed reference)
  * @param  pHandle Pointer to position regulator handler
  * @return Maximum speed reference in per-unit
  */
fixp30_t PIDREG_POSITION_getOutputLimitMax(PIDREG_POSITION_s* pHandle);

/**
  * @brief  Gets the minimum output limit (min speed reference)
  * @param  pHandle Pointer to position regulator handler
  * @return Minimum speed reference in per-unit
  */
fixp30_t PIDREG_POSITION_getOutputLimitMin(PIDREG_POSITION_s* pHandle);

/**
  * @brief  Sets the integral output limits (anti-windup)
  * @param  pHandle Pointer to position regulator handler
  * @param  max_pu Maximum integral output in per-unit
  * @param  min_pu Minimum integral output in per-unit
  */
void PIDREG_POSITION_setIntegralOutputLimits(
    PIDREG_POSITION_s* pHandle,
    const fixp24_t max_pu,
    const fixp24_t min_pu
);

/**
  * @brief  Resets the integral action (used for mode switching or error recovery)
  * @param  pHandle Pointer to position regulator handler
  */
void PIDREG_POSITION_resetIntegral(PIDREG_POSITION_s* pHandle);

/**
  * @brief  Gets the current speed reference generated by the position regulator
  * @param  pHandle Pointer to position regulator handler
  * @return Speed reference in Hz
  */
float PIDREG_POSITION_getSpeedRef(PIDREG_POSITION_s* pHandle);

/**
  * @}
  */

/**
  * @}
  */

#ifdef __cplusplus
}
#endif /* __cpluplus */

#endif /* _PIDREG_POSITION_H_ */
