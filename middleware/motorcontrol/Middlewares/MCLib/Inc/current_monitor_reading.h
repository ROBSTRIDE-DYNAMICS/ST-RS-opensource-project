/**
  ******************************************************************************
  * @file    current_monitor_reading.h
  * @author  Motor Control SDK Team, ST Microelectronics
  * @brief   This file contains all definitions and functions prototypes for the
  *          Sensorless Bemf acquisition with ADC component of the Motor Control SDK.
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
  * @ingroup CurrentMonitoringReading
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef CURRENT_MONITOR_READING_H
#define CURRENT_MONITOR_READING_H

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

/* Includes ------------------------------------------------------------------*/
#include "mc_type.h"

/** @addtogroup MCSDK
  * @{
  */

/** @addtogroup SixStep
  * @{
  */

/** @addtogroup SIXSTEP_MCLLAPI
  *
  * @{
  */

/** @addtogroup CurrentMonitoringReading
  * @{
  */

/**
  * @brief CurrMonitor_t contains all the parameters required to execute a current conversion
  *
  */
typedef struct
{
  ADC_TypeDef *regADC;
  uint8_t     channel;
  uint8_t     trigger;
  uint32_t    samplingTime;
  uint32_t    currentConvFactor;
  uint16_t    currentMa;
  uint8_t     hLowPassFilterBW;
  uint16_t    hAvCurr_d;
  uint32_t    samplingPointConvFact;
  uint16_t    samplingDistance2Edge;
} CurrMonitor_t;
 
/* Exported functions --------------------------------------------------------*/

/* Non blocking function to start the conversion of the current during PWM on-time*/
void CMR_ExecCurrentSense(CurrMonitor_t *currMon);
 
/* Non blocking function used to read back already started current conversion */
void CMR_ReadCurrentMonitor(CurrMonitor_t *currMon);
 
/**
  * @brief  Get the current monitor value.
  * @param  currMon: handler of the instance of the current monitor data structure
  * @retval uint16_t current value in mA.
  */
static inline uint16_t CMR_GetCurrentMonitor(CurrMonitor_t *currMon)
{
#ifdef NULL_PTR_CHECK_CUR_MON
  return ((MC_NULL == pHandle) ? 0U : currMon->hAvCurr_d);
#else
  return (currMon->hAvCurr_d);
#endif
}
 
/**
  * @brief  Get the number of points for current monitor average.
  * @param  currMon: handler of the instance of the current monitor data structure
  * @retval uint16_t # points.
  */
static inline uint16_t CMR_GetCurrentMonitorAvg(CurrMonitor_t *currMon)
{
#ifdef NULL_PTR_CHECK_CUR_MON
  return ((MC_NULL == pHandle) ? 0U : (uint16_t) currMon->hLowPassFilterBW);
#else
  return ((uint16_t)currMon->hLowPassFilterBW);
#endif
}
 
/**
  * @brief  Get the delay to PWM edge od the current monitor sampling point.
  * @param  currMon: handler of the instance of the current monitor data structure
  * @retval uint16_t value in ns.
  */
static inline uint16_t CMR_GetCurrentMonitorDist2Edge(CurrMonitor_t *currMon)
{
#ifdef NULL_PTR_CHECK_CUR_MON
  return ((MC_NULL == pHandle) ? 0U : currMon->samplingDistance2Edge);
#else
  return (currMon->samplingDistance2Edge);
#endif
}
 
/**
  * @brief  Set the number of points for current monitor average.
  * @param  currMon: handler of the instance of the current monitor data structure
  * @param  uint8_t: new value to set
  * @retval void.
  */
static inline void CMR_SetCurrentMonitorAvg(CurrMonitor_t *currMon, uint8_t value)
{
#ifdef NULL_PTR_CHECK_CUR_MON
  if (MC_NULL == pHandle)
  {
    /* Nothing to do */
  }
  else
  {
#endif
    currMon->hLowPassFilterBW = value;
#ifdef NULL_PTR_CHECK_CUR_MON
  }
#endif
}

/**
  * @brief  Set the delay to PWM edge od the current monitor sampling point.
  * @param  currMon: handler of the instance of the current monitor data structure
  * @retval void.
  */
static inline void CMR_SetCurrentMonitorDist2Edge(CurrMonitor_t *currMon, uint16_t value)
{
#ifdef NULL_PTR_CHECK_CUR_MON
  if (MC_NULL == pHandle)
  {
    /* Nothing to do */
  }
  else
  {
#endif
    currMon->samplingDistance2Edge = value;
#ifdef NULL_PTR_CHECK_CUR_MON
  }
#endif
}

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

#endif /* CURRENT_MONITOR_READING_H */

/******************* (C) COPYRIGHT 2026 STMicroelectronics *****END OF FILE****/

