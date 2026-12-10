/**
  ******************************************************************************
  * @file    hw_protection.h
  * @author  Motor Control SDK Team, ST Microelectronics
  * @brief   This file contains all definitions and functions prototypes for the
  *          hardware protection component of the Motor Control SDK.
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
  * @ingroup HWprotection
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef HWPROTECTION_H
#define HWPROTECTION_H

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */


/* Includes ------------------------------------------------------------------*/
#include "mc_type.h"

#define NONE    ((uint8_t)(0x00))
#define EXT_MODE  ((uint8_t)(0x01))
#define INT_MODE  ((uint8_t)(0x02))

/**
  * @brief  HWprotection component parameters definition
  */
typedef const struct
{  
  COMP_TypeDef *CompSelection;  /* Internal comparator used for Phase protection */
  DAC_TypeDef   *DAC_Selection; /*!< DAC used for Phase protection. */
  uint32_t DAC_Channel;         /*!< DAC channel used for Phase current protection. */
  uint16_t DAC_Threshold;       /* Value of analog reference expressed
                                    as 16bit unsigned integer.
                                    Ex. 0 = 0V ; 65536 = VDD_DAC */
  /* Internal COMP settings ----------------------------------------------------- */
  uint8_t       CompInvInput_MODE;   /* COMPx inverting input mode. It must be either
                                        equal to EXT_MODE or INT_MODE. */  
}HW_Protection_Params_t;

/* Configures COMP peripheral for hardware protection */
void HW_ProtectionConfig(HW_Protection_Params_t *pParams);

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* HWPROTECTION_H */

/************************ (C) COPYRIGHT 2026 STMicroelectronics *****END OF FILE****/