

/**
  ******************************************************************************
  * file           : mx_motorcontrol.h
  * brief          : Header for mx_motorcontrol.c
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
  *  ******************************************************************************
  *
  * @ingroup MCInterface
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef MX_MOTORCONTROL_H
#define MX_MOTORCONTROL_H
#include "mc_config.h"
#include "parameters_conversion.h"
#include "mx_def.h"
#include "mc_api_foc.h"


#ifdef __cplusplus
 extern "C" {
#endif /* __cplusplus */

/** @addtogroup MCSDK
  * @{
  */

/** @addtogroup MCInterface
  * @{
  */

/* Initializes the Motor Control Subsystem */
system_status_t post_system_init_hook(void);
/**
  * @}
  */

/**
  * @}
  */
#ifdef __cplusplus
}
#endif /* __cpluplus */

#endif /* MX_MOTORCONTROL_H */