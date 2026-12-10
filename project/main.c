/**
  ******************************************************************************
  * file           : main.c
  * brief          : Main program body
  *                  Calls target system initialization then loop in main.
  ******************************************************************************
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "board_config.h"
#include "board_pins.h"
#include "plugins/easymotor_can.h"
#include "plugins/r00_ttl_diag.h"
#include "Encoder/encoder_alignment_flash.h"
#include "Encoder/r00_encoders.h"

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
/* Private macro -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
/* Private functions prototype -----------------------------------------------*/

/**
  * brief:  The application entry point.
  * retval: none but we specify int to comply with C99 standard
  */
int main(void)
{
  /** System Init: this code placed in targets folder initializes your system.
    * It calls the initialization (and sets the initial configuration) of the peripherals.
    * You can use STM32CubeMX to generate and call this code or not in this project.
    * It also contains the HAL initialization and the initial clock configuration.
    */
  if (mx_system_init() != SYSTEM_OK)
  {
    return (-1);
  }
  else
  {
    /*
      * You can start your application code here
      */
    encoder_alignment_flash_init();
    if (!EasyMotorCan_Init())
    {
      return (-1);
    }
    HAL_GPIO_WritePin(CAN_SILENT_PORT, CAN_SILENT_PIN, HAL_GPIO_PIN_RESET);
    R00_Encoders_Init();
    if (BOARD_TTL_DIAG_ENABLED)
    {
      R00_TtlDiag_Init();
    }
    while (1)
    {
      encoder_alignment_flash_poll();
      EasyMotorCan_Poll();
      R00_Encoders_Poll();
      if (BOARD_TTL_DIAG_ENABLED)
      {
        R00_TtlDiag_Poll();
      }
    }
  }
} /* end main */

