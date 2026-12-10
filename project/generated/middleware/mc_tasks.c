
/**
  ******************************************************************************
  * @file    mc_tasks.c
  * @author  Motor Control SDK Team, ST Microelectronics
  * @brief   This file implements tasks definition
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
  */

/* Includes ------------------------------------------------------------------*/
//cstat -MISRAC2012-Rule-21.1
#include "main.h"
//cstat +MISRAC2012-Rule-21.1 
#include "mc_type.h"
#include "mc_math.h"
#include "mx_motorcontrol.h"
#include "regular_conversion_manager.h"
#include "mc_config.h"
#include "digital_output.h"
#include "mc_tasks.h"
#include "parameters_conversion.h"
#include "mc_app_fct.h"

#include "mc_interface_foc.h"

/* Private define ------------------------------------------------------------*/
/* Un-Comment this macro define in order to activate the smooth
   braking action on over voltage */

#define VBUS_TEMP_ERR_MASK_M1             (MC_OVER_VOLT | MC_UNDER_VOLT | MC_OVER_TEMP)
/* Private variables----------------------------------------------------------*/
static uint16_t hMFTaskCounter_M1 = 0; //cstat !MISRAC2012-Rule-8.9_a
static volatile uint16_t hBootCapDelayCounter_M1 = ((uint16_t)0);
static volatile uint16_t hStopPermanencyCounter_M1 = ((uint16_t)0);
static volatile uint8_t bMCBootCompleted = ((uint8_t)0);


/* Private functions ---------------------------------------------------------*/
MCI_Handle_t *GetMCI(uint8_t bMotor);
void TSK_MediumFrequencyTask_M1(void);
void TSK_SafetyTask_M1(void);


/** @addtogroup COMMON_MC
  * @{
  */

/** @addtogroup DynamicLoops Dynamic loops
  * 
  * @brief Motor Control subsystem configuration and operation routines.  
  *
  * @{
  */

/** @addtogroup MCTasks Motor Control Tasks
  * 
  * @brief Motor Control subsystem configuration and operation routines.  
  *
  * @{
  */


/**
  * @brief  It initializes the whole MC core according to user defined
  *         parameters.
  * @param  pMCIList pointer to the vector of MCInterface objects that will be
  *         created and initialized. The vector must have length equal to the
  *         number of motor drives.
  */
__weak void MCboot(void)
{


  bMCBootCompleted = (uint8_t)0;

  /*************************************************/
  /*        FOC initialization          */
  /*************************************************/
  FOC_Init();

  /**********************************************************/
  /*   Bus voltage sensor component initialization motor M1 */
  /**********************************************************/
    
  (void)RCM_RegisterRegConv(&VbusRegConv_M1);
  RVBS_Init(&BusVoltageSensor_M1);


  /*******************************************************/
  /*   Temperature measurement component initialization  */
  /*******************************************************/
    
  (void)RCM_RegisterRegConv(&TempRegConv_M1);
  (void)RCM_RegisterRegConv(&MotorTempRegConv_M1);

  R00_InitBoardTemperature();




  /* Applicative hook in MCBoot() */
  MC_APP_BootHook();


  /**************************************/
  /*    Start timers synchronously      */
  /**************************************/
  FOC_Start();



  bMCBootCompleted = 1U;
}

/**
 * @brief Runs all the Tasks of the Motor Control cockpit
 *
 * This function is to be called periodically at least at the Medium Frequency task
 * rate (It is typically called on the Systick interrupt). Exact invokation rate is 
 * the Speed regulator execution rate set in the Motor Contorl Workbench.
 *
 * The following tasks are executed in this order:
 *
 * - Medium Frequency Tasks of each motors.
 * - Safety Task.
 * - Power Factor Correction Task (if enabled).
 * - User Interface task.
 */
__weak void MC_RunMotorControlTasks(void)
{
  if (0U == bMCBootCompleted)
  {
    /* Nothing to do. */
  }
  else
  {
    /* ** Medium Frequency Tasks ** */
    if(hMFTaskCounter_M1 > 0u)
    {
      hMFTaskCounter_M1--;
    }
    else
    {
      TSK_MediumFrequencyTask_M1();

  /* Applicative hook at end of Medium Frequency for Motor 1 */
      MC_APP_PostMediumFrequencyHook_M1();

      hMFTaskCounter_M1 = (uint16_t)MF_TASK_OCCURENCE_TICKS_M1;
  }

    if(hBootCapDelayCounter_M1 > 0U)
    {
      hBootCapDelayCounter_M1--;
    }
    else
    {
      /* Nothing to do. */
    }

    if(hStopPermanencyCounter_M1 > 0U)
    {
      hStopPermanencyCounter_M1--;
    }
    else
    {
      /* Nothing to do. */
    }


    /* Safety task is run after Medium Frequency task so that
     * it can overcome actions they initiated if needed */
    TSK_SafetyTask();

  
}
}

/**
  * @brief  It set a counter intended to be used for counting the delay required
  *         for drivers boot capacitors charging of motor 1.
  * @param  hTickCount number of ticks to be counted.
  * @retval void
  */
__weak void TSK_SetChargeBootCapDelay_M1(uint16_t hTickCount)
{
   hBootCapDelayCounter_M1 = hTickCount;
}


/**
  * @brief  Use this function to know whether the time required to charge boot
  *         capacitors of motor 1 has elapsed.
  * @param  none
  * @retval bool true if time has elapsed, false otherwise.
  */
__weak bool TSK_ChargeBootCapDelayHasElapsed_M1(void)
{
  bool retVal = false;
  if (((uint16_t)0) == hBootCapDelayCounter_M1)
  {
    retVal = true;
  }
  return (retVal);
}

/**
  * @brief  It set a counter intended to be used for counting the permanency
  *         time in STOP state of motor 1.
  * @param  hTickCount number of ticks to be counted.
  * @retval void
  */
__weak void TSK_SetStopPermanencyTime_M1(uint16_t hTickCount)
{
  hStopPermanencyCounter_M1 = hTickCount;
}

/**
  * @brief  Use this function to know whether the permanency time in STOP state
  *         of motor 1 has elapsed.
  * @param  none
  * @retval bool true if time is elapsed, false otherwise.
  */
__weak bool TSK_StopPermanencyTimeHasElapsed_M1(void)
{
  bool retVal = false;
  if (((uint16_t)0) == hStopPermanencyCounter_M1)
  {
    retVal = true;
  }
  return (retVal);
}

#if defined (CCMRAM)
#if defined (__ICCARM__)
#pragma location = ".ccmram"
#elif defined (__CC_ARM) || defined(__GNUC__)
__attribute__((section (".ccmram")))
#endif
#endif
/**
  * @brief  Executes the Motor Control duties that require a high frequency rate and a precise timing.
  *
  *  This is mainly the FOC current control loop. It is executed depending on the state of the Motor Control 
  * subsystem (see the state machine(s)).
  *
  * @retval Number of the  motor instance which FOC loop was executed.
  */

__weak uint8_t TSK_HighFrequencyTask(uint8_t bMotorNbr)
{

    FOC_HighFrequencyTask(bMotorNbr);








  return (bMotorNbr);
}
/**
  * @brief  Executes safety checks (e.g. bus voltage and temperature) for all drive instances. 
  *
  * Faults flags are updated here.
  */
__weak void TSK_SafetyTask(void)
{
  if (1U == bMCBootCompleted)
  {
    TSK_SafetyTask_M1();
  }
  else
  {
    /* Nothing to do. */
  }
}

/**
  * @brief  Safety task implementation if  MC.M1_ON_OVER_VOLTAGE == TURN_OFF_PWM.
  * @param  bMotor Motor reference number defined
  *         \link Motors_reference_number here \endlink.
  */
__weak void TSK_SafetyTask_M1(void)
{
  uint16_t CodeReturn = MC_NO_ERROR;
  /* Check for fault if FW protection is activated. It returns MC_OVER_TEMP or MC_NO_ERROR */
     uint16_t rawValueTemp;
    
  rawValueTemp = RCM_GetRegularConv(&TempRegConv_M1);
  CodeReturn |= VBUS_TEMP_ERR_MASK_M1 & NTC_CalcAvTemp(&TempSensor_M1, rawValueTemp);
  uint16_t rawValueVoltage;
    
  rawValueVoltage = RCM_GetRegularConv(&VbusRegConv_M1);
  CodeReturn |= VBUS_TEMP_ERR_MASK_M1 & RVBS_CalcAvVbus(&BusVoltageSensor_M1, rawValueVoltage);

CodeReturn |= PWMC_IsFaultOccurred(&PWM_Handle_M1._Super);

  MCI_FaultProcessing(&Mci[0], CodeReturn, ~CodeReturn); /* Process faults */



  if (MCI_GetFaultState(&Mci[M1]) != (uint32_t)MC_NO_FAULTS)
{
    /* Reset Encoder state */
    EAC_SetRestartState(&EncAlignCtrl_M1, false);


PWMC_SwitchOffPWM(&PWM_Handle_M1._Super);
  
FOC_Clear(M1);


}
  else
  {
    /* No errors */
}


}
 

/**
  * @brief  Puts the Motor Control subsystem in in safety conditions on a Hard Fault
  *
  *  This function is to be executed when a general hardware failure has been detected  
  * by the microcontroller and is used to put the system in safety condition.
  */
__weak void TSK_HardwareFaultTask(void)
{
  FOC_Clear(M1);

  MCI_FaultProcessing(&Mci[M1], MC_SW_ERROR, 0);
  

}





 /**
  * @brief  Locks GPIO pins used for Motor Control to prevent accidental reconfiguration.
  */
__weak void mc_lock_pins (void)
{
  /* Safety-critical PWM and protection pins must not be reconfigured while
     the power stage is operating. */
  LL_GPIO_LockPin(GPIOB, FAULT_BKIN_PIN);
  LL_GPIO_LockPin(GPIOA, PWM_UH_PIN);
  LL_GPIO_LockPin(GPIOA, PWM_VH_PIN);
  LL_GPIO_LockPin(GPIOA, PWM_WH_PIN);
  LL_GPIO_LockPin(GPIOB, PWM_UL_PIN);
  LL_GPIO_LockPin(GPIOB, PWM_VL_PIN);
  LL_GPIO_LockPin(GPIOB, PWM_WL_PIN);

  LL_GPIO_LockPin(GPIOA, CURR_U_PIN);
  LL_GPIO_LockPin(GPIOA, CURR_V_PIN);
  LL_GPIO_LockPin(GPIOA, CURR_W_PIN);
  LL_GPIO_LockPin(GPIOA, VBUS_SENSE_PIN);
  LL_GPIO_LockPin(GPIOA, BOARD_TEMP_PIN);
  LL_GPIO_LockPin(GPIOA, MOTOR_TEMP_PIN);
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
/******************* (C) COPYRIGHT 2026 STMicroelectronics *****END OF FILE****/
