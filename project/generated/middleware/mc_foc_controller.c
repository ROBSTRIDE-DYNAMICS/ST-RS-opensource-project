/**
  ******************************************************************************
  * @file    mc_foc_controller.c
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
#include "mc_interface_foc.h"
#include "digital_output.h"
#include "pwm_curr_fdbk.h"
#include "open_loop.h"
#include "mc_tasks.h"
#include "parameters_conversion.h"
#include "hw_protection.h"
#include "mc_parameters_foc.h"
#include "mc_app_fct.h"
#include "../../Encoder/encoder_feedback.h"
#include "../../Encoder/r00_encoders.h"
#include "../../Encoder/encoder_alignment.h"
#include "../../Encoder/encoder_alignment_flash.h"

/** @addtogroup MCCockpitFOC 
  * @{
  */

/** @addtogroup FOCController FOC controller

  * @{
  */


/* Private define ------------------------------------------------------------*/

/* Private variables----------------------------------------------------------*/

static volatile uint16_t hBootCapDelayCounter_M1 = ((uint16_t)0);
static volatile uint16_t hStopPermanencyCounter_M1 = ((uint16_t)0);
#define CHARGE_BOOT_CAP_TICKS_M1 (((uint16_t)SYS_TICK_FREQUENCY * (uint16_t)10) / 1000U)
#define CHARGE_BOOT_CAP_DUTY_CYCLES_M1 (uint32_t)(0 * ((uint32_t)PWM_PERIOD_CYCLES_M1 / 2U))

/* STDRIVE101 can assert nFAULT while leaving standby. Break1 is masked during
 * output verification and the subsequent 10 ms charge interval, then restored
 * before calibration, alignment or normal PWM operation. */
static bool STDRIVE101_WakeInProgress_M1 = false;
static bool STDRIVE101_ChargeOutputObserved_M1 = false;
/** @brief 速度模式启动等待中频重建速度的次数；运行期失效由高频立即关PWM。 */
static uint16_t speedFeedbackWaitTicks_M1;

/** @brief 速度模式开PWM前检查有效反馈；最多等待5ms重建采样对，失败锁存反馈故障。
 * @note 仅中频RUN模式入口调用；等待期间保持PWM关闭并使模式分支下一拍重试。
 */
static bool FOC_SpeedFeedbackStartReady_M1(void)
{
  if (R00_RotorSpeedReady())
  {
    speedFeedbackWaitTicks_M1=0U;
    return true;
  }
  FOCVars[M1].ctrlFlag.SpeedControlEnabled=false;
  FOCVars[M1].controlMode_prev=MCM_OBSERVING_MODE;
  PWMC_SwitchOffPWM(&PWM_Handle_M1._Super);
  if (++speedFeedbackWaitTicks_M1 >= (SPEED_LOOP_FREQUENCY_HZ_M1 * 5U + 999U) / 1000U)
  {
    /* 不把无效速度的数值0当作静止；重新启动仍须正常故障确认。 */
    Mci[M1].DirectCommand=MCI_NO_COMMAND;
    MCI_FaultProcessing(&Mci[M1], MC_SPEED_FDBK, 0);
  }
  return false;
}

/* Private functions ---------------------------------------------------------*/
MCI_Handle_t *GetMCI(uint8_t bMotor);

void TSK_PulsesRsDC_M1(FLASH_Params_t const *flashParams);
void TSK_MF_StopProcessing_M1(void);
void TSK_MediumFrequencyTask_M1(void);
static void FOC_CurrController_M1(void);
static fixp30_t AngleCompensation_run(fixp30_t angleCompensation, fixp30_t angle);
static void MC_init(uint8_t bMotor, float voltageFilterPole, FLASH_Params_t const *flashParams);
static void STDRIVE101_BeginWake_M1(void);
static bool STDRIVE101_VerifyChargeOutputs_M1(void);
static bool STDRIVE101_EndWake_M1(void);
static void STDRIVE101_AbortWake_M1(void);

static void STDRIVE101_BeginWake_M1(void)
{
  /* Start a fresh capture. Keep this explicit because the object is volatile. */
  gDrive101Diag.eventSequence = 0U;
  gDrive101Diag.wakeStartCycles = DWT->CYCCNT;
  gDrive101Diag.wakeEndCycles = 0U;
  gDrive101Diag.wakeElapsedCycles = 0U;
  gDrive101Diag.wakeEndNfaultHigh = 0U;
  gDrive101Diag.breakCount = 0U;
  gDrive101Diag.breakSequence = 0U;
  gDrive101Diag.breakCycles = 0U;
  gDrive101Diag.breakTimSr = 0U;
  gDrive101Diag.breakTimCnt = 0U;
  gDrive101Diag.breakGpioIdr = 0U;
  gDrive101Diag.breakMcState = 0U;
  gDrive101Diag.durationCount = 0U;
  gDrive101Diag.durationSequence = 0U;
  gDrive101Diag.durationCycles = 0U;
  gDrive101Diag.durationTimSr = 0U;
  gDrive101Diag.durationTimCnt = 0U;
  gDrive101Diag.durationFocCycles = 0U;
  gDrive101Diag.durationMcState = 0U;

  /* Outputs are still off here. Ignore only the expected wake-up nFAULT pulse. */
  LL_TIM_DisableIT_BRK(TIM1);
  LL_TIM_DisableBRK(TIM1);
  LL_TIM_ClearFlag_BRK(TIM1);
  STDRIVE101_ChargeOutputObserved_M1 = false;
  STDRIVE101_WakeInProgress_M1 = true;
}

static bool STDRIVE101_VerifyChargeOutputs_M1(void)
{
  const uint32_t lowSideChannels = LL_TIM_CHANNEL_CH1N |
                                   LL_TIM_CHANNEL_CH2N |
                                   LL_TIM_CHANNEL_CH3N;

  /* The 10 ms interval starts only after the timer and all three low-side
     pins are observed active. Check again on every medium-frequency tick. */
  if ((LL_TIM_IsEnabledCounter(TIM1) == 0U) ||
      (LL_TIM_IsEnabledAllOutputs(TIM1) == 0U) ||
      ((TIM1->CCER & lowSideChannels) != lowSideChannels) ||
      (TIM1->CCR1 != 0U) || (TIM1->CCR2 != 0U) || (TIM1->CCR3 != 0U) ||
      (LL_GPIO_IsInputPinSet(GPIOB, PWM_UL_PIN) == 0U) ||
      (LL_GPIO_IsInputPinSet(GPIOB, PWM_VL_PIN) == 0U) ||
      (LL_GPIO_IsInputPinSet(GPIOB, PWM_WL_PIN) == 0U) ||
      (LL_GPIO_IsInputPinSet(GPIOA, PWM_UH_PIN) != 0U) ||
      (LL_GPIO_IsInputPinSet(GPIOA, PWM_VH_PIN) != 0U) ||
      (LL_GPIO_IsInputPinSet(GPIOA, PWM_WH_PIN) != 0U))
  {
    STDRIVE101_AbortWake_M1();
    (void)PWMC_DP_Handler(&PWM_Handle_M1._Super);
    return false;
  }

  if (false == STDRIVE101_ChargeOutputObserved_M1)
  {
    TSK_SetChargeBootCapDelay_M1(CHARGE_BOOT_CAP_TICKS_M1);
    STDRIVE101_ChargeOutputObserved_M1 = true;
  }
  return true;
}

static bool STDRIVE101_EndWake_M1(void)
{
  bool nFaultHigh = true;

  if (true == STDRIVE101_WakeInProgress_M1)
  {
    /* Keep the low-side bootstrap pattern active. An all-low gap longer than
       tSTBY would put STDRIVE101 back in standby and cause a second wake pulse. */
    nFaultHigh = (LL_GPIO_IsInputPinSet(GPIOB, FAULT_BKIN_PIN) != 0U);
    const uint32_t wakeStartCycles = gDrive101Diag.wakeStartCycles;
    const uint32_t wakeEndCycles = DWT->CYCCNT;
    gDrive101Diag.wakeEndCycles = wakeEndCycles;
    gDrive101Diag.wakeElapsedCycles = wakeEndCycles - wakeStartCycles;
    gDrive101Diag.wakeEndNfaultHigh = nFaultHigh ? 1U : 0U;
    LL_TIM_ClearFlag_BRK(TIM1);
    LL_TIM_EnableBRK(TIM1);
    LL_TIM_EnableIT_BRK(TIM1);
    STDRIVE101_WakeInProgress_M1 = false;
    STDRIVE101_ChargeOutputObserved_M1 = false;

    if (false == nFaultHigh)
    {
      /* A fault still present after 10 ms is not a wake pulse. Keep PWM off
       * and report it through the normal MC_DP_FAULT path. */
      (void)PWMC_DP_Handler(&PWM_Handle_M1._Super);
    }
  }

  return (nFaultHigh);
}

static void STDRIVE101_AbortWake_M1(void)
{
  if (true == STDRIVE101_WakeInProgress_M1)
  {
    PWMC_SwitchOffPWM(&PWM_Handle_M1._Super);
    LL_TIM_ClearFlag_BRK(TIM1);
    LL_TIM_EnableBRK(TIM1);
    LL_TIM_EnableIT_BRK(TIM1);
    STDRIVE101_WakeInProgress_M1 = false;
    STDRIVE101_ChargeOutputObserved_M1 = false;
  }
}

  

/**
  * @brief  It initializes the whole MC core according to user defined
  *         parameters.
  */
__weak void FOC_Init(void)
{
  fixp30_t speed;


  /**********************************************************/
  /*    PWM and pahse sensing component initialization      */
  /**********************************************************/
  pwmcHandle[M1] = &PWM_Handle_M1._Super;
  PWMC_Init_M1(&PWM_Handle_M1, &flashGlobalParams.flashParams_M1.scale);
  Mci[M1].pPWM = &PWM_Handle_M1._Super;

  /******************************************************/
  /*   Main speed sensor component initialization       */
  /******************************************************/
ENC_Init(&ENCODER_M1, &flashGlobalParams.flashParams_M1);
  Mci[M1].mainSensor = &ENCODER_M1._Super;

  OL_Init(&OL_Handle_M1, &flashGlobalParams.flashParams_M1);

  /******************************************************/
  /*   Main encoder alignment component initialization  */
  /******************************************************/
  EAC_Init(&EncAlignCtrl_M1,&ENCODER_M1);
/*******************************************************/
  /*    speed and torque controller initialization       */
  /*******************************************************/  
  STC_Init(&STC_M1, &flashGlobalParams.flashParams_M1);
  Mci[M1].pSTC = &STC_M1;


  /*******************************************************/
  /*   Current controller initialization                 */
  /*******************************************************/  
  MC_currentControllerInit(&CurrCtrl_M1,  &flashGlobalParams.flashParams_M1);
  Mci[M1].pCurrCtrl = &CurrCtrl_M1;





  Mci[M1].pFOCVars = &FOCVars[M1];

  /* Perform additional initialization */
  /* set default speed reference */
  speed = FIXP30(((float_t)POLE_PAIR_NUM_M1*(float_t)DEFAULT_TARGET_SPEED_RPM_M1/(float_t)60) / flashGlobalParams.flashParams_M1.scale.frequency);

  MCI_SetSpeedReference_PU(&Mci[M1], speed);
  /* set default Iq reference */
  MCI_SetIqRef(&Mci[M1], FIXP16(DEFAULT_TORQUE_COMPONENT_A_M1));
  /* set default Id reference */
  MCI_SetIdRef(&Mci[M1], FIXP16(DEFAULT_FLUX_COMPONENT_A_M1));

  /* Initialize Initial Charge Boot Cap status */
  FOCVars[M1].ctrlFlag.flagStartWithChargeBootCap = false;

  MC_init(M1, VOLTAGE_FILTER_POLE_RPS_M1, &flashGlobalParams.flashParams_M1);
  FOCVars[M1].controlMode = DEFAULT_CONTROL_MODE_M1;
  FOCVars[M1].controlMode_prev = MCM_OBSERVING_MODE;
  FOCVars[M1].ctrlFlag.closedLoopAngleEnabled = true;
  FOC_Clear(M1);

}


     
/**
 * @brief Performs stop process and update the state machine.This function 
 *        shall be called only during medium frequency task.
 */
void TSK_MF_StopProcessing_M1( void)
{
  encoder_alignment_abort();
  STDRIVE101_AbortWake_M1();
   FOCVars[M1].ctrlFlag.closedLoopAngleEnabled = true;
  FOC_Clear(M1);

  TSK_SetStopPermanencyTime_M1(STOPPERMANENCY_TICKS_M1);
  Mci[M1].State = STOP;

  return;
}

/**
  * @brief Executes medium frequency periodic Motor Control tasks
  *
  * This function performs some of the control duties on Motor according to the 
  * present state of its state machine. In particular, duties requiring a periodic 
  * execution at a medium frequency rate (such as the speed controller for instance) 
  * are executed here.
  */
__weak void TSK_MediumFrequencyTask_M1(void)
{

  FOCVars_t* pFOCVars = &FOCVars[M1];
  STC_input_t STCInp;
  fixp30_t emfSpeed;

  R00_RotorUpdateFeedback();

    
  RCM_ExecRegularConv(&VbusRegConv_M1);

  
  RCM_ExecRegularConv(&TempRegConv_M1);
  RCM_ExecRegularConv(&MotorTempRegConv_M1);
 
  {

    /* Q-current reference source *********************************************************************/
    /* Speed source selection */
      /* Reference from user via MCI */
      STC_M1.speed_ref_active_pu = STC_M1.speed_ref_pu;
    /* Speed reference source *************************************************************************/
    /* For torque/current mode, select the reference based on speedref_source */
      /* Reference from user via MCI */
      STC_M1.Iq_ref_active_pu = STC_M1.Idq_ref_pu.Q;
  }


  /* Angle compensation */
  emfSpeed = SPD_GetElSpeed(Mci[M1].mainSensor);
  fixp30_t freq_factor = FIXP24_mpy(FIXP24(ANGLE_COMPENSATION_FACTOR_M1), FIXP30(flashGlobalParams.flashParams_M1.scale.frequency / PWM_FREQUENCY_M1));
  pFOCVars->angle_compensation_pu = FIXP30_mpy(freq_factor, emfSpeed);

  if (MCI_GetCurrentFaults(&Mci[M1]) == MC_NO_FAULTS)
{
    if (MCI_GetOccurredFaults(&Mci[M1]) == MC_NO_FAULTS)
    {
      switch (Mci[M1].State)
      {
        case IDLE:
        {
          if (MCI_START == Mci[M1].DirectCommand)
          {
            if (!R00_RotorReady() && ((pFOCVars->controlMode == MCM_SPEED_MODE) ||
                (pFOCVars->controlMode == MCM_TORQUE_MODE) ||
                (pFOCVars->controlMode == MCM_POSITION_MODE)))
            {
              Mci[M1].DirectCommand = MCI_NO_COMMAND;
              MCI_FaultProcessing(&Mci[M1], MC_SPEED_FDBK, 0);
              break;
            }
            if ((pFOCVars->flagStartWithCalibration == true) || (pFOCVars->PolarizationState == NOT_DONE))
            {
              STDRIVE101_BeginWake_M1();
              TSK_SetChargeBootCapDelay_M1(CHARGE_BOOT_CAP_TICKS_M1);
              PWMC_PwmShort(&PWM_Handle_M1._Super, CHARGE_BOOT_CAP_DUTY_CYCLES_M1);  
              Mci[M1].State = OFFSET_CALIB;
            }
            else
            {
              STDRIVE101_BeginWake_M1();
              TSK_SetChargeBootCapDelay_M1(CHARGE_BOOT_CAP_TICKS_M1);
              PWMC_PwmShort(&PWM_Handle_M1._Super, CHARGE_BOOT_CAP_DUTY_CYCLES_M1); 
              Mci[M1].State = CHARGE_BOOT_CAP;    

            }
          }
          else if (MCI_MEASURE_OFFSETS == Mci[M1].DirectCommand)
          {

            STDRIVE101_BeginWake_M1();
            TSK_SetChargeBootCapDelay_M1(CHARGE_BOOT_CAP_TICKS_M1);
            PWMC_PwmShort(&PWM_Handle_M1._Super, CHARGE_BOOT_CAP_DUTY_CYCLES_M1);  
            Mci[M1].State = OFFSET_CALIB;
          }
        break;
        }
        
        case CHARGE_BOOT_CAP:
        {
          if (MCI_STOP == Mci[M1].DirectCommand)
          {
            TSK_MF_StopProcessing_M1();
          }
          else
          {
            if (!STDRIVE101_VerifyChargeOutputs_M1())
            {
              break;
            }
            if ( TSK_ChargeBootCapDelayHasElapsed_M1() )
            {
              if (false == STDRIVE101_EndWake_M1())
              {
                break;
              }
              FOCVars[M1].ctrlFlag.closedLoopAngleEnabled = true;
              FOC_Clear(M1);
              if ((FOCVars[M1].controlMode == MCM_SPEED_MODE) || \
                  (FOCVars[M1].controlMode == MCM_TORQUE_MODE) || \
                  (FOCVars[M1].controlMode == MCM_POSITION_MODE)) 
              {
                if (!R00_RotorReady())
                {
                  TSK_MF_StopProcessing_M1();
                  MCI_FaultProcessing(&Mci[M1], MC_SPEED_FDBK, 0);
                  break;
                }
                if (EAC_IsAligned(&EncAlignCtrl_M1) == false)
                {
                  /* Open loop angle, with current controllers active */
                  FOCVars[M1].ctrlFlag.SpeedControlEnabled = false;
                  FOCVars[M1].ctrlFlag.forceZeroPwm = false;
                  FOCVars[M1].ctrlFlag.currentControlEnabled = true;
                  Mci[M1].mainSensor = &OL_Handle_M1._Super;
                  STC_M1.Idq_ref_pu.D = STC_M1.Idq_ref_pu.Q = 0;
                  STC_M1.speed_ref_active_pu = FIXP30(0.0);
                  STC_M1.speed_ref_ramped_pu = 0;
                  OL_Handle_M1._Super.ElAngle = EncAlignCtrl_M1.ElAngle_pu;
                  EAC_StartAlignment(&EncAlignCtrl_M1);
                  const uint32_t key = __get_PRIMASK();
                  __disable_irq();
                  const bool ready = R00_RotorReady();
                  if (ready && MCI_GetCurrentFaults(&Mci[M1]) == MC_NO_FAULTS)
                  {
                    Mci[M1].State = ALIGNMENT;
                    PWMC_SwitchOnPWM(&PWM_Handle_M1._Super);
                  }
                  __set_PRIMASK(key);
                  if (!ready)
                  {
                    TSK_MF_StopProcessing_M1();
                    MCI_FaultProcessing(&Mci[M1], MC_SPEED_FDBK, 0);
                  }
                }
                else
                {
                  Mci[M1].mainSensor = &ENCODER_M1._Super;
                  /* Hold at least one input high until RUN applies normal PWM;
                     otherwise the driver can re-enter standby within 300 us. */
                  PWMC_PwmShort(&PWM_Handle_M1._Super, CHARGE_BOOT_CAP_DUTY_CYCLES_M1);
                  Mci[M1].State = RUN;  /* Proceed on RUN  */  
                }
              }
              else
              { 
                if ((pFOCVars->controlMode == MCM_OPEN_LOOP_VOLTAGE_MODE) ||
                    (pFOCVars->controlMode == MCM_OPEN_LOOP_CURRENT_MODE))
                {
                  /* Publish VSS before RUN so the first ADC IRQ sees the open-loop angle source. */
                  Mci[M1].mainSensor = &OL_Handle_M1._Super;
                  pFOCVars->ctrlFlag.closedLoopAngleEnabled = false;
                }
                PWMC_PwmShort(&PWM_Handle_M1._Super, CHARGE_BOOT_CAP_DUTY_CYCLES_M1);
                Mci[M1].State = RUN;  /* Proceed on RUN  */
              }
            }
            else
            {
              /* wait for boot capacitor charge */
            }
          }
          break;
        }
        
      case OFFSET_CALIB:
      {
        if (MCI_STOP == Mci[M1].DirectCommand)
        {
          TSK_MF_StopProcessing_M1();
        }
        else
        {
          if (STDRIVE101_WakeInProgress_M1 &&
              !STDRIVE101_VerifyChargeOutputs_M1())
          {
            break;
          }
          if ( TSK_ChargeBootCapDelayHasElapsed_M1() )
          {
            if (false == STDRIVE101_EndWake_M1())
            {
              break;
            }
            if (pFOCVars->PolarizationState == NOT_DONE)
            {
              /* Clear offsets before calibration*/
              PWMC_ClearCurrentOffsets_M1(&PWM_Handle_M1);
              PWMC_CurrentReadingCalibr( &PWM_Handle_M1._Super, CRC_START );
              pFOCVars->PolarizationState = ONGOING;
            }
            else if ( pFOCVars->PolarizationState == ONGOING )
            {
              if (PWMC_CurrentReadingCalibr(&PWM_Handle_M1._Super, CRC_EXEC ))
              {
                pFOCVars->PolarizationState = COMPLETED;
                if (MCI_MEASURE_OFFSETS == Mci[M1].DirectCommand)
                {
                  FOCVars[M1].ctrlFlag.closedLoopAngleEnabled = true;
                  FOC_Clear(M1);

                  Mci[M1].DirectCommand = MCI_NO_COMMAND;
                  Mci[M1].State = IDLE;  /* Back to Idle state after Calibration procedure */
                }
                else if (pFOCVars->flagStartWithCalibration)
                {
                  pFOCVars->flagStartWithCalibration = false;
                  MCI_SetControlMode(&Mci[M1],FOCVars[M1].controlMode);
                  STDRIVE101_BeginWake_M1();
                  TSK_SetChargeBootCapDelay_M1(CHARGE_BOOT_CAP_TICKS_M1);
                  PWMC_PwmShort(&PWM_Handle_M1._Super, CHARGE_BOOT_CAP_DUTY_CYCLES_M1);   
                  Mci[M1].State = CHARGE_BOOT_CAP;  /* Proceed on RUN  */
                }
                else
                {
                   Mci[M1].State = IDLE;  /* Back to Idle state after Calibration procedure */
                }
              }
              else
              {
                /* wait for offset calibration end */
              }
            }
            else
            {
              Mci[M1].State = IDLE;  /* Back to Idle in cases */
            }
          } 
          else
          {
            /* wait for boostrap capacitor to be charged */
          }
        }
        break;
      }


      case ALIGNMENT:
      {
          if (MCI_STOP == Mci[M1].DirectCommand)
          {
            TSK_MF_StopProcessing_M1();
          }
          else
          {
            bool isAligned = EAC_IsAligned(&EncAlignCtrl_M1);
            bool EACDone = EAC_Exec(&EncAlignCtrl_M1, OL_Handle_M1._Super.ElAngle);
            /* 未通过稳定判定不能发布偏移或进入 RUN。 */
            if (gEncoderAlignment.stage == ENCODER_ALIGN_FAILED)
            {
              TSK_MF_StopProcessing_M1();
              MCI_FaultProcessing(&Mci[M1], MC_START_UP, 0);
              break;
            }
            STC_M1.speed_ref_active_pu = FIXP30(0.0);
            if ((isAligned == false)  && (EACDone == false))
            {
              STC_M1.Idq_ref_pu.Q = FIXP30(0.0);
            }
            else
            {
              STC_M1.Idq_ref_pu.D = FIXP30(0.0);
              STC_M1.Idq_ref_pu.Q = FIXP30(0.0);
              Mci[M1].mainSensor = &ENCODER_M1._Super;
              if (!isAligned && EACDone && EAC_IsAligned(&EncAlignCtrl_M1))
              {
                /* 新对齐偏移已经捕获。关闭 PWM 并等待主循环读回校验。 */
                FOC_Clear(M1);
                Mci[M1].State = ALIGNMENT_SAVE;
                encoder_alignment_flash_request_auto();
              }
              else if (encoder_alignment_stop_requested())
              {
                /* Alignment bench mode: switch PWM off and go directly to
                 * STOP. Never execute a RUN iteration or apply speed/Iq. */
                Mci[M1].DirectCommand = MCI_NO_COMMAND;
                TSK_MF_StopProcessing_M1();
              }
              else
              {
                FOC_Clear(M1);
                Mci[M1].State = RUN;
              }
            }
          }
          break;
      }
        break;
      case ALIGNMENT_SAVE:
      {
        if (encoder_alignment_flash_busy())
        {
          break;
        }
        if (Mci[M1].DirectCommand == MCI_STOP || encoder_alignment_stop_requested() ||
            !encoder_alignment_flash_auto_succeeded())
        {
          Mci[M1].DirectCommand = MCI_NO_COMMAND;
          TSK_MF_StopProcessing_M1();
        }
        else if (!R00_RotorReady() || !EAC_IsAligned(&EncAlignCtrl_M1))
        {
          TSK_MF_StopProcessing_M1();
          MCI_FaultProcessing(&Mci[M1], MC_SPEED_FDBK, 0);
        }
        else
        {
          /* 闪存操作期间驱动器可进入待机，复用唤醒及自举流程再进入 RUN。 */
          STDRIVE101_BeginWake_M1();
          TSK_SetChargeBootCapDelay_M1(CHARGE_BOOT_CAP_TICKS_M1);
          PWMC_PwmShort(&PWM_Handle_M1._Super, CHARGE_BOOT_CAP_DUTY_CYCLES_M1);
          Mci[M1].State = CHARGE_BOOT_CAP;
        }
        break;
      }
      case RUN:
      {
        if (MCI_STOP == Mci[M1].DirectCommand)
        {
          TSK_MF_StopProcessing_M1();
        }
        else
        {
          {
            if (pFOCVars->controlMode_prev != pFOCVars->controlMode)
            {
              pFOCVars->controlMode_prev = pFOCVars->controlMode;
              if (false == PWMC_IsPwmEnabled(&PWM_Handle_M1._Super))
              {
                /* deactivate driver protection input while STDRIVE101 exiting standby mode */
                LL_TIM_DisableBRK(TIM1);
              }
              __disable_irq();  // << Start of critical zone: write global variables read by HighFrequencyTask
          
              // During RUN we can switch MODE which may enable/disable PWM etc
              switch (pFOCVars->controlMode)
              {
                case MCM_OBSERVING_MODE:
                  /* PWM output is off, HSO is active */
                  FOCVars[M1].ctrlFlag.closedLoopAngleEnabled = true;
                  FOCVars[M1].ctrlFlag.SpeedControlEnabled = false;
                  FOCVars[M1].ctrlFlag.currentControlEnabled = true; // NOTE PWM off, current control tracking the duty
                  FOCVars[M1].ctrlFlag.forceZeroPwm = false;
                  Mci[M1].mainSensor = &ENCODER_M1._Super;
                  // Disable PWM while in Observing mode
                  if (PWMC_IsPwmEnabled(&PWM_Handle_M1._Super))
                  {
                    PWMC_SwitchOffPWM(&PWM_Handle_M1._Super);
                  }
                  break;
          
                case MCM_SPEED_MODE:
                  /* Closed loop angle and speed PID active */
                  if (!FOC_SpeedFeedbackStartReady_M1()) break;

                  FOCVars[M1].ctrlFlag.currentControlEnabled = true;
                  FOCVars[M1].ctrlFlag.closedLoopAngleEnabled = true;
                  FOCVars[M1].ctrlFlag.SpeedControlEnabled = true;
                  FOCVars[M1].ctrlFlag.forceZeroPwm = false;
                  PIDREG_SPEED_setUi_pu(&STC_M1.PIDSpeed, FIXP30(0.0f));
                  Mci[M1].mainSensor = &ENCODER_M1._Super;
                  // Enable PWM in these modes
                  PWMC_SwitchOnPWM(&PWM_Handle_M1._Super);
                  break;
          
                case MCM_TORQUE_MODE:
                  /* Closed loop angle with speed PID disabled */
                  // Enable PWM in these modes
                  FOCVars[M1].ctrlFlag.closedLoopAngleEnabled = true;
                  FOCVars[M1].ctrlFlag.SpeedControlEnabled = false;
                  FOCVars[M1].ctrlFlag.currentControlEnabled = true;
                  FOCVars[M1].ctrlFlag.forceZeroPwm = false;
                  Mci[M1].mainSensor = &ENCODER_M1._Super;
                  PWMC_SwitchOnPWM(&PWM_Handle_M1._Super);
                  break;

                case MCM_OPEN_LOOP_CURRENT_MODE:
                  /* Open loop angle, with current controllers active */
                  FOCVars[M1].ctrlFlag.closedLoopAngleEnabled = false;
                  FOCVars[M1].ctrlFlag.forceZeroPwm = false;
                  FOCVars[M1].ctrlFlag.SpeedControlEnabled = false;
                  FOCVars[M1].ctrlFlag.currentControlEnabled = true;
                  Mci[M1].mainSensor = &OL_Handle_M1._Super; 
                  // Enable PWM in these modes
                  PWMC_SwitchOnPWM(&PWM_Handle_M1._Super);
                  break;
          
                case MCM_OPEN_LOOP_VOLTAGE_MODE:
                  /* Open loop angle, using duty reference Ddq_ref_pu */
                  FOCVars[M1].ctrlFlag.closedLoopAngleEnabled = false;
                  FOCVars[M1].ctrlFlag.SpeedControlEnabled = false;
                  FOCVars[M1].ctrlFlag.forceZeroPwm = false;
                  FOCVars[M1].ctrlFlag.currentControlEnabled = false;
                  Mci[M1].mainSensor = &OL_Handle_M1._Super; 
                  // Enable PWM in these modes
                  PWMC_SwitchOnPWM(&PWM_Handle_M1._Super);
                  break;

                case MCM_SHORTED_MODE:
                  /* PWM output is on, HSO is active, duty is being forced the same on all phases, shorting the motor */
                  FOCVars[M1].ctrlFlag.closedLoopAngleEnabled = true;
                  FOCVars[M1].ctrlFlag.SpeedControlEnabled = false;
                  FOCVars[M1].ctrlFlag.forceZeroPwm = false;
                  FOCVars[M1].ctrlFlag.currentControlEnabled = true;     
                  Mci[M1].mainSensor = &ENCODER_M1._Super;             
                  // Short PWM while in Shorted mode
                  PWMC_PwmShort(&PWM_Handle_M1._Super, 0UL);
                  break;
          
                default:
                  /* No action */
                  break;
              }
              __enable_irq();  // >> End of critical zone
            }
          }
        }
        break;
      }
        
      case STOP:
      {
        if (TSK_StopPermanencyTimeHasElapsed_M1())
        {  
          Mci[M1].DirectCommand = MCI_NO_COMMAND;
          Mci[M1].State = IDLE;        
          PWMC_SwitchOffPWM(&PWM_Handle_M1._Super);
        }
        else
        {
          /* nothing to do, FW waits for to stop */
        } 
        break;
      }
         
      case FAULT_OVER:
      {
        if (MCI_ACK_FAULTS == Mci[M1].DirectCommand)
        {
          Mci[M1].DirectCommand = MCI_NO_COMMAND;
          Mci[M1].State = IDLE;             

        }
        else
        {
          /* nothing to do, FW stays in FAULT_OVER state until acknowledgement */
        }
        break;
      }

      case FAULT_NOW:
      {
        Mci[M1].State = FAULT_OVER;
        break;
      } 

      default:
        break;
        
      }   
    }
    else
    {
      STDRIVE101_AbortWake_M1();
      encoder_alignment_abort();
      Mci[M1].State = FAULT_OVER;
    }
  }
  else
  {
    STDRIVE101_AbortWake_M1();
    encoder_alignment_abort();
    Mci[M1].State = FAULT_NOW;
  }

  OL_DutyCalc(&OL_Handle_M1, SPD_GetElSpeed(&OL_Handle_M1._Super));

  /* Compute electrical motor power */
  PQD_CalcElMotorPower(&PQD_MotorPowMeas_M1);

  /* retrieve DC Bus Voltage */
  FOCVars[M1].Vbus = VBS_GetBusVoltageFilt_PU(&BusVoltageSensor_M1._Super);
  

  /* Speed and Torque motor control */
  STCInp.SpeedLP = SPD_GetElSpeedLP(Mci[M1].mainSensor);
  STCInp.emfSpeed = SPD_GetElSpeed(Mci[M1].mainSensor);
  STCInp.Udcbus_in_pu = FOCVars[M1].Vbus;
  STCInp.Iq_pu = FOCVars[M1].Idq_pu.Q;
  STC_M1.Iq_max_pu = STC_M1.I_max_pu; /* Update Iq max reference for STC */
  STC_M1.Iq_min_pu = -STC_M1.I_max_pu; /* Update Iq min reference for STC */
  STC_Run(&STC_M1, &STCInp);
  

  STC_Limit(&STC_M1);
    


}
/**
  * @brief  Executes the Motor Control duties that require a high frequency rate and a precise timing.
  *
  *  This is mainly the FOC current control loop. It is executed depending on the state of the Motor Control 
  * subsystem (see the state machine(s)).
  * @param bMotorNbr Motor reference number defined
  * @retval Number of the  motor instance which FOC loop was executed.
  */
__weak uint8_t FOC_HighFrequencyTask(uint8_t bMotorNbr)
{

    FOC_CurrController_M1();
  return bMotorNbr;
}


/**
 * @brief Executes the core of FOC  that is the controllers for Iqd
 *        currents regulation. Reference frame transformations are carried out
 *        accordingly to the active speed sensor. 
 * @retval uint16_t: It returns MC_NO_FAULTS if the FOC has been ended before
 *         next PWM Update event, MC_DURATION otherwise
 */   
inline void FOC_CurrController_M1(void)
{
  uint16_t hCodeError = 0;
  const uint32_t cycleStart = DWT->CYCCNT;
  const MC_ControlMode_t mode = FOCVars[M1].controlMode_prev;
  Duty_Drst_t Drst_unmodulated_out_pu;
  FIXP_CosSin_t cossin_pwm;
  fixp30_t anglePWM;
  CurrCtrl_Input_t   CurrCtrlInp;
  fixp30_t angle_park_pu; 

  FOCVars[M1].ctrlFlag.pwmControlEnable = PWMC_IsInPwmControl(&PWM_Handle_M1._Super);

  {
    if (Mci[M1].State == ALIGNMENT)
    {
      /* 对齐角由EAC扫场/保持独占，禁止普通速度积分和速度补偿移动磁场。 */
      OL_Handle_M1._Super.ElSpeed = 0;
      OL_Handle_M1._Super.ElSpeedLP = 0;
      FOCVars[M1].angle_compensation_pu = 0;
    }
    else if ((Mci[M1].State == RUN) && FOCVars[M1].ctrlFlag.pwmControlEnable)
    {
      OL_UpdateAngle(&OL_Handle_M1, STC_M1.speed_ref_ramped_pu);
      OL_Handle_M1._Super.ElSpeed = STC_M1.speed_ref_ramped_pu;
      OL_Handle_M1._Super.ElSpeedLP = STC_M1.speed_ref_ramped_pu;
    }
    else
    {
      /** @brief ADC触发在停机后仍继续；仅保留OL角度，禁止残留频率给定驱动虚拟角。 */
      OL_Handle_M1._Super.ElSpeed = 0;
      OL_Handle_M1._Super.ElSpeedLP = 0;
      FOCVars[M1].angle_compensation_pu = 0;
    }
  } 

  const bool vssRun = (Mci[M1].State == RUN) && FOCVars[M1].ctrlFlag.pwmControlEnable &&
                     ((mode == MCM_OPEN_LOOP_VOLTAGE_MODE) || (mode == MCM_OPEN_LOOP_CURRENT_MODE)) &&
                     (Mci[M1].mainSensor == &OL_Handle_M1._Super);
  R00_Encoders_FocSync(cycleStart, (uint32_t)OL_Handle_M1._Super.ElAngle, vssRun);

  /* - Retrieve measurements from hardware, 
     - perform Clarke transformation
     - outputs currents and voltages expressed in alphaBeta coordinates */
  hCodeError |= PWMC_GetPhaseCurrent_M1(&PWM_Handle_M1, &FOCVars[M1].Irst_pu);
  FOCVars[M1].Iab_pu = MCM_Clarke_Current(FOCVars[M1].Irst_pu);
  if (FOCVars[M1].ctrlFlag.pwmControlEnable)
  {
    FOCVars[M1].Uab_pu.A = FIXP30_mpy(FIXP30_mpy(FOCVars[M1].Dab_pu.A, FOCVars[M1].Vbus), FIXP30(0.5));
    FOCVars[M1].Uab_pu.B = FIXP30_mpy(FIXP30_mpy(FOCVars[M1].Dab_pu.B, FOCVars[M1].Vbus), FIXP30(0.5));
  }
  else
  {
    FOCVars[M1].Uab_pu.A = 0;
    FOCVars[M1].Uab_pu.B = 0;
  }
  Voltages_Uab_t Uab_emf_pu = {0,0};

  /* Update the calibrated encoder feedback used by the closed-loop modes. */
  (void)ENC_CalcAngle(&ENCODER_M1);
  const bool closedLoopRun = (Mci[M1].State == RUN) &&
      FOCVars[M1].ctrlFlag.closedLoopAngleEnabled;
  const bool requiresAlignment = (mode == MCM_TORQUE_MODE) || (mode == MCM_SPEED_MODE) ||
                                 (mode == MCM_POSITION_MODE);
  if ((((Mci[M1].State == ALIGNMENT) ||
        closedLoopRun) &&
       !R00_RotorReady()) ||
      (closedLoopRun && requiresAlignment && !EAC_IsAligned(&EncAlignCtrl_M1)) ||
      ((Mci[M1].State == RUN) && (mode == MCM_SPEED_MODE) &&
       FOCVars[M1].ctrlFlag.pwmControlEnable && !R00_RotorSpeedReady()))
  {
    /* 角度或速度反馈失效，本拍停止PWM，不执行电流PI。 */
    PWMC_SwitchOffPWM(&PWM_Handle_M1._Super);
    EncAlignCtrl_M1.EncAligned = false;
    MCI_FaultProcessing(&Mci[M1], MC_SPEED_FDBK, 0);
    return;
  }


  /* FOC current control 
     Prepare park and pwm angles for current control 
     get angle from sensorless Use closed loop estimated angle or open loop angle */
  angle_park_pu = SPD_GetAngle(Mci[M1].mainSensor);
  /* 开环仍使用 OL；只检查 U600 是否在同 PWM 周期提前准备好。 */
  /* get sensorless speed */
  CurrCtrlInp.SpeedLP = SPD_GetElSpeedLP(Mci[M1].mainSensor);

  /* Calculate current references */
  CurrCtrlInp.Idq_ref_currentcontrol_pu = STC_M1.Idq_ref_limited_pu;

  /* Park transforms */
  /* Get cosine/sine of measurement angle */
  FIXP_CosSin_t cossin_park;
  FIXP30_CosSinPU(angle_park_pu, &cossin_park);  
  FOCVars[M1].Idq_pu = MCM_Park_Current(FOCVars[M1].Iab_pu, &cossin_park);
  if ((Mci[M1].State == ALIGNMENT) && FOCVars[M1].ctrlFlag.pwmControlEnable)
  {
    /* 只为对齐判稳累计16次高频电流；电流PI仍使用本次未平均的Id/Iq。 */
    encoder_alignment_sample_current(FOCVars[M1].Idq_pu.D, FOCVars[M1].Idq_pu.Q);
  }
  CurrCtrlInp.Idq_in_pu = FOCVars[M1].Idq_pu;
  CurrCtrlInp.Udcbus_in_pu = FOCVars[M1].Vbus;
  CurrCtrlInp.Uab_emf_pu = Uab_emf_pu;
  CurrCtrlInp.cossin_park = cossin_park;
  MC_currentController(&CurrCtrl_M1, 
                       &CurrCtrlInp, 
                       &FOCVars[M1].Ddq_pu);

  /* Like H5: only voltage open loop may replace the current PI output.
   * Keep current regulation active during encoder alignment. */
  if ((mode == MCM_OPEN_LOOP_VOLTAGE_MODE) &&
      (Mci[M1].State == RUN) && FOCVars[M1].ctrlFlag.pwmControlEnable)
  {
    OL_VqdConditioning(&OL_Handle_M1, &FOCVars[M1].Ddq_pu);
    const fixp30_t limit = CurrCtrl_M1.maxModulation;
    FOCVars[M1].Ddq_pu.D = FIXP_sat(FOCVars[M1].Ddq_pu.D, limit, -limit);
  }
  else if (!FOCVars[M1].ctrlFlag.pwmControlEnable)
  {
    FOCVars[M1].Ddq_pu.D = 0;
    FOCVars[M1].Ddq_pu.Q = 0;
  }

  /* Inverse transformations and output generation */
  /* Get cosine/sine of output angle */
  anglePWM = AngleCompensation_run(FOCVars[M1].angle_compensation_pu, angle_park_pu);
  FIXP30_CosSinPU(anglePWM, &cossin_pwm);
  {
    /* Inverse Park */
    FOCVars[M1].Dab_pu = MCM_Inv_Park_Duty(FOCVars[M1].Ddq_pu, &cossin_pwm);

  } 


  /* Inverse Clarke */
  Drst_unmodulated_out_pu = MCM_Inv_Clarke_Duty(&FOCVars[M1].Dab_pu);

  /* Space Vector Modulation */
  FOCVars[M1].Drst_pu = MCM_Modulate(&Drst_unmodulated_out_pu, PWM_Handle_M1._Super.modulationMode);

  /* generates PWM duty cycles from alpha beta duty values  */
  /* Do not overwrite bootstrap charging values while PWM control is off.
   * Offset calibration and winding shorting still need their fixed duties. */
  if (PWMC_IsPwmEnabled(&PWM_Handle_M1._Super) ||
      PWM_Handle_M1._Super.isMeasuringOffset || PWM_Handle_M1._Super.isShorting)
  {
    hCodeError |= PWMC_SetPhaseDuty_M1(&PWM_Handle_M1, &FOCVars[M1].Drst_pu);
  }
  if (FOCVars[M1].ctrlFlag.pwmControlEnable && PWM_Handle_M1._Super.currentsamplingfault)
  {
    hCodeError |= MC_SAMPLEFAULT;
  }



  if (FOCVars[M1].ctrlFlag.pwmControlEnable)
  {
    const fixp30_t trip = PWM_Handle_M1._Super.softOvercurrentTripLevel_pu;
    const Currents_Irst_t phase = FOCVars[M1].Irst_pu;
    if (trip > 0 && (phase.R > trip || phase.R < -trip ||
                     phase.S > trip || phase.S < -trip ||
                     phase.T > trip || phase.T < -trip))
    {
      hCodeError |= MC_OVERCURR_SW;
    }
  }

  if(hCodeError != MC_NO_ERROR)
  {
    if ((hCodeError & MC_DURATION) != 0U)
    {
      gDrive101Diag.durationCount++;
      if (gDrive101Diag.durationSequence == 0U)
      {
        gDrive101Diag.durationSequence = ++gDrive101Diag.eventSequence;
        gDrive101Diag.durationCycles = DWT->CYCCNT;
        gDrive101Diag.durationTimSr = TIM1->SR;
        gDrive101Diag.durationTimCnt = TIM1->CNT;
        gDrive101Diag.durationFocCycles = DWT->CYCCNT - cycleStart;
        gDrive101Diag.durationMcState = (uint32_t)Mci[M1].State;
      }
    }
    PWMC_SwitchOffPWM(&PWM_Handle_M1._Super);
    MCI_FaultProcessing(&Mci[M1], hCodeError, 0);
  }
  const uint32_t elapsedCycles = DWT->CYCCNT - cycleStart;
  gFocExecutionCycles = elapsedCycles;
  if (elapsedCycles > gFocExecutionCyclesMax) gFocExecutionCyclesMax = elapsedCycles;

}


/**
 * @brief  Executes combined or single startup procedure using PolPules and/or RsDC measure
 */
void TSK_PulsesRsDC_M1(FLASH_Params_t const *flashParams)
{
}


static inline fixp30_t AngleCompensation_run(fixp30_t angle_compensation_pu, fixp30_t angle)
{
  /* This part of the angle compensation is processed in the MediumFrequencyTask to reduce the
   * calculation time in the HighFrequencyTask. */

  fixp30_t angle_pwm_pu;
  angle_pwm_pu = angle + angle_compensation_pu;
  angle_pwm_pu &= 0x3FFFFFFFL; /* Wrap angle */
  return angle_pwm_pu;
} 


/**
 * @brief  Initializes miscellaneous montrol control core variables.
 *
 * Initializes mainly FOCVars data structure.
 */
static void MC_init(uint8_t bMotor, float voltageFilterPole, FLASH_Params_t const *flashParams)
{
  FOCVars_t* pFOCVars = &FOCVars[bMotor];
  
  /* Initialize Calibration status */
  pFOCVars->PolarizationState = NOT_DONE;
  pFOCVars->flagStartWithCalibration = false;

  /* Pre-calculated values */
  fixp24_t ls_henry_fixp24 = FIXP24(flashParams->motor.ls);
  pFOCVars->Ls_Rated_H = ls_henry_fixp24;
  pFOCVars->Ls_Active_H = ls_henry_fixp24;
  float_t fs_l = (flashParams->scale.voltage / flashParams->scale.current / voltageFilterPole);
  float_t ls_pu_flt = flashParams->motor.ls / fs_l;
  FIXPSCALED_floatToFIXPscaled(ls_pu_flt, &pFOCVars->Ls_Rated_pu_fps);
  FIXPSCALED_floatToFIXPscaled(ls_pu_flt, &pFOCVars->Ls_Active_pu_fps);
  pFOCVars->Rs_Rated_Ohm = FIXP20(flashParams->motor.rs);
  pFOCVars->Flux_Rated_VpHz = FIXP24(flashParams->motor.ratedFlux);
  pFOCVars->polePairs = flashParams->motor.polePairs; 
  /* This application commands Iq in A and does not expose the Nm interface.
   * Keep Kt finite when ratedFlux is intentionally left unspecified. */
  if ((flashParams->motor.ratedFlux > 0.0f) && (flashParams->motor.polePairs > 0.0f))
  {
    pFOCVars->Kt = (1.0f / (1.5f * (double)flashParams->motor.polePairs *
                    ((double)flashParams->motor.ratedFlux / M_TWOPI)));
  }
  else
  {
    pFOCVars->Kt = 0.0f;
  }

} /* end of MC_init() */


/**
 * @brief  Clears variables for the motor identified by @p bMotor. 
 *         It must be called before each motor restart.
 */
__weak void FOC_Clear(uint8_t bMotor)
{
  speedFeedbackWaitTicks_M1=0U;
  PWMC_SwitchOffPWM(Mci[bMotor].pPWM);

  /* Initialize additional FOCVars members */
  FOCVars[bMotor].controlMode_prev = MCM_OBSERVING_MODE;
  FOCVars[bMotor].ctrlFlag.SpeedControlEnabled = false;
  FOCVars[bMotor].ctrlFlag.currentControlEnabled = true;
  FOCVars[bMotor].ctrlFlag.forceZeroPwm = false;  

  PIDREG_SPEED_setUi_pu(&Mci[bMotor].pSTC->PIDSpeed, FIXP30(0.0f));
  PIDREGDQX_CURRENT_setUiD_pu(&Mci[bMotor].pCurrCtrl->pid_IdIqX_obj, FIXP30(0.0f));
  PIDREGDQX_CURRENT_setUiQ_pu(&Mci[bMotor].pCurrCtrl->pid_IdIqX_obj, FIXP30(0.0f));
  PQD_Clear(pMPM[bMotor]);
}

void FOC_Start(void)
{
  /* ADCs */  

  LL_ADC_ClearFlag_JEOS(ADC1);
  LL_ADC_EnableIT_JEOS(ADC1);  
  LL_ADC_INJ_StartConversion(ADC1);
  LL_ADC_INJ_StartConversion(ADC2);

  /* Timers */  
  /* CH4 is a pure hardware trigger for injected ADC conversions. It must not
   * generate a CPU interrupt: a priority-0 CC4 IRQ would preempt the
   * priority-2 ADC/FOC loop every PWM cycle and can cause MC_DURATION. */
  LL_TIM_ClearFlag_CC4(TIM1);
  LL_TIM_DisableIT_CC4(TIM1);
  NVIC_ClearPendingIRQ(TIM1_CC_IRQn);
  NVIC_DisableIRQ(TIM1_CC_IRQn);

  /* This implementation uses TIM1 UPDATE only as the FOC deadline flag in
   * PWMC_SetPhaseDuty_M1(). No UPDATE ISR service is required. */
  LL_TIM_DisableIT_UPDATE(TIM1);
  NVIC_ClearPendingIRQ(TIM1_UPD_IRQn);
  NVIC_DisableIRQ(TIM1_UPD_IRQn);

  /* Absolute SPI encoder is sampled by the high-frequency task; no TIM5. */

   /* TIM2 Update/TRGO starts slave TIM1. The encoder samples on TIM2 CC1,
      leaving the three phase-PWM duties on TIM1 CCR1/2/3. */
   R00_Encoders_StartTim2Scheduler();

   /* A missing internal trigger must not leave TIM1 stopped while the
      bootstrap delay and nFAULT wake window continue to advance. */
   if (LL_TIM_IsEnabledCounter(TIM1) == 0U)
   {
     LL_TIM_EnableCounter(TIM1);
   }

}
