
/**
  ******************************************************************************
  * @file    pwm_curr_fdbk.c
  * @author  Motor Control SDK Team, ST Microelectronics
  * @brief   This file provides firmware functions that implement the following features
  *          of the PWM & Current Feedback component of the Motor Control SDK:
  *
  *           * current sensing
  *           * regular ADC conversion execution
  *           * space vector modulation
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
  * @ingroup pwm_curr_fdbk  
  */

/* Includes ------------------------------------------------------------------*/
#include "pwm_curr_fdbk.h"
#include "../../board_pins.h"
#include "parameters_conversion.h"
#include "mc_type.h"
#include "../../plugins/vofa_telemetry.h"

/** @addtogroup MCSDK
  * @{
  */

/** @defgroup pwm_curr_fdbk_hso PWM & Current Feedback HSO
  *
  * @brief PWM & Current Feedback HSO components of the Motor Control SDK
  *
  * These components fulfill two functions in a Motor Control subsystem:
  *
  * - The generation of the Space Vector Pulse Width Modulation on the motor's phases
  * - The sampling of the actual motor's phases current and voltages
  *
  * Both these features are closely related as the instants when the values of the phase currents
  * and voltages should be sampled by the ADC channels are basically triggered by the timers used to generate
  * the duty cycles for the PWM. For information, please check [PWM modulation documentation](space_vector_PWM_implementation.md) 
  *
  * Several implementation of PWM and Current Feedback components are provided by the Motor Control
  * SDK to account for the specificities of the application:
  *
  * - The selected MCU: the number of ADCs available on a given MCU, the presence of internal
  * comparators or OpAmps, for instance, lead to different implementation of this feature
  * - The Current sensing topology also has an impact on the firmware: implementations are provided
  * for Insulated Current Sensors and Three Shunt resistors current sensing topologies
  *
  * All these implementations are built on a base PWM & Current Feedback HSO component that they extend
  * and that provides the functions and data that are common to all of them. This base component is
  * never used directly as it does not provide a complete implementation of the features. Rather,
  * its handle structure (PWMC_Handle) is reused by all the PWM & Current Feedback HSO specific
  * implementations and the functions it provides form the API of the PWM and Current feedback feature.
  * Calling them results in calling functions of the component that actually implement the feature.
  * See PWMC_Handle for more details on this mechanism.
  * @{
  */


/** @brief  Used to enable or disable all PWM channels */
#define TIMxCCER_MASK_CH123        ((uint16_t)  (LL_TIM_CHANNEL_CH1|LL_TIM_CHANNEL_CH1N|\
                                                 LL_TIM_CHANNEL_CH2|LL_TIM_CHANNEL_CH2N|\
                                                 LL_TIM_CHANNEL_CH3|LL_TIM_CHANNEL_CH3N))

static void PWMC_ADC_enable(ADC_TypeDef *ADCx);
static void PWMC_TIM_enable(TIM_TypeDef *TIMx);
static void PWMC_EnablePWM( PWMC_Handle_t * pHandle );
        
      
      


void PWMC_Init_M1(PWMC_Handle_M1_t *pHandle, const scaleFlashParams_t *pScaling)
{
  if ( ( uint32_t )pHandle == ( uint32_t )&pHandle->_Super )
  {
  
/* ADC initialization */
    /* preselection */
    LL_ADC_SetChannelPreselection(ADC1, LL_ADC_DECIMAL_NB_TO_CHANNEL(CURR_U_ADC_CHANNEL));
    LL_ADC_SetChannelPreselection(ADC2, LL_ADC_DECIMAL_NB_TO_CHANNEL(CURR_V_ADC_CHANNEL));
    LL_ADC_SetChannelPreselection(ADC1, LL_ADC_DECIMAL_NB_TO_CHANNEL(CURR_W_ADC_CHANNEL));

    PWMC_ADC_enable(ADC1);
    PWMC_ADC_enable(ADC2);



  
    
    
      
    LL_ADC_INJ_SetTriggerEdge(ADC1, LL_ADC_INJ_TRIG_RISING);
    LL_ADC_INJ_SetSequencerLength(ADC1,LL_ADC_INJ_SEQ_SCAN_ENABLE_2RANKS);
    /* 与 HAL 一致。ADC1 rank 1 为 U，rank 2 为 W。 */
    LL_ADC_INJ_SetSequencerRanks(ADC1,LL_ADC_INJ_RANK_1, CURR_U_ADC_CHANNEL);
    LL_ADC_INJ_SetSequencerRanks(ADC1,LL_ADC_INJ_RANK_2, CURR_W_ADC_CHANNEL);
    LL_ADC_INJ_SetSequencerRanks(ADC1,LL_ADC_INJ_RANK_3, 0);
    LL_ADC_INJ_SetSequencerRanks(ADC1,LL_ADC_INJ_RANK_4, 0);
    LL_ADC_INJ_SetTriggerSource(ADC1, LL_ADC_INJ_TRIG_TIM1_TRGO2); 
    pHandle->_Super.JSQR[0] = ADC1->JSQR;    
      
    LL_ADC_INJ_SetTriggerEdge(ADC2, LL_ADC_INJ_TRIG_RISING);
    LL_ADC_INJ_SetSequencerLength(ADC2,LL_ADC_INJ_SEQ_SCAN_ENABLE_2RANKS);
    LL_ADC_INJ_SetSequencerRanks(ADC2,LL_ADC_INJ_RANK_1, CURR_V_ADC_CHANNEL);
    LL_ADC_INJ_SetSequencerRanks(ADC2,LL_ADC_INJ_RANK_2, 0);
    LL_ADC_INJ_SetSequencerRanks(ADC2,LL_ADC_INJ_RANK_3, 0);
    LL_ADC_INJ_SetSequencerRanks(ADC2,LL_ADC_INJ_RANK_4, 0);
    LL_ADC_INJ_SetTriggerSource(ADC2, LL_ADC_INJ_TRIG_TIM1_TRGO2); 
    pHandle->_Super.JSQR[1] = ADC2->JSQR;    
  
  PWMC_TIM_enable(TIM1);

  LL_TIM_SetCounter( TIM1, 0 );

    pHandle->reconPrevious.numValid = 3;
    pHandle->_Super.pScaling = pScaling;
    /* Convert a quarter period to scalefactor */
    FIXPSCALED_floatToFIXPscaled((float) pHandle->_Super.QuarterPeriodCnt, &pHandle->_Super.duty_sf);
    pHandle->_Super.phaseCurrReadingFactor = OVERSAMPLING_FIXP_CURRENT_FACTOR_M1(pHandle->_Super.pScaling->current);
  }
}

uint16_t PWMC_GetPhaseCurrent_M1(PWMC_Handle_M1_t *pHandle, Currents_Irst_t *out)
{
  uint16_t error = MC_NO_ERROR;

  /* Clear Update Flag */
  LL_TIM_ClearFlag_UPDATE(TIM1);

  Currents_Irst_t Irst_in_pu;
  const uint32_t rawU = LL_ADC_INJ_ReadConversionData32Rank(ADC1,LL_ADC_INJ_RANK_1);
  const uint32_t rawV = LL_ADC_INJ_ReadConversionData32Rank(ADC2,LL_ADC_INJ_RANK_1);
  const uint32_t rawW = LL_ADC_INJ_ReadConversionData32Rank(ADC1,LL_ADC_INJ_RANK_2);

  Irst_in_pu.R = FIXP_MPY(rawU,
                          pHandle->_Super.phaseCurrReadingFactor, 
                          ADC_FIXPFMT);

  Irst_in_pu.S = FIXP_MPY(rawV,
                          pHandle->_Super.phaseCurrReadingFactor,
                          ADC_FIXPFMT);
                        
  Irst_in_pu.T = FIXP_MPY(rawW,
                          pHandle->_Super.phaseCurrReadingFactor,
                          ADC_FIXPFMT);

  if (!pHandle->_Super.isMeasuringOffset)
  {
    out->R = Irst_in_pu.R - pHandle->Offset_I_R;
    out->S = Irst_in_pu.S - pHandle->Offset_I_S;
    out->T = Irst_in_pu.T - pHandle->Offset_I_T;
    bool fault = false;
    if (pHandle->reconPrevious.numValid == 3)
    {
      /* All three current samples are valid, current reconstruction is not required */
    }
    else
    {
      /* Current reconstruction is required */
      if (pHandle->reconPrevious.numValid == 2)
      {
        /* Reconstruct */
        if (!pHandle->reconPrevious.validR) out->R = - out->S - out->T;	// Only one of these will be true
        if (!pHandle->reconPrevious.validS) out->S = - out->R - out->T;
        if (!pHandle->reconPrevious.validT) out->T = - out->R - out->S;
      }
      else
      {
        /* One or zero currents could be measured, which should never happen */
        fault = true;
      }
    }
    pHandle->_Super.currentsamplingfault = fault;
  }
  else
  {
    fixp31_t filtconst = pHandle->_Super.wPhaseOffsetFilterConst;
    pHandle->Offset_I_R += FIXP31_mpy((Irst_in_pu.R - pHandle->Offset_I_R), filtconst);
    pHandle->Offset_I_S += FIXP31_mpy((Irst_in_pu.S - pHandle->Offset_I_S), filtconst);
    pHandle->Offset_I_T += FIXP31_mpy((Irst_in_pu.T - pHandle->Offset_I_T), filtconst);

    out->R = 0;
    out->S = 0;
    out->T = 0;
  }
  return error;
}



/**
 * @brief Configures the advanced timer for the next PWM period
 * 
 * This routine shall be called at the end of the current controller task 
 * when the @f$\alpha\beta@f$ duty cycle vector is available in order to perform the SVPWM. 
 * For more information about PWM modulation type please refer to PWM modulators [documentation](space_vector_PWM_implementation.md).
 * 
 * @param pHandle PWMC handler data structure address.
 * @param In input duty cycle vector in @f$\alpha\beta@f$ coordinates.
 * @retval uint16_t error.
 *
 */
uint16_t PWMC_SetPhaseDuty_M1( PWMC_Handle_M1_t * pHandle, Duty_Drst_t* In )
{
  int16_t wTimePhA;
  int16_t wTimePhB;
  int16_t wTimePhC;
  uint16_t Aux;

  /* Calculate compare values for the phases */
  // Use PWM Mode 2
  // Phases high is in middle of period, where CNT == PRD (PRD is where the counter is reversed, at halfPeriodCnt)
  // CNT goes from 0 to PRD to 0
  // CNT near 0 means mostly high, CNT near PRD means mostly low
  // Difference from neutral is +quarterPeriodCnt and -quarterPeriodCnt
  fixpFmt_t shift = 30 + pHandle->_Super.duty_sf.fixpFmt;
  wTimePhA = FIXP_MPY(In->R, pHandle->_Super.duty_sf.value, shift) + pHandle->_Super.QuarterPeriodCnt;	// ToDo: New FIXP function, naming
  wTimePhB = FIXP_MPY(In->S, pHandle->_Super.duty_sf.value, shift) + pHandle->_Super.QuarterPeriodCnt;
  wTimePhC = FIXP_MPY(In->T, pHandle->_Super.duty_sf.value, shift) + pHandle->_Super.QuarterPeriodCnt;

  /* Write to pHandle */
  pHandle->_Super.CntPhA = ( uint16_t )FIXP_sat(wTimePhA,(PWM_PERIOD_CYCLES_M1/2),0);
  pHandle->_Super.CntPhB = ( uint16_t )FIXP_sat(wTimePhB,(PWM_PERIOD_CYCLES_M1/2),0);
  pHandle->_Super.CntPhC = ( uint16_t )FIXP_sat(wTimePhC,(PWM_PERIOD_CYCLES_M1/2),0);

  /* Call SetADCSampPointSingle to set compare values in TIM registers */
    /* Previous overwriting previous CC, save off validitiy for reconstruction */
    uint32_t maxduty = pHandle->maxTicksCurrentReconstruction;
    uint8_t numValid = 0;
  
    pHandle->reconPrevious.validR = (pHandle->_Super.CntPhA <= maxduty)? true:false;
    if (pHandle->reconPrevious.validR) { numValid++; }
    pHandle->reconPrevious.validS = (pHandle->_Super.CntPhB <= maxduty)? true:false;
    if (pHandle->reconPrevious.validS) { numValid++; }
    pHandle->reconPrevious.validT = (pHandle->_Super.CntPhC <= maxduty)? true:false;
    if (pHandle->reconPrevious.validT) { numValid++; }
    pHandle->reconPrevious.numValid = numValid;
    if (pHandle->_Super.isShorting)
    {
      /* Force fixed duty on all channels, shorting the motor windings */  
      LL_TIM_OC_SetCompareCH1 ( TIM1, 0UL );
      LL_TIM_OC_SetCompareCH2 ( TIM1, 0UL );
      LL_TIM_OC_SetCompareCH3 ( TIM1, 0UL );
    }
    else if (pHandle->_Super.isMeasuringOffset)
    {
      /* Force 50% duty on all channels, giving 0V difference, zero current */
      uint16_t ticksFor50PercentDuty = pHandle->_Super.Half_PWMPeriod >> 1;
      LL_TIM_OC_SetCompareCH1 ( TIM1, ticksFor50PercentDuty );
      LL_TIM_OC_SetCompareCH2 ( TIM1, ticksFor50PercentDuty );
      LL_TIM_OC_SetCompareCH3 ( TIM1, ticksFor50PercentDuty );
    }
    else
    {
      LL_TIM_OC_SetCompareCH1 ( TIM1, (uint32_t) pHandle->_Super.CntPhA );
      LL_TIM_OC_SetCompareCH2 ( TIM1, (uint32_t) pHandle->_Super.CntPhB );
      LL_TIM_OC_SetCompareCH3 ( TIM1, (uint32_t) pHandle->_Super.CntPhC );
    }
  
    ADC1->JSQR = pHandle->_Super.JSQR[0];
    ADC2->JSQR = pHandle->_Super.JSQR[1];
  
    /* Limit for update event */
    if (LL_TIM_IsActiveFlag_UPDATE( TIM1 ) == 1UL)
    {
      Aux = MC_DURATION;
    }
    else
    {
      Aux = MC_NO_FAULTS;
    }
    return Aux;

}

/**
  * @brief  Gets phase voltage and currents offset measurements.
  *         In this case, auxiliary measurements is related to
  *         potentiometer/throttle
  * @param  pHdl: handler of the current instance of the PWM component
  * @param  PolarizationOffsets phase current and voltage measured offsets
  */
void PWMC_GetCurrentOffsets_M1( PWMC_Handle_M1_t * pHandle, Currents_Irst_t * PolarizationCurrentOffsets )
{
  PolarizationCurrentOffsets->R = pHandle->Offset_I_R;
  PolarizationCurrentOffsets->S = pHandle->Offset_I_S;
  PolarizationCurrentOffsets->T = pHandle->Offset_I_T;

  return;
} 

/**
  * @brief  Gets phase voltage and currents offset measurements.
  *         In this case, auxiliary measurements is related to
  *         potentiometer/throttle
  * @param  pHdl: handler of the current instance of the PWM component
  * @param  PolarizationOffsets phase current and voltage measured offsets
  */
void PWMC_GetVoltageOffsets_M1( PWMC_Handle_M1_t * pHandle, Voltages_Urst_t * PolarizationVoltageOffsets )
{
  PolarizationVoltageOffsets->R = pHandle->_Super.Offset_U_R;
  PolarizationVoltageOffsets->S = pHandle->_Super.Offset_U_S;
  PolarizationVoltageOffsets->T = pHandle->_Super.Offset_U_T;

  return;
} 

/**
  * @brief  Sets phase voltage and currents offset measurements.
  * @param  pHdl: handler of the current instance of the PWM component
  * @param  PolarizationOffsets phase current and voltage offsets
  *         to be set
  */
void PWMC_SetCurrentOffsets_M1( PWMC_Handle_M1_t * pHandle, Currents_Irst_t * PolarizationCurrentOffsets )
{
  pHandle->Offset_I_R = PolarizationCurrentOffsets->R;
  pHandle->Offset_I_S = PolarizationCurrentOffsets->S;
  pHandle->Offset_I_T = PolarizationCurrentOffsets->T;

  /* To skip offsets measurements */
  pHandle->_Super.isMeasuringOffset = false;

  return;
}


/**
  * @brief  Sets phase voltage and currents offset measurements.
  * @param  pHdl: handler of the current instance of the PWM component
  * @param  PolarizationOffsets phase current and voltage offsets
  *         to be set
  */
void PWMC_ClearCurrentOffsets_M1( PWMC_Handle_M1_t * pHandle)
{
  pHandle->Offset_I_R = 0UL;
  pHandle->Offset_I_S = 0UL;
  pHandle->Offset_I_T = 0UL;

  /* To skip offsets measurements */
  pHandle->_Super.isMeasuringOffset = false;

  return;
}


static void PWMC_ADC_enable(ADC_TypeDef *ADCx)
{
  if (0 == LL_ADC_IsEnabled(ADCx))
  {
    /* - Exit from deep-power-down mode */
    LL_ADC_DisableDeepPowerDown(ADCx);
  
    if ( LL_ADC_IsInternalRegulatorEnabled(ADCx) == 0u)
    {
      /* Enable ADC internal voltage regulator */
      LL_ADC_EnableInternalRegulator(ADCx);
  
      /* Wait for Regulator Startup time, once for both */
      /* Note: Variable divided by 2 to compensate partially              */
      /*       CPU processing cycles, scaling in us split to not          */
      /*       exceed 32 bits register capacity and handle low frequency. */
      volatile uint32_t wait_loop_index = ((LL_ADC_DELAY_INTERNAL_REGUL_STAB_US / 10UL) * (SystemCoreClock / (100000UL * 2UL)));
      while(wait_loop_index != 0UL)
      {
        wait_loop_index--;
      }
    
      LL_ADC_StartCalibration( ADCx, LL_ADC_IN_SINGLE_ENDED );
      while ( LL_ADC_IsCalibrationOnGoing( ADCx) == 1u)
      {}
      while (  LL_ADC_IsActiveFlag_ADRDY( ADCx ) == 0u)
      {
        LL_ADC_Enable(  ADCx );
      }
    }
  }
}


/**
  * @brief  Switches PWM generation off, inactivating the outputs.
  * @param  pHandle Handle on the target instance of the PWMC component
  */
__weak void PWMC_SwitchOffPWM( PWMC_Handle_t * pHandle )
{
  TIM_TypeDef * TIMx = pHandle->TIMx;

  pHandle->TurnOnLowSidesAction = false;
  
  /* Main PWM Output Disable */
  LL_TIM_CC_DisableChannel(TIMx, TIMxCCER_MASK_CH123);    
  LL_TIM_DisableAllOutputs( TIMx );

  if ( pHandle->BrakeActionLock == true )
  {
  }
  else
  {
    if ( ( pHandle->LowSideOutputs ) == ES_GPIO )
    {
      LL_GPIO_ResetOutputPin( pHandle->pwm_en_u_port, pHandle->pwm_en_u_pin );
      LL_GPIO_ResetOutputPin( pHandle->pwm_en_v_port, pHandle->pwm_en_v_pin );
      LL_GPIO_ResetOutputPin( pHandle->pwm_en_w_port, pHandle->pwm_en_w_pin );
    }
  }
  pHandle->isShorting = false;
}

/**
  * @brief  Switches PWM generation on
  * @param  pHandle Handle on the target instance of the PWMC component
  */
__weak void PWMC_SwitchOnPWM( PWMC_Handle_t * pHandle )
{
  pHandle->TurnOnLowSidesAction = false;
  pHandle->isShorting = false;
  // Do not update duty when switching on PWM, to allow flying start

  PWMC_EnablePWM(pHandle);
}

/**
  * @brief  Shorts the motor by forcing 0% duty on all phases
  * @param  pHdl: handler of the current instance of the PWM component
  */
void PWMC_PwmShort( PWMC_Handle_t * pHandle, uint32_t ticks )
{
  TIM_TypeDef * TIMx = pHandle->TIMx;
  /* Set PWM to shorted mode */
  pHandle->isShorting = true;

  // Write the shorted duty to the timer compare registers
  /* Force fixed duty on all channels, shorting the motor windings */  
  LL_TIM_OC_SetCompareCH1 ( TIMx, ticks );
  LL_TIM_OC_SetCompareCH2 ( TIMx, ticks );
  LL_TIM_OC_SetCompareCH3 ( TIMx, ticks );

  PWMC_EnablePWM(pHandle);
} 

/**
  * @brief  Enables PWM output
  * @param  pHdl: handler of the current instance of the PWM component
  */
static void PWMC_EnablePWM( PWMC_Handle_t * pHandle )
{
  TIM_TypeDef * TIMx = pHandle->TIMx;

  /* Main PWM Output Enable */  
  LL_TIM_CC_EnableChannel(TIMx, TIMxCCER_MASK_CH123);  
  LL_TIM_GenerateEvent(TIMx, LL_TIM_SW_EVENT_COM);
  LL_TIM_EnableAllOutputs ( TIMx );


  if ( ( pHandle->LowSideOutputs ) == ES_GPIO )
  {
    if ( ( TIMx->CCER & TIMxCCER_MASK_CH123 ) != 0u )
    {
      LL_GPIO_SetOutputPin( pHandle->pwm_en_u_port, pHandle->pwm_en_u_pin );
      LL_GPIO_SetOutputPin( pHandle->pwm_en_v_port, pHandle->pwm_en_v_pin );
      LL_GPIO_SetOutputPin( pHandle->pwm_en_w_port, pHandle->pwm_en_w_pin );
    }
    else
    {
      /* It is executed during calibration phase the EN signal shall stay off */
      LL_GPIO_ResetOutputPin( pHandle->pwm_en_u_port, pHandle->pwm_en_u_pin );
      LL_GPIO_ResetOutputPin( pHandle->pwm_en_v_port, pHandle->pwm_en_v_pin );
      LL_GPIO_ResetOutputPin( pHandle->pwm_en_w_port, pHandle->pwm_en_w_pin );
    }
  }
}

/**
  * @brief  Calibrates ADC current conversions by reading the offset voltage
  *         present on ADC pins when no motor current is flowing in.
  *
  * This function should be called before each motor start-up.
  *
  * @param  pHandle Handle on the target instance of the PWMC component
  * @param  action Can be #CRC_START to initialize the offset calibration or
  *         #CRC_EXEC to execute the offset calibration.
  * @retval bool true if the current calibration has been completed, false if it is
  *         still ongoing.
  */
__weak bool PWMC_CurrentReadingCalibr( PWMC_Handle_t * pHandle, CRCAction_t action )
{
  TIM_TypeDef * TIMx = pHandle->TIMx;
  bool retVal = false;

  if ( pHandle->OffCalibrWaitTicks == 0u )
  {
    /* Calibration time set to zero, cannot perform offset measurement */

    /* Switch off the PWM, safe default */
    PWMC_SwitchOffPWM( pHandle );

    /* Keep returning false, so the state machine cannot progress, safe default */
    retVal = false;
  }

  if ( action == CRC_START )
  {
    /* Begin the offset measurement process */

    /* Initialize counter, which counts down to zero */
    pHandle->OffCalibrWaitTimeCounter = pHandle->OffCalibrWaitTicks;

    /* Perform some essential PWM preparation steps */
    LL_TIM_OC_SetCompareCH1(TIMx, ((uint32_t) pHandle->Half_PWMPeriod / (uint32_t) 2));
    LL_TIM_OC_SetCompareCH2(TIMx, ((uint32_t) pHandle->Half_PWMPeriod / (uint32_t) 2));
    LL_TIM_OC_SetCompareCH3(TIMx, ((uint32_t) pHandle->Half_PWMPeriod / (uint32_t) 2));

    /* It re-enable drive of TIMx CHy and CHyN by TIMx CHyRef*/
    LL_TIM_CC_EnableChannel(TIMx, TIMxCCER_MASK_CH123);
    LL_TIM_GenerateEvent(TIMx, LL_TIM_SW_EVENT_COM);

    /* Set sampling mode to Offset mode. This implies PWM duty is held at 50% and
     * the read-samples function filters the signal into the offset variables */
    pHandle->isMeasuringOffset = true;

    PWMC_SwitchOnPWM( pHandle );
  }
  else if ( action == CRC_EXEC )
  {
    if ( pHandle->OffCalibrWaitTimeCounter > 0u ) pHandle->OffCalibrWaitTimeCounter--;

    if ( pHandle->OffCalibrWaitTimeCounter == 0u )
    {
      /* PWM is switched off first, since the next step allows FOC to control the PWM signal,
       * and it does not contain reliable values at this stage */
      PWMC_SwitchOffPWM( pHandle );

      /* Finish offset measurement mode by using the filtered values as the offsets from now on.
       * PWM is no longer forced to 50% duty 
       *  Sampling mode back to normal. Normal PWM function, normal sample reading */
      pHandle->isMeasuringOffset = false;

      /* Tell caller offset calibration is done */
      retVal = true;
    }
  }
  return retVal;
}

/**
 * @brief  Returns the PWM control status
 * @param  pHandle Handle on the target instance of the PWMC component
 * @retval bool PWM control status;
 *         - true: PWM are in control
 *         - false: PWM are not in control (e.g switched off, forced)
 */
bool PWMC_IsInPwmControl( PWMC_Handle_t * pHandle )
{

  TIM_TypeDef * TIMx = pHandle->TIMx;
  bool retval = false;
      
  // PWM output must be enabled
  if (!LL_TIM_IsEnabledAllOutputs(TIMx) || (pHandle->isShorting == true) || (pHandle->isMeasuringOffset == true)) 
    {
      retval = false;
    }
    else
    {
      retval = true;
    }
    
  return retval;
}

/**
 * @brief  Returns PWM enabling status
 * @param  pHandle Handle on the target instance of the PWMC component
 * @retval bool PWM control status;
 *         - true: PWM outputs are enabled
 *         - false: PWM outputs are disabled
 */
bool PWMC_IsPwmEnabled( PWMC_Handle_t * pHandle )
{
  TIM_TypeDef * TIMx = pHandle->TIMx;
  return LL_TIM_IsEnabledAllOutputs(TIMx);
}

static void PWMC_TIM_enable(TIM_TypeDef *TIMx)
{
  uint32_t Brk2Timeout = 1000;

  /* disable main TIM counter to ensure
  * a synchronous start by TIM2 trigger */
  LL_TIM_DisableCounter( TIMx );

  LL_TIM_CC_EnablePreload( TIMx );

  LL_TIM_ClearFlag_BRK( TIMx ); /* Not used */

  while ((LL_TIM_IsActiveFlag_BRK2 (TIMx) == 1u) && (Brk2Timeout != 0u) )
    {
      LL_TIM_ClearFlag_BRK2( TIMx );
      Brk2Timeout--;
    }
  LL_TIM_EnableIT_BRK( TIMx );

}

#if defined (CCMRAM)
#if defined (__ICCARM__)
#pragma location = ".ccmram"
#elif defined (__CC_ARM) || defined(__GNUC__)
__attribute__((section(".ccmram")))
#endif
#endif
/*
  * @brief  Manages HW overcurrent protection.
  *
  * @param  pHandle: Handler of the current instance of the PWM component.
  */
__weak void *PWMC_OCP_Handler(PWMC_Handle_t *pHandle)
{
  void *tempPointer; //cstat !MISRAC2012-Rule-8.13
#ifdef NULL_PTR_CHECK_PWR_CUR_FDB
  if (MC_NULL == pHandle)
  {
    tempPointer = MC_NULL;
  }
  else
  {
#endif
    /* Hardware break removes MOE immediately. Also force the complete software
       shutdown path so that all six PWM channels remain disabled after IRQ. */
    PWMC_SwitchOffPWM(pHandle);
    pHandle->OverCurrentFlag = true;
    tempPointer = &(pHandle->Motor);
#ifdef NULL_PTR_CHECK_PWR_CUR_FDB
  }
#endif
  return (tempPointer);
}

#if defined (CCMRAM)
#if defined (__ICCARM__)
#pragma location = ".ccmram"
#elif defined (__CC_ARM) || defined(__GNUC__)
__attribute__((section(".ccmram")))
#endif
#endif
/*
  * @brief  manages driver protection.
  *
  * @param  pHandle: Handler of the current instance of the PWM component.
  */
__weak void *PWMC_DP_Handler(PWMC_Handle_t *pHandle)
{
  void *tempPointer; //cstat !MISRAC2012-Rule-8.13
#ifdef NULL_PTR_CHECK_PWR_CUR_FDB
  if (MC_NULL == pHandle)
  {
    tempPointer = MC_NULL;
  }
  else
  {
#endif
    /* Keep the outputs off even if the break flag is later cleared. */
    PWMC_SwitchOffPWM(pHandle);
    pHandle->driverProtectionFlag = true;
    tempPointer = &(pHandle->Motor);
#ifdef NULL_PTR_CHECK_PWR_CUR_FDB
  }
#endif
  return (tempPointer);
}

#if defined (CCMRAM)
#if defined (__ICCARM__)
#pragma location = ".ccmram"
#elif defined (__CC_ARM) || defined(__GNUC__)
__attribute__((section(".ccmram")))
#endif
#endif
/*
  * @brief  Manages HW overvoltage protection.
  *
  * @param  pHandle: Handler of the current instance of the PWM component.
  *         TIMx: timer used for PWM generation
  */
__weak void *PWMC_OVP_Handler(PWMC_Handle_t *pHandle, TIM_TypeDef *TIMx)
{
  void *tempPointer; //cstat !MISRAC2012-Rule-8.13
#ifdef NULL_PTR_CHECK_PWR_CUR_FDB
  if (MC_NULL == pHandle)
  {
    tempPointer = MC_NULL;
  }
  else
  {
#endif
    TIMx->BDTR |= LL_TIM_OSSI_ENABLE;
    pHandle->OverVoltageFlag = true;
    pHandle->BrakeActionLock = true;
    tempPointer = &(pHandle->Motor);
#ifdef NULL_PTR_CHECK_PWR_CUR_FDB
  }
#endif
  return (tempPointer);
}

/*
  * @brief  Checks if an overcurrent occurred since last call.
  *
  * @param  pHdl: Handler of the current instance of the PWM component.
  * @retval uint16_t Returns #MC_OVER_CURR if an overcurrent has been
  *                  detected since last method call, #MC_NO_FAULTS otherwise.
  */
__weak uint16_t PWMC_IsFaultOccurred(PWMC_Handle_t *pHandle)
{
  uint16_t retVal = MC_NO_FAULTS;

  if (true == pHandle->OverVoltageFlag)
  {
    retVal = MC_OVER_VOLT;
    pHandle->OverVoltageFlag = false;
  }
  else
  {
    /* Nothing to do */
  }

  if (true == pHandle->OverCurrentFlag)
  {
    retVal |= MC_OVER_CURR;
    pHandle->OverCurrentFlag = false;
  }
  else
  {
    /* Nothing to do */
  }
  if (true == pHandle->driverProtectionFlag)
  {
    retVal |= MC_DP_FAULT;
    pHandle->driverProtectionFlag = false;
  }
  else
  {
    /* Nothing to do */
  }

  return (retVal);
}

  /**
  * @}
  */

/**
  * @}
  */

/************************ (C) COPYRIGHT 2026 STMicroelectronics *****END OF FILE****/
