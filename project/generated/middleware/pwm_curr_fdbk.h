
/**
  ******************************************************************************
  * @file    pwm_curr_fdbk.h
  * @author  Motor Control SDK Team, ST Microelectronics
  * @brief   This file contains all definitions and functions prototypes for the
  *          PWM & Current Feedback component of the Motor Control SDK.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef PWMNCURRFDBK_H
#define PWMNCURRFDBK_H

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

/* Includes ------------------------------------------------------------------*/
#include "mc_type.h"
#include "mc_math.h"
#include "flash_parameters.h"
/** @addtogroup MCSDK
  * @{
  */

/** @addtogroup pwm_curr_fdbk
  * @{
  */

/* Exported defines ------------------------------------------------------------*/
#define ADC_FIXPFMT (16) /*!< @brief ADC fixp format */
#define NB_SECTOR  6U
#define SECTOR_1  0U
#define SECTOR_2  1U
#define SECTOR_3  2U
#define SECTOR_4  3U
#define SECTOR_5  4U
#define SECTOR_6  5U
#define IA_OK 0x01U
#define IB_OK 0x02U
#define IC_OK 0x04U
#define PHASE_A 0U
#define PHASE_B 1U
#define PHASE_C 2U
#define DMA_BUFFERS (2) 


  

#define CFG_TRANSFER (LL_DMA_DEST_ALLOCATED_PORT1|\
                      LL_DMA_DEST_ADDR_INCREMENTED|\
                      LL_DMA_DEST_DATA_WIDTH_HALFWORD|\
                      LL_DMA_SRC_ADDR_FIXED|\
                      LL_DMA_SRC_DATA_WIDTH_HALFWORD)

#define CFG_UPDATE_LLI (LL_DMA_UPDATE_CDAR |  LL_DMA_UPDATE_CLLR) 


/* Exported types ------------------------------------------------------------*/

/** @brief PWM & Current Sensing component handle type */
  
      
typedef struct PWMC_R3_Handle PWMC_Handle_M1_t;  
typedef struct PWMC_Handle PWMC_Handle_t;

/**
  * @brief This structure is used to handle the data of an instance of the PWM & Current Feedback component
  *
  */
struct PWMC_Handle
{
  TIM_TypeDef                *TIMx;
  uint32_t JSQR[3];
  const scaleFlashParams_t   *pScaling;  
  GPIO_TypeDef               *pwm_en_u_port;                   /*!< @brief Channel 1N (low side) GPIO output */
  GPIO_TypeDef               *pwm_en_v_port;                   /*!< @brief Channel 2N (low side) GPIO output*/
  GPIO_TypeDef               *pwm_en_w_port;                   /*!< @brief Channel 3N (low side)  GPIO output */
  FIXP_scaled_t              duty_sf;                          /*!< @brief Scale factor of QuarterPeriodCnt */  
  fixp30_t                   softOvercurrentTripLevel_pu;      /*!< @brief software overcurrent trip limit*/ 
  fixp31_t                   wPhaseOffsetFilterConst;
  fixp30_t                   phaseCurrReadingFactor;           /*!< @brief factor to convert ADC reading to pu current */
  fixp30_t                   phaseVoltReadingFactor;           /*!< @brief factor to convert ADC reading to pu voltage */
  int32_t                    Offset_U_R;                       /*!< @brief R phase current offset */
  int32_t                    Offset_U_S;                       /*!< @brief S phase current offset */
  int32_t                    Offset_U_T;                       /*!< @brief T phase current offset */  
  uint16_t                   pwm_en_u_pin;                     /*!< @brief Channel 1N (low side) GPIO output pin */
  uint16_t                   pwm_en_v_pin;                     /*!< @brief Channel 2N (low side) GPIO output pin */
  uint16_t                   pwm_en_w_pin;                     /*!< @brief Channel 3N (low side)  GPIO output pin */
  uint16_t                   CntPhA;                           /*!< @brief PWM Duty cycle for phase A */
  uint16_t                   CntPhB;                           /*!< @brief PWM Duty cycle for phase B */
  uint16_t                   CntPhC;                           /*!< @brief PWM Duty cycle for phase C */
  uint16_t                   SWerror;                          /*!< @brief Contains status about SW error */
  uint16_t                   OffCalibrWaitTimeCounter;         /*!< @brief Counter to wait fixed time before motor
                                                                    current measurement offset calibration. */
  uint16_t                   OffCalibrWaitTicks;               /*!< @brief Wait time duration before current reading
                                                                *  calibration expressed in number of calls
                                                                *  of PWMC_CurrentReadingCalibr() with action
                                                                *  #CRC_EXEC */
  uint16_t                   QuarterPeriodCnt;                 /*!< @brief Quarter period. This is the compare value for 50% duty */
  uint16_t Half_PWMPeriod;                                     /*!< @brief Half PWM Period in timer clock counts */  
  LowSideOutputsFunction_t   LowSideOutputs;                   /*!< @brief Low side or enabling signals
                                                                    generation method are defined
                                                                    here.*/
  FOC_ModulationMode_e       modulationMode;
  uint8_t                    Motor;                            /*!< @brief Motor reference number */
  uint8_t                    readBuffer;
  bool                       isMeasuringOffset;                /*!< @brief true if offset measurement is on going, false otherwise  */
  bool                       isShorting;                       /*!< @brief true if low sides are shorted, false otherwise  */
  bool                       currentsamplingfault;             /*!< @brief current sampling fault. 
                                                                *  - true: only one current has been sampled. reconstruction is impossible 
                                                                *  - false: at least teo current have been sampled */ 
  bool                       OverCurrentFlag;                  /* This flag is set when an overcurrent occurs.*/
  bool                       OverVoltageFlag;                  /* This flag is set when an overvoltage occurs.*/
  bool                       driverProtectionFlag;             /* This flag is set when a driver protection occurs.*/  
  bool                       BrakeActionLock;                  /* This flag is set to avoid that brake action is interrupted.*/
  bool                       TurnOnLowSidesAction;             /*!< @brief true if TurnOnLowSides action is active, false otherwise. */

};

/**
  * @brief  Current reading calibration status definition
  */
typedef enum CRCAction
{
  CRC_START, /*!< @brief Initialize the current reading calibration.*/
  CRC_EXEC   /*!< @brief Execute the current reading calibration.*/
} CRCAction_t;


/**
* @brief This structure is used to handle an instance of the
* single shunt component.
*/
struct PWMC_R1_Handle
{
  PWMC_Handle_t _Super; /*!< @brief address of */
  int32_t Offset_I;
  uint8_t Sector;
  uint8_t iflag;
  uint16_t TMin;                           /*!< Minimum time after which the ADC is allowed to trigger a conversion. */
  uint16_t TSample;                        /*!< Sampling time expressed in number of TIM clocks. */
  uint16_t hTADConv;                       /*!< Time recquired for the ADC to perform a conversion after sampling. Expressed in number of TIM clocks. */
  uint16_t aShiftval[3];                   /*!< Shift value to be applied. */
  uint8_t   AlignFlag;                     /**< Phase current 0 is reliable, 1 is not. */
  Currents_Irst_t IEst;                    /**< Estimated @f$I_{c}@f$ based on averaged @f$ I_q @f$,@f$ I_d @f$ values and used when @f$I_{c}@f$ current is not available. */

};

/**
* @brief This structure is used to handle an instance of the
* three shunt pwm_curr_fdbk component.
*/
struct PWMC_R3_Handle
{
  PWMC_Handle_t _Super; /*!< @brief address of */
  int32_t Offset_I_R; /*!< @brief R phase current offset */
  int32_t Offset_I_S; /*!< @brief S phase current offset */
  int32_t Offset_I_T; /*!< @brief T phase current offset */
  uint32_t maxTicksCurrentReconstruction;
  CurrentReconstruction_t reconPrevious;
  bool currentsamplingfault;
  bool flagEnableCurrentReconstruction;
};

/**
* @brief This structure is used to handle an instance of the
* ICS pwm_curr_fdbk component.
*/
struct PWMC_ICS_Handle
{
  PWMC_Handle_t _Super; /*!< @brief address of */
  int32_t Offset_I_R; /*!< @brief R phase current offset */
  int32_t Offset_I_S; /*!< @brief S phase current offset */
  int32_t Offset_I_T; /*!< @brief T phase current offset */
};


void PWMC_Init_M1(PWMC_Handle_M1_t *pHandle, const scaleFlashParams_t *pScale);

uint16_t PWMC_GetPhaseCurrent_M1(PWMC_Handle_M1_t *pHandle, Currents_Irst_t *out);

void PWMC_GetPhaseVoltage_M1(PWMC_Handle_M1_t *pHandle, Voltages_Urst_t *Out);

uint16_t PWMC_SetPhaseDuty_M1( PWMC_Handle_M1_t * pHandle, Duty_Drst_t* In );

void PWMC_GetCurrentOffsets_M1( PWMC_Handle_M1_t * pHdl, Currents_Irst_t * PolarizationCurrentOffsets );

void PWMC_GetVoltageOffsets_M1( PWMC_Handle_M1_t * pHdl, Voltages_Urst_t * PolarizationVoltageOffsets );

void PWMC_SetCurrentOffsets_M1( PWMC_Handle_M1_t * pHandle, Currents_Irst_t * PolarizationCurrentOffsets );


void PWMC_ClearCurrentOffsets_M1( PWMC_Handle_M1_t * pHandle);




void PWMC_SwitchOffPWM( PWMC_Handle_t * pHandle );

void PWMC_SwitchOnPWM( PWMC_Handle_t * pHandle );

void PWMC_PwmShort( PWMC_Handle_t * pHdl, uint32_t ticks );

bool PWMC_CurrentReadingCalibr( PWMC_Handle_t * pHandle, CRCAction_t action );

bool PWMC_IsInPwmControl( PWMC_Handle_t * pHandle );

bool PWMC_IsPwmEnabled( PWMC_Handle_t * pHandle );

void *PWMC_OCP_Handler(PWMC_Handle_t *pHandle);

void *PWMC_DP_Handler(PWMC_Handle_t *pHandle);

void *PWMC_OVP_Handler(PWMC_Handle_t *pHandle, TIM_TypeDef *TIMx);

uint16_t PWMC_IsFaultOccurred(PWMC_Handle_t *pHandle);

static inline void PWMC_TurnOnLowSides( PWMC_Handle_t * pHdl )
{  
  PWMC_PwmShort(pHdl, 0UL);
}; 

static inline bool PWMC_GetTurnOnLowSidesAction( PWMC_Handle_t * pHdl )
{
  return pHdl->TurnOnLowSidesAction;
};

/**
  * @brief  Swaps DMA target buffer for all DMA involved in current and voltage reading.
  *         This routine is called when DMA transfer is complete in order to handle
  *         double buffering mechanism.
  * @param  bufferIndex index of the destination buffer
  */
static inline void PWMC_SwapDmaBuffer( PWMC_Handle_t * pHandle )
{
  pHandle->readBuffer ^= 1;
}

/**
  * @}
  */

/**
  * @}
  */

#ifdef __cplusplus
}
#endif /* __cpluplus */

#endif /* PWMNCURRFDBK_H */

/******************* (C) COPYRIGHT 2026 STMicroelectronics *****END OF FILE****/