#include "encoder_feedback.h"
#include "encoder_config.h"
#include "encoder_alignment_flash.h"
#include "encoder_speed_math.h"
#include "encoder_output.h"
#include "r00_encoders.h"
#include "mc_config.h"
#include "drive_parameters.h"
#include "parameters_conversion.h"
#include "stm32c5xx_ll_bus.h"
#include "stm32c5xx_ll_tim.h"

volatile int32_t gRotorElectricalSpeed_pu;
volatile uint32_t gFocExecutionCycles, gFocExecutionCyclesMax;
volatile uint32_t gEncoderFocSampleTimestampCycles;
volatile uint32_t gEncoderFocRawAngle, gEncoderFocSequence;
volatile uint32_t gEncoderFocSampleAgeCycles, gEncoderFocSampleAgeCyclesMax;
volatile Drive101_Diag_t gDrive101Diag;

static volatile uint32_t r00RotorOffsetQ30;
static volatile int8_t r00RotorDirection;
static bool r00RestoreAllowed = true;
static volatile uint32_t r00PreviousSampleCycles;
static uint16_t r00PreviousAngle;
static bool r00SpeedSeeded;
static volatile bool r00SpeedValid;
static const fixp30_t r00SpeedAlpha = FIXP30(1000.0f /
    (1000.0f + R00_U600_SPEED_FILTER_TAU_MS * SPEED_LOOP_FREQUENCY_HZ_M1));

static uint32_t r00_directed_angle(uint16_t rawU16, int8_t direction)
{
  const uint32_t angle = (uint32_t)rawU16 << 14U;
  return direction < 0 ? 0U - angle : angle;
}

int8_t R00_RotorDirection(void)
{
  return r00RotorDirection;
}

void R00_RotorSetAlignment(uint16_t rawU16, uint32_t mechanicalQ30, int8_t direction)
{
  /* The caller holds the same critical section as the verified sample and EncAligned. */
  r00RotorOffsetQ30 = (mechanicalQ30 - r00_directed_angle(rawU16, direction)) & 0x3FFFFFFFU;
  r00RotorDirection = direction;
  r00SpeedSeeded = false;
  r00SpeedValid = false;
  gRotorElectricalSpeed_pu = 0;
  ENCODER_M1._Super.ElSpeed = ENCODER_M1._Super.ElSpeedLP = 0;
}

void R00_RotorUpdateFeedback(void)
{
  uint16_t raw;
  uint32_t sampled;
  const int8_t direction = r00RotorDirection;
  const bool fresh = R00_Encoders_RotorSample(&raw, &sampled);
  if (fresh)
  {
    encoder_motor_position_update(raw, sampled, SystemCoreClock);
  }
  const bool aligned = fresh && direction != 0 && EncAlignCtrl_M1.EncAligned;
  fixp30_t filtered = 0;
  bool valid = false;
  if (aligned && r00SpeedSeeded)
  {
    const int32_t delta = (int32_t)(((uint32_t)raw - r00PreviousAngle + 32768U) & 65535U) - 32768;
    const uint32_t previousCycles = r00PreviousSampleCycles;
    const fixp30_t previousSpeed = gRotorElectricalSpeed_pu;
    valid = encoder_speed_calculate(delta * direction * 16384L,
        sampled - previousCycles, SystemCoreClock, ENCODER_M1.bElToMecRatio,
        (uint32_t)FREQUENCY_SCALE_M1, previousSpeed, r00SpeedAlpha, &filtered);
  }
  const uint32_t mask = __get_PRIMASK();
  __disable_irq();
  if (aligned)
  {
    r00PreviousAngle = raw;
    r00PreviousSampleCycles = sampled;
  }
  r00SpeedSeeded = aligned;
  r00SpeedValid = valid && EncAlignCtrl_M1.EncAligned;
  gRotorElectricalSpeed_pu = r00SpeedValid ? filtered : 0;
  __set_PRIMASK(mask);
}

bool R00_RotorReady(void)
{
  return R00_Encoders_RotorSample(NULL, NULL);
}

bool R00_RotorSpeedReady(void)
{
  const uint32_t sampled = r00PreviousSampleCycles;
  const uint32_t now = DWT->CYCCNT;
  return r00SpeedValid && EncAlignCtrl_M1.EncAligned && R00_RotorReady() &&
         (now - sampled) < 3U * (SystemCoreClock / 1000U);
}

void R00_Encoders_StartTim2Scheduler(void)
{
  uint32_t triggerOutput;

  LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_TIM2);
  NVIC_DisableIRQ(TIM2_IRQn);
  LL_TIM_DisableCounter(TIM2);
  LL_TIM_DisableIT_UPDATE(TIM2);
  LL_TIM_DisableIT_CC1(TIM2);
  LL_TIM_SetClockSource(TIM2, LL_TIM_CLK_INTERNAL);
  LL_TIM_SetCounterMode(TIM2, LL_TIM_COUNTERMODE_UP);
  LL_TIM_SetPrescaler(TIM2, 0U);
  LL_TIM_SetAutoReload(TIM2, (uint32_t)PWM_PERIOD_CYCLES_M1 - 1U);
  LL_TIM_CC_DisableChannel(TIM2, LL_TIM_CHANNEL_CH1);
  LL_TIM_OC_SetMode(TIM2, LL_TIM_CHANNEL_CH1, LL_TIM_OCMODE_FROZEN);
  LL_TIM_OC_SetCompareCH1(TIM2, ENCODER_TIM2_COMPARE_TICKS);
  LL_TIM_SetCounter(TIM2, 0U);


  /* TIM1 is configured as an ITR2 trigger slave. Keep the generated startup
   * pulse, then restore TIM2 TRGO so periodic updates do not retrigger TIM1. */
  triggerOutput = TIM2->CR2 & TIM_CR2_MMS;
  LL_TIM_SetTriggerOutput(TIM2, LL_TIM_TRGO_UPDATE);
  LL_TIM_ClearFlag_UPDATE(TIM2);
  LL_TIM_ClearFlag_CC1(TIM2);
  NVIC_ClearPendingIRQ(TIM2_IRQn);
  LL_TIM_EnableCounter(TIM2);
  LL_TIM_GenerateEvent_UPDATE(TIM2);
  LL_TIM_SetTriggerOutput(TIM2, triggerOutput);
}

void ENC_Init(ENCODER_Handle_t *pHandle, FLASH_Params_t const *flashParams)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  encoder_motor_position_init();
  gEncoderFocSampleTimestampCycles = 0U;
  gEncoderFocRawAngle = 0U;
  gEncoderFocSequence = 0U;
  gEncoderFocSampleAgeCycles = 0U;
  gEncoderFocSampleAgeCyclesMax = 0U;
  pHandle->_Super.ElSpeed = pHandle->_Super.ElSpeedLP = 0;
  FIXPSCALED_floatToFIXPscaled(flashParams->motor.polePairs * pHandle->isrFreq_Hz /
                             flashParams->scale.frequency, &pHandle->speed_gain);
}

fixp30_t ENC_CalcAngle(ENCODER_Handle_t *pHandle)
{
  /* ADC owns this snapshot. FOC supervision checks freshness before using it. */
  if (gR00FocEncoder.valid)
  {
    const uint16_t raw = (uint16_t)(gR00FocEncoder.raw_angle << 2U);
    const int8_t direction = r00RotorDirection;
    const uint32_t offset = r00RotorOffsetQ30;
    const uint32_t mechanical = (r00_directed_angle(raw, direction) + offset) & 0x3FFFFFFFU;
    pHandle->MecAngle = (fixp30_t)mechanical;
    pHandle->_Super.ElAngle = (fixp30_t)((mechanical * pHandle->bElToMecRatio) & 0x3FFFFFFFU);
    pHandle->_Super.ElSpeedLP = pHandle->_Super.ElSpeed = gRotorElectricalSpeed_pu;
    gEncoderFocSampleTimestampCycles = gR00FocEncoder.sample_cycles;
    gEncoderFocRawAngle = raw;
    gEncoderFocSequence = gR00FocEncoder.sequence;
    const uint32_t age = gR00FocEncoder.age_cycles;
    gEncoderFocSampleAgeCycles = age;
    if (age > gEncoderFocSampleAgeCyclesMax) gEncoderFocSampleAgeCyclesMax = age;
  }
  return pHandle->_Super.ElAngle;
}

uint32_t R00_RotorMechanicalOffsetQ30(void)
{
  return r00RotorOffsetQ30;
}

uint32_t R00_RotorElectricalOffsetQ30(void)
{
  return (r00RotorOffsetQ30 * ENCODER_M1.bElToMecRatio) & 0x3FFFFFFFU;
}

void ENC_SetMecAngle(ENCODER_Handle_t *pHandle, fixp30_t MecAngle_pu)
{
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  uint16_t raw;
  if (r00RotorDirection != 0 && R00_Encoders_RotorSample(&raw, NULL))
    R00_RotorSetAlignment(raw, (uint32_t)MecAngle_pu, r00RotorDirection);
  (void)pHandle;
  if (primask == 0U) __enable_irq();
}

void R00_RotorClearAlignment(void)
{
  const uint32_t key = __get_PRIMASK();
  __disable_irq();
  EncAlignCtrl_M1.EncAligned = false;
  r00RestoreAllowed = false;
  r00RotorOffsetQ30 = 0U;
  /* The last verified direction still applies to the joint coordinate during realignment. */
  r00SpeedSeeded = r00SpeedValid = false;
  gRotorElectricalSpeed_pu = 0;
  __set_PRIMASK(key);
}

bool R00_RotorRestoreAlignment(void)
{
  const uint32_t mask = __get_PRIMASK();
  __disable_irq();
  if (R00_RotorReady() && !EncAlignCtrl_M1.EncAligned && r00RestoreAllowed)
  {
    uint32_t offset;
    int8_t direction;
    if (encoder_alignment_flash_u600(&offset, &direction))
    {
      R00_RotorSetAlignment(0U, offset, direction);
      EncAlignCtrl_M1.EncAligned = true;
    }
  }
  const bool aligned = EncAlignCtrl_M1.EncAligned && R00_RotorReady();
  __set_PRIMASK(mask);
  return aligned;
}
