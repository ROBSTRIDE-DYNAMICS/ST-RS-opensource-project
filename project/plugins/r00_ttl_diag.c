#include "r00_ttl_diag.h"

#include <inttypes.h>
#include <stdio.h>

#include "../board_pins.h"
#include "../Encoder/encoder_feedback.h"
#include "../Encoder/r00_encoders.h"
#include "mc_config.h"
#include "stm32c5xx_ll_usart.h"
#include "user_app_threeloop.h"

#define TTL_DIAG_PERIOD_MS 250U
#define TTL_PHASE_U_PERIOD_MS 10U
#define TTL_ENCODER_PERIOD_MS 50U

static uint32_t sLastFrameCycles;
static uint32_t sLastPhaseUCycles;
static uint32_t sLastEncoderCycles;
static char sFrame[512];
static size_t sFrameLength;
static size_t sFrameOffset;

void R00_TtlDiag_Init(void)
{
  /* HAL_UART_SetConfig leaves USART1 disabled until transmission starts. */
  LL_USART_Enable(USART1);
}

static int R00_TtlDiag_FormatPhaseU(uint32_t nowCycles)
{
  const uint32_t irqMask = __get_PRIMASK();
  __disable_irq();
  /* ADC1 injected rank 1 is U. Read its latest result without retriggering ADC1. */
  const uint32_t rawU = ADC1->JDR[0];
  const int32_t phaseU = FOCVars[M1].Irst_pu.R;
  const bool valid = (gUserApp[0].state == APP_STATE_RUN) &&
                     PWMC_IsPwmEnabled(&PWM_Handle_M1._Super) && PWM_Handle_M1.reconPrevious.validR;
  __set_PRIMASK(irqMask);

  return snprintf(sFrame, sizeof(sFrame),
                  "R00U cycle=%" PRIu32 " hz=%" PRIu32 " adc16=%" PRIu32
                  " q30=%" PRId32 " valid=%u\r\n",
                  nowCycles, SystemCoreClock, rawU, phaseU, (unsigned int)valid);
}

static int R00_TtlDiag_FormatEncoder(void)
{
  r00_foc_encoder_sample_t sample;
  R00_Encoders_CopyFocSample(&sample);
  return snprintf(sFrame, sizeof(sFrame),
                  "R00E %" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%u,%u,"
                  "%" PRIu32 ",%u,%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ","
                  "%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%u,%u\r\n",
                  sample.foc_cycles, SystemCoreClock, sample.sequence, sample.age_cycles,
                  (unsigned int)sample.valid, (unsigned int)sample.tracking, sample.segment,
                  (unsigned int)sample.raw_angle, sample.vss_angle_q30, sample.rotor_count,
                  sample.vss_count, sample.missed, sample.spi_errors, sample.parity_errors,
                  sample.sensor_frame_errors, (unsigned int)sample.diagnostic,
                  (unsigned int)FOCVars[M1].polePairs);
}

static int R00_TtlDiag_FormatStatus(void)
{
  /* Capture the motor task and ISR data together before formatting the line. */
  const uint32_t irqMask = __get_PRIMASK();
  __disable_irq();
  const UserApp_t app = gUserApp[0];
  const unsigned int pwmEnabled = PWMC_IsPwmEnabled(&PWM_Handle_M1._Super);
  const Drive101_Diag_t drive = gDrive101Diag;
  const uint16_t raw = VbusRegConv_M1.data;
  const uint16_t average = BusVoltageSensor_M1._Super.AvBusVoltage_d;
  const uint32_t adc1Pcsel = ADC1->PCSEL;
  const uint32_t adc2Pcsel = ADC2->PCSEL;
  const unsigned int nFaultHigh = LL_GPIO_IsInputPinSet(GPIOB, FAULT_BKIN_PIN) != 0U;
  __set_PRIMASK(irqMask);

  return snprintf(
      sFrame, sizeof(sFrame),
      "R00 tick_ms=%" PRIu32 " adc16=%u avg16=%u bus_V=%u pcsel1=0x%" PRIx32
      " pcsel2=0x%" PRIx32 " state=%u run=%u pwm=%u fault=0x%" PRIx32
      " latched=0x%" PRIx32 " nfault=%u wake_end=%" PRIu32 " wake_cycles=%" PRIu32
      " wake_nfault=%" PRIu32
      " break_seq=%" PRIu32 " break_count=%" PRIu32 " break_cycle=%" PRIu32
      " break_gpio=0x%" PRIx32 " break_state=%" PRIu32 " dur_seq=%" PRIu32
      " dur_count=%" PRIu32 " dur_cycle=%" PRIu32 " dur_foc_cycles=%" PRIu32
      " dur_state=%" PRIu32 "\r\n",
      HAL_GetTick(), (unsigned int)raw, (unsigned int)average, (unsigned int)app.busVoltage_V,
      adc1Pcsel, adc2Pcsel, (unsigned int)app.state, (unsigned int)app.EnableRun,
      pwmEnabled, app.currentFaults, app.occurredFaults, nFaultHigh,
      drive.wakeEndCycles, drive.wakeElapsedCycles, drive.wakeEndNfaultHigh, drive.breakSequence,
      drive.breakCount, drive.breakCycles, drive.breakGpioIdr, drive.breakMcState,
      drive.durationSequence, drive.durationCount, drive.durationCycles,
      drive.durationFocCycles, drive.durationMcState);
}

void R00_TtlDiag_Poll(void)
{
  if (sFrameOffset < sFrameLength)
  {
    /* Send at most one byte per main-loop pass and never wait on USART1. */
    if (LL_USART_IsActiveFlag_TXE_TXFNF(USART1) != 0U)
    {
      LL_USART_TransmitData8(USART1, (uint8_t)sFrame[sFrameOffset]);
      ++sFrameOffset;
    }
    return;
  }

  const uint32_t nowCycles = DWT->CYCCNT;
  const uint32_t cyclesPerMs = SystemCoreClock / 1000U;
  int length;
  if ((nowCycles - sLastFrameCycles) >= cyclesPerMs * TTL_DIAG_PERIOD_MS)
  {
    sLastFrameCycles = nowCycles;
    length = R00_TtlDiag_FormatStatus();
  }
  else if ((nowCycles - sLastEncoderCycles) >= cyclesPerMs * TTL_ENCODER_PERIOD_MS)
  {
    sLastEncoderCycles = nowCycles;
    length = R00_TtlDiag_FormatEncoder();
  }
  else if ((nowCycles - sLastPhaseUCycles) >= cyclesPerMs * TTL_PHASE_U_PERIOD_MS)
  {
    sLastPhaseUCycles = nowCycles;
    length = R00_TtlDiag_FormatPhaseU(nowCycles);
  }
  else
  {
    return;
  }

  if ((length > 0) && ((size_t)length < sizeof(sFrame)))
  {
    sFrameOffset = 0U;
    sFrameLength = (size_t)length;
  }
}
