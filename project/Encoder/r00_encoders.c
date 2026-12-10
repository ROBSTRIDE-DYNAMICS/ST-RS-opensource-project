#include "r00_encoders.h"

#include "../board_pins.h"
#include "../plugins/user_app_threeloop.h"
#include "encoder_config.h"
#include "mc_config.h"
#include "mx_spi1.h"
#include "stm32c5xx_ll_spi.h"
#include "stm32c5xx_ll_tim.h"

#define ENCODER_SAMPLE_HZ 100U
#define ENCODER_DIAGNOSTIC_HZ 10U
#define ENCODER_SPI_TIMEOUT_MS 1U
#define ENCODER_CS_DELAY_NS 500U
#define U600_SPI_BUDGET_US 18U
#define U600_FOC_MAX_AGE_US 30U
#define U600_MAG_ALARM_MASK 0x0C00U /* DIAAGC MAGH / MAGL remain visible in telemetry. */
#define U600_SPI_ERRORS (LL_SPI_FLAG_OVR | LL_SPI_FLAG_UDR | LL_SPI_FLAG_MODF)
#define U600_SPI_CLEAR (U600_SPI_ERRORS | LL_SPI_FLAG_EOT | LL_SPI_FLAG_TXTF | LL_SPI_FLAG_SUSP)

typedef struct
{
  hal_spi_handle_t *spi;
  hal_gpio_t cs_port;
  uint32_t cs_pin;
  as5047p_t device;
  uint32_t last_read_cycles;
  uint32_t last_diag_cycles;
} encoder_channel_t;

static encoder_channel_t channels[R00_ENCODER_COUNT];
static uint32_t cs_delay_cycles;
static uint32_t sample_interval;
static uint32_t diag_interval;
volatile as5047p_sample_t gR00Encoder[R00_ENCODER_COUNT];
volatile bool gR00EncoderPolling;
volatile bool gR00EncoderRunDiagEnable;
volatile r00_foc_encoder_sample_t gR00FocEncoder;

/* TIM2 owns SPI3 and writes these fields. ADC has higher priority than TIM2. */
static volatile struct
{
  uint32_t sequence;
  uint32_t sample_cycles;
  uint32_t spi_errors;
  uint32_t parity_errors;
  uint32_t sensor_frame_errors;
  uint16_t angle;
  uint16_t diagnostic;
  uint16_t magnitude;
  uint16_t error_flags;
  bool valid;
} u600;
static uint16_t pending_register = AS5047P_REG_NOP;
static bool u600_recover;
static uint32_t spi_budget_cycles;
static uint32_t foc_age_cycles;
static volatile bool u600_sync_enabled;

static void wait_cs_delay(void)
{
  const uint32_t start = DWT->CYCCNT;
  while ((uint32_t)(DWT->CYCCNT - start) < cs_delay_cycles)
  {
    /* PWM/ADC keeps running during the setup, hold and inter-frame delays. */
  }
}

/** @brief SPI3 mode 1 retains the board's 16-bit and 4.5 MHz configuration. */
static bool u600_transfer(uint16_t address, uint16_t *response, uint32_t start)
{
  const uint16_t command = as5047p_read_command(address);
  LL_SPI_ClearFlag(SPI3, U600_SPI_CLEAR);
  LL_SPI_SetTransferSize(SPI3, 1U);
  HAL_GPIO_WritePin(ENC_A_CS_PORT, ENC_A_CS_PIN, HAL_GPIO_PIN_RESET);
  wait_cs_delay();
  LL_SPI_Enable(SPI3);
  LL_SPI_TransmitData16(SPI3, command);
  LL_SPI_StartMasterTransfer(SPI3);

  uint32_t status;
  do
  {
    status = SPI3->SR;
    if ((status & U600_SPI_ERRORS) != 0U) break;
    if ((status & (LL_SPI_FLAG_EOT | LL_SPI_FLAG_RXP)) == (LL_SPI_FLAG_EOT | LL_SPI_FLAG_RXP)) break;
  } while ((DWT->CYCCNT - start) < spi_budget_cycles);

  const bool ok = (status & (U600_SPI_ERRORS | LL_SPI_FLAG_EOT | LL_SPI_FLAG_RXP)) ==
                  (LL_SPI_FLAG_EOT | LL_SPI_FLAG_RXP) &&
                  (DWT->CYCCNT - start) < spi_budget_cycles;
  if (ok) *response = LL_SPI_ReceiveData16(SPI3);
  wait_cs_delay();
  HAL_GPIO_WritePin(ENC_A_CS_PORT, ENC_A_CS_PIN, HAL_GPIO_PIN_SET);
  LL_SPI_Disable(SPI3);
  LL_SPI_ClearFlag(SPI3, U600_SPI_CLEAR);
  return ok;
}

static bool u600_response_valid(uint16_t response, bool readErrorFlags)
{
  if (!as5047p_even_parity(response))
  {
    ++u600.parity_errors;
    return false;
  }
  if (!readErrorFlags && (response & AS5047P_FRAME_ERROR) != 0U)
  {
    ++u600.sensor_frame_errors;
    return false;
  }
  return true;
}

void R00_Encoders_Tim2IRQ(void)
{
  if (LL_TIM_IsActiveFlag_CC1(TIM2) == 0U) return;
  LL_TIM_ClearFlag_CC1(TIM2);
  u600.valid = false;
  ++u600.sequence;

  const uint32_t start = DWT->CYCCNT;
  uint16_t response;
  if (!u600_transfer(AS5047P_REG_ANGLECOM, &response, start))
  {
    ++u600.spi_errors;
    u600_recover = true;
    pending_register = AS5047P_REG_NOP;
    return;
  }
  /* ANGLECOM is latched on this CS rising edge and returned in the next frame. */
  const uint32_t sampledAt = DWT->CYCCNT;
  const bool readingErrors = pending_register == AS5047P_REG_ERRFL;
  const bool statusOk = u600_response_valid(response, readingErrors);
  if (statusOk)
  {
    const uint16_t value = response & AS5047P_FRAME_DATA;
    switch (pending_register)
    {
      case AS5047P_REG_DIAAGC: u600.diagnostic = value; break;
      case AS5047P_REG_MAG: u600.magnitude = value; break;
      case AS5047P_REG_ERRFL: if (value != 0U) u600.error_flags = value; break;
      default: break;
    }
  }
  const uint16_t nextRegister = (!statusOk || (u600_recover && !readingErrors)) ?
      AS5047P_REG_ERRFL : (pending_register == AS5047P_REG_DIAAGC ? AS5047P_REG_MAG : AS5047P_REG_DIAAGC);

  wait_cs_delay();
  if (!u600_transfer(nextRegister, &response, start))
  {
    ++u600.spi_errors;
    u600_recover = true;
    pending_register = AS5047P_REG_NOP;
    return;
  }
  pending_register = nextRegister;
  const bool angleOk = u600_response_valid(response, false);
  u600_recover = !angleOk;
  u600.angle = response & AS5047P_FRAME_DATA;
  u600.sample_cycles = sampledAt;
  /* ADC can preempt this ISR. Commit validity only after the frame is complete. */
  u600.valid = statusOk && angleOk && as5047p_diagnostics_ready(u600.diagnostic);
}

static int32_t angle_delta(uint16_t angle, uint16_t previous)
{
  return (int32_t)(((uint32_t)angle - previous + 32768U) & 65535U) - 32768;
}

void R00_Encoders_FocSync(uint32_t focCycles, uint32_t vssAngleQ30, bool openRun)
{
  if (!u600_sync_enabled) return;

  static uint16_t previousRotor, previousVss;
  const uint32_t sequence = u600.sequence;
  const uint32_t age = focCycles - u600.sample_cycles;
  const bool valid = u600.valid && (sequence != gR00FocEncoder.sequence) && (age <= foc_age_cycles);
  const bool tracking = openRun && valid;
  if (!valid) ++gR00FocEncoder.missed;
  if (tracking)
  {
    const uint16_t rotor = (uint16_t)(u600.angle << 2U);
    const uint16_t vss = (uint16_t)(vssAngleQ30 >> 14U);
    if (gR00FocEncoder.tracking)
    {
      gR00FocEncoder.rotor_count += (uint32_t)angle_delta(rotor, previousRotor);
      gR00FocEncoder.vss_count += (uint32_t)angle_delta(vss, previousVss);
    }
    else
    {
      ++gR00FocEncoder.segment;
      gR00FocEncoder.rotor_count = 0U;
      gR00FocEncoder.vss_count = 0U;
    }
    previousRotor = rotor;
    previousVss = vss;
  }
  gR00FocEncoder.sequence = sequence;
  gR00FocEncoder.foc_cycles = focCycles;
  gR00FocEncoder.sample_cycles = u600.sample_cycles;
  gR00FocEncoder.age_cycles = u600.valid ? age : 0U;
  gR00FocEncoder.vss_angle_q30 = vssAngleQ30;
  gR00FocEncoder.raw_angle = u600.angle;
  gR00FocEncoder.diagnostic = u600.diagnostic;
  gR00FocEncoder.magnitude = u600.magnitude;
  gR00FocEncoder.error_flags = u600.error_flags;
  gR00FocEncoder.spi_errors = u600.spi_errors;
  gR00FocEncoder.parity_errors = u600.parity_errors;
  gR00FocEncoder.sensor_frame_errors = u600.sensor_frame_errors;
  gR00FocEncoder.valid = valid;
  gR00FocEncoder.tracking = tracking;
}

void R00_Encoders_CopyFocSample(r00_foc_encoder_sample_t *sample)
{
  const uint32_t mask = __get_PRIMASK();
  __disable_irq();
  *sample = gR00FocEncoder;
  __set_PRIMASK(mask);
}

bool R00_Encoders_RotorSample(uint16_t *angleU16, uint32_t *sampleCycles)
{
  const uint32_t mask = __get_PRIMASK();
  __disable_irq();
  const uint32_t sampled = gR00FocEncoder.sample_cycles;
  const bool ready = gR00FocEncoder.valid &&
      (gR00FocEncoder.diagnostic & U600_MAG_ALARM_MASK) == 0U &&
      (DWT->CYCCNT - sampled) < SystemCoreClock / 1000U;
  if (ready)
  {
    if (angleU16 != NULL) *angleU16 = (uint16_t)(gR00FocEncoder.raw_angle << 2U);
    if (sampleCycles != NULL) *sampleCycles = sampled;
  }
  __set_PRIMASK(mask);
  return ready;
}

/** @brief 每个 CS 低脉冲恰好传输一个 16 位帧，超时也释放片选。 */
static int transfer16(uint8_t channel, uint16_t tx, uint16_t *rx)
{
  const encoder_channel_t *port = &channels[channel];
  HAL_GPIO_WritePin(port->cs_port, port->cs_pin, HAL_GPIO_PIN_RESET);
  wait_cs_delay();
  const hal_status_t result = HAL_SPI_TransmitReceive(port->spi, &tx, rx, 1U,
                                                       ENCODER_SPI_TIMEOUT_MS);
  wait_cs_delay();
  HAL_GPIO_WritePin(port->cs_port, port->cs_pin, HAL_GPIO_PIN_SET);
  wait_cs_delay();
  return result == HAL_OK ? 0 : -1;
}

void R00_Encoders_Init(void)
{
  channels[R00_ENCODER_B].spi = mx_spi1_gethandle();
  channels[R00_ENCODER_B].cs_port = ENC_B_CS_PORT;
  channels[R00_ENCODER_B].cs_pin = ENC_B_CS_PIN;

  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  cs_delay_cycles = (uint32_t)(((uint64_t)SystemCoreClock * ENCODER_CS_DELAY_NS + 999999999U) /
                             1000000000U);
  sample_interval = SystemCoreClock / ENCODER_SAMPLE_HZ;
  diag_interval = SystemCoreClock / ENCODER_DIAGNOSTIC_HZ;
  spi_budget_cycles = (SystemCoreClock / 1000000U) * U600_SPI_BUDGET_US;
  foc_age_cycles = (SystemCoreClock / 1000000U) * U600_FOC_MAX_AGE_US;
  const uint32_t now = DWT->CYCCNT;
  for (uint8_t i = 0U; i < R00_ENCODER_COUNT; ++i)
  {
    as5047p_init(&channels[i].device, i, SystemCoreClock, i == R00_ENCODER_B ? transfer16 : NULL);
    channels[i].last_read_cycles = now;
    channels[i].last_diag_cycles = now;
  }
  /* FOC_Start has already phase-locked TIM2 and TIM1. Enable only CC1 here. */
  LL_TIM_ClearFlag_CC1(TIM2);
  NVIC_ClearPendingIRQ(TIM2_IRQn);
  NVIC_SetPriority(TIM2_IRQn, ENCODER_TIM2_IRQ_PRIORITY);
  u600_sync_enabled = true;
  LL_TIM_EnableIT_CC1(TIM2);
  NVIC_EnableIRQ(TIM2_IRQn);
}

bool R00_Encoders_OutputReady(void)
{
  const volatile as5047p_sample_t *aux = &gR00Encoder[R00_ENCODER_B];
  const uint32_t now = DWT->CYCCNT;
  return aux->online && aux->valid &&
      (now - aux->timestamp_cycles) < 2U * sample_interval;
}

static void publish_output_sample(const as5047p_sample_t *sample)
{
  const uint32_t mask = __get_PRIMASK();
  __disable_irq();
  gR00Encoder[R00_ENCODER_B] = *sample;
  __set_PRIMASK(mask);
}

void R00_Encoders_Poll(void)
{
  const uint32_t now = DWT->CYCCNT;
  encoder_channel_t *motor = &channels[R00_ENCODER_A];
  if ((now - motor->last_read_cycles) >= sample_interval)
  {
    motor->last_read_cycles = now;
    r00_foc_encoder_sample_t sample;
    R00_Encoders_CopyFocSample(&sample);
    motor->device.sample.online = sample.valid &&
        ((DWT->CYCCNT - sample.foc_cycles) < sample_interval);
    if (motor->device.sample.online)
    {
      as5047p_update_angle(&motor->device, sample.raw_angle, sample.sample_cycles);
    }
    else
    {
      as5047p_pause(&motor->device);
    }
    motor->device.sample.diagnostic = sample.diagnostic;
    motor->device.sample.agc = (uint8_t)sample.diagnostic;
    motor->device.sample.magnitude = sample.magnitude;
    motor->device.sample.error_flags = sample.error_flags;
    motor->device.sample.spi_errors = sample.spi_errors;
    motor->device.sample.parity_errors = sample.parity_errors;
    motor->device.sample.sensor_frame_errors = sample.sensor_frame_errors;
    gR00Encoder[R00_ENCODER_A] = motor->device.sample;
  }

  const volatile UserApp_t *app = &gUserApp[0];
  const APP_State_t state = app->state;
  const bool pwmEnabled = PWMC_IsPwmEnabled(&PWM_Handle_M1._Super);
  const bool stopped = app->EnableRun == 0U && !pwmEnabled &&
                       (state == APP_STATE_IDLE || state == APP_STATE_FAULT);
  const bool currentOpenDiag = gR00EncoderRunDiagEnable &&
      state == APP_STATE_RUN && app->ctrlMode == APP_CTRL_MODE_CURRENT_OPEN &&
      app->EnableRun != 0U && pwmEnabled;
  encoder_channel_t *aux = &channels[R00_ENCODER_B];
  if (!stopped && !currentOpenDiag)
  {
    if (gR00EncoderPolling)
    {
      as5047p_pause(&aux->device);
      publish_output_sample(&aux->device.sample);
      gR00EncoderPolling = false;
    }
    return;
  }

  gR00EncoderPolling = true;
  const bool online = aux->device.sample.online;
  if ((now - aux->last_read_cycles) < sample_interval ||
      (!online && (now - aux->last_diag_cycles) < diag_interval))
  {
    return;
  }
  aux->last_read_cycles = now;
  if ((now - aux->last_diag_cycles) >= diag_interval)
  {
    aux->last_diag_cycles = now;
    if (online) (void)as5047p_read_diagnostics(&aux->device);
    else (void)as5047p_probe(&aux->device);
  }
  if (aux->device.sample.online) (void)as5047p_read_angle(&aux->device, DWT->CYCCNT);
  publish_output_sample(&aux->device.sample);
}
