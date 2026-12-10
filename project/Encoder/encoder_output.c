#include "encoder_output.h"
#include "encoder_config.h"
#include "encoder_feedback.h"
#include "stm32c5xx.h"
#include <stddef.h>

/* Accumulate in raw sensor coordinates. Apply the verified sign at readout. */
static volatile encoder_motor_position_status_t motorPosition;
static bool motorPositionSeeded;
static bool motorPositionZeroPending;
static bool motorPositionRestorePending;
static uint16_t motorZeroRaw;
static uint16_t previousMotorAngle;
static uint32_t previousMotorTimestampCycles;

void encoder_motor_position_init(void)
{
  motorPosition = (encoder_motor_position_status_t){0};
  motorPositionSeeded = false;
  motorPositionZeroPending = false;
  motorPositionRestorePending = false;
  motorZeroRaw = 0U;
  previousMotorAngle = 0U;
  previousMotorTimestampCycles = 0U;
}

void encoder_motor_position_request_zero(void)
{
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  motorPositionZeroPending = true;
  motorPositionRestorePending = false;
  motorPosition.zeroValid = 0U;
  motorPosition.positionContinuous = 0U;
  motorPosition.motorSpeed_rpm = 0.0f;
  if (primask == 0U) __enable_irq();
}

bool encoder_motor_position_zero_raw(uint16_t *raw)
{
  if (raw == NULL) return false;
  const uint32_t key = __get_PRIMASK();
  __disable_irq();
  const bool valid = motorPosition.zeroValid && motorPosition.positionContinuous &&
                     !motorPositionZeroPending && !motorPositionRestorePending;
  if (valid) *raw = motorZeroRaw;
  if (key == 0U) __enable_irq();
  return valid;
}

void encoder_motor_position_restore_zero(uint16_t raw)
{
  const uint32_t key = __get_PRIMASK();
  __disable_irq();
  /* 启动恢复不能覆盖用户刚登记或刚完成的新置零。 */
  if (motorPositionZeroPending || motorPosition.zeroValid) {
    if (key == 0U) __enable_irq();
    return;
  }
  motorZeroRaw = raw;
  motorPositionRestorePending = true;
  motorPositionZeroPending = false;
  motorPosition.zeroValid = motorPosition.positionContinuous = 0U;
  motorPosition.motorSpeed_rpm = 0.0f;
  if (key == 0U) __enable_irq();
}

void encoder_motor_position_update(uint16_t rawAngle, uint32_t timestampCycles,
                                   uint32_t coreClockHz)
{
  if (coreClockHz < 1000U) return;

  const uint32_t timeoutCycles =
      (coreClockHz / 1000U) * ENCODER_POSITION_TIMEOUT_MS;
  const uint32_t elapsed = timestampCycles - previousMotorTimestampCycles;

  const uint32_t primask = __get_PRIMASK();
  __disable_irq();

  /* The same FOC snapshot can be read twice around a scheduler boundary. */
  if (motorPositionSeeded && elapsed == 0U)
  {
    __set_PRIMASK(primask);
    return;
  }
  if (motorPositionZeroPending || motorPositionRestorePending)
  {
    /* 与200W启动坐标一致：方向×(当前单圈raw-保存的单圈零点)。
     * 不把未知掉电圈数伪装成已恢复的多圈位置。 */
    motorPosition.positionCounts = motorPositionZeroPending ? 0 :
      (int32_t)rawAngle - motorZeroRaw;
    if (motorPositionZeroPending) motorZeroRaw = rawAngle;
    motorPosition.zeroValid = 1U;
    motorPosition.positionContinuous = 1U;
    motorPosition.motorSpeed_rpm = 0.0f;
    motorPositionZeroPending = false;
    motorPositionRestorePending = false;
    motorPositionSeeded = true;
  }
  else if (!motorPositionSeeded || elapsed >= timeoutCycles)
  {
    if (motorPositionSeeded && (elapsed >= timeoutCycles))
    {
      motorPosition.positionContinuous = 0U;
      motorPosition.motorSpeed_rpm = 0.0f;
    }
    motorPositionSeeded = true;
  }
  else
  {
    const int32_t delta = (int32_t)(((uint32_t)rawAngle - previousMotorAngle + 32768U) & 65535U) - 32768;
    if (motorPosition.zeroValid && motorPosition.positionContinuous)
    {
      motorPosition.positionCounts += delta;
    }
    motorPosition.motorSpeed_rpm = (float)delta *
        ((float)coreClockHz * (60.0f / ENCODER_COUNTS_PER_TURN)) / (float)elapsed;
  }

  previousMotorAngle = rawAngle;
  previousMotorTimestampCycles = timestampCycles;
  motorPosition.timestampCycles = timestampCycles;
  motorPosition.valid = 1U;
  if (primask == 0U) __enable_irq();
}

bool encoder_motor_position_get(uint32_t coreClockHz,
                                encoder_motor_position_status_t *status)
{
  if ((status == NULL) || (coreClockHz < 1000U)) return false;
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  const int8_t direction = R00_RotorDirection();
  status->valid = direction != 0 && motorPosition.valid;
  status->zeroValid = motorPosition.zeroValid;
  status->positionContinuous = motorPosition.positionContinuous;
  status->positionCounts = direction * motorPosition.positionCounts;
  status->motorSpeed_rpm = direction * motorPosition.motorSpeed_rpm;
  status->timestampCycles = motorPosition.timestampCycles;
  /* 采样 IRQ 可抢占调用方；必须在锁定快照后取时间，避免新样本被无符号减法误判超时。 */
  const uint32_t nowCycles = DWT->CYCCNT;
  if (primask == 0U) __enable_irq();

  if ((status->valid == 0U) ||
      ((uint32_t)(nowCycles - status->timestampCycles) >=
       (coreClockHz / 1000U) * ENCODER_POSITION_TIMEOUT_MS))
  {
    status->valid = 0U;
    status->positionContinuous = 0U;
  }
  return status->valid != 0U;
}
