/**
 * @file encoder_alignment.c
 * @brief MCSDK FOC 对齐覆盖接口及对齐时原始角冻结状态。
 *
 */
#include "enc_align_ctrl.h"
#include "encoder_feedback.h"
#include "encoder_alignment.h"
#include "encoder_config.h"
#include "r00_encoders.h"
#include "stm32c5xx.h"
#include "mc_config.h"

/** @brief EAC_Exec 写入的对齐结束原始角证据，不是实时角。 */
volatile encoder_alignment_status_t gEncoderAlignment;
volatile encoder_calibration_status_t gEncoderCalibration;
encoder_cal_table_t gEncoderCalibrationTable;
static encoder_cal_accumulator_t calibrationAccum;

/** @brief 在短临界区中复制一格累计数据；浮点计算留给低频遥测。
 * @param[in] index U600 原始机械码对应的表格序号 0..255。
 * @param[out] out 正反和及次数；false 时不写输出。
 * @retval true 本次表已有效且两方向均有样本。
 */
bool encoder_calibration_read_bin(uint16_t index, encoder_calibration_bin_t *out)
{
  if (out == NULL || index >= ENCODER_CAL_BINS) return false;
  const uint32_t key = __get_PRIMASK();
  __disable_irq();
  const bool valid = (gEncoderCalibration.valid != 0U) &&
      (gEncoderCalibration.active == 0U) && (gEncoderCalibration.error == 0U) &&
      (calibrationAccum.count[0][index] != 0U) && (calibrationAccum.count[1][index] != 0U);
  if (valid) {
    out->forwardSum = calibrationAccum.sum[0][index];
    out->backwardSum = calibrationAccum.sum[1][index];
    out->forwardCount = calibrationAccum.count[0][index];
    out->backwardCount = calibrationAccum.count[1][index];
  }
  __set_PRIMASK(key);
  return valid;
}

static bool calibrationRequested;
static uint32_t calibrationSweepTicks;
static int32_t calibrationMovement;
static uint16_t calibrationPreviousRaw;
static uint32_t calibrationBadCurrentTicks;
static int32_t calibrationCheckpoint;
/** @brief IDLE 锁存的对齐后停机选择，默认 true。 */
static bool stopAfter = true;
/** @brief 本次电流目标及爬升、最终保持、连续稳定和总超时计数。 */
static fixp30_t targetCurrent;
static uint32_t rampTicks, holdTicks, stableRequired, timeoutTicks;
/** @brief 当前阶段计数、电流建立门限及扫场周期，中频任务独占。 */
static uint32_t phaseTicks, verifyTicks, verifyStableRequired, sweepTicks;
/** @brief 启动时锁存的最终电角度，Q30 pu；扫场完成精确回到此角。 */
static fixp30_t targetAngle;
/** @brief 扫场期间方向修正的机械位移及其极值，count。 */
static int32_t sweepPosition, sweepMinimum, sweepMaximum;
static int8_t u600Direction;
static uint32_t sweepBadCurrentTicks;
static uint16_t previousRaw;
static int32_t windowPosition, windowMinimum, windowMaximum;
/* Use fractional counts so the stationary estimate does not stick one count away. */
static int64_t u600WindowPositionQ8;
/** @brief 高频分组累加器，Q30；64位避免16个大幅值相加溢出，启动时在临界区重置。 */
static int64_t currentIdSum, currentIqSum;
static uint32_t currentSampleCount;
/** @brief 高频发布的完整Id/Iq均值及组序号；中频在关中断快照中成对读取。 */
static volatile int32_t averagedId_pu, averagedIq_pu;
static volatile uint32_t currentAverageSequence;
/** @brief 中频已消费组序号；重复旧均值不能增加连续稳定时间。 */
static uint32_t consumedAverageSequence;

void encoder_alignment_sample_current(int32_t id_pu, int32_t iq_pu)
{
  if ((gEncoderAlignment.stage != ENCODER_ALIGN_RAMP) &&
      (gEncoderAlignment.stage != ENCODER_ALIGN_FIELD_VERIFY) &&
      (gEncoderAlignment.stage != ENCODER_ALIGN_FIELD_SWEEP) &&
      (gEncoderAlignment.stage != ENCODER_ALIGN_SETTLE) &&
      (gEncoderAlignment.stage != ENCODER_ALIGN_CAL_FWD) &&
      (gEncoderAlignment.stage != ENCODER_ALIGN_CAL_BWD)) return;
  currentIdSum += id_pu;
  currentIqSum += iq_pu;
  if (++currentSampleCount >= ENCODER_ALIGN_CURRENT_AVERAGE_SAMPLES)
  {
    averagedId_pu = (int32_t)(currentIdSum / ENCODER_ALIGN_CURRENT_AVERAGE_SAMPLES);
    averagedIq_pu = (int32_t)(currentIqSum / ENCODER_ALIGN_CURRENT_AVERAGE_SAMPLES);
    currentAverageSequence++;
    currentIdSum = currentIqSum = 0;
    currentSampleCount = 0U;
  }
}

/**
 * @brief 将毫秒向上换算为至少一次中频调用，无硬件访问。
 * @param[in] ms 配置时间，ms。
 * @param[in] hz 句柄执行频率，Hz。
 * @return 至少为 1 的调用次数。
 */
static uint32_t alignment_ticks(uint32_t ms, uint16_t hz)
{
  uint32_t ticks = (ms * hz + 999U) / 1000U;
  return ticks == 0U ? 1U : ticks;
}

/** @brief 中频停机时撤销给定；不擦除上次成功捕获的数据。 */
void encoder_alignment_abort(void)
{
  STC_M1.Idq_ref_pu.D = 0;
  STC_M1.Idq_ref_pu.Q = 0;
  if ((gEncoderAlignment.stage == ENCODER_ALIGN_RAMP) ||
      (gEncoderAlignment.stage == ENCODER_ALIGN_SETTLE) ||
      (gEncoderAlignment.stage == ENCODER_ALIGN_FIELD_VERIFY) ||
      (gEncoderAlignment.stage == ENCODER_ALIGN_FIELD_SWEEP) ||
      (gEncoderAlignment.stage == ENCODER_ALIGN_CAL_FWD) ||
      (gEncoderAlignment.stage == ENCODER_ALIGN_CAL_BWD)) {
    if (gEncoderCalibration.active) { gEncoderCalibration.active = 0; gEncoderCalibration.error = 1; }
    gEncoderAlignment.stage = ENCODER_ALIGN_ABORTED;
  }
}

/** @brief 失败时撤销电流、不发布偏移；调用方执行停 PWM 和故障上报。 */
static void alignment_fail(uint32_t error)
{
  gEncoderAlignment.error = error;
  if (gEncoderCalibration.active) { gEncoderCalibration.active = 0; gEncoderCalibration.error = (uint8_t)error; }
  gEncoderAlignment.stage = ENCODER_ALIGN_FAILED;
  encoder_alignment_abort();
}

/**
 * @brief 锁存本次 FOC 对齐完成后的停机选择。
 *
 * 在 IDLE、启动对齐前调用；只保存 RAM 开关，不启动对齐，也不直接操作 PWM。
 *
 * @param[in] stopAfterAlignment true 请求对齐后停止；false 允许继续运行。
 */
void encoder_alignment_prepare(bool stopAfterAlignment)
{
  stopAfter = stopAfterAlignment;
}

/**
 * @brief 读取已锁存的对齐后停机选择。
 *
 * 由电机控制流程查询并执行停机；本函数只读 RAM，默认选择为 true。
 *
 * @retval true 表示请求对齐后停止；false 表示允许继续运行。
 */
bool encoder_alignment_stop_requested(void)
{
  return stopAfter;
}

/**
 * @brief 启动电流爬升并清除本次稳定窗口。
 *
 * 强覆盖 SDK 接口；锁存电流、最终电角度及时间，在临界区重置高频电流分组平均。
 * 扫场后保持至少1500 ms或hDurationms的较大者；不访问SPI，不采集输出机械零位。
 *
 * @param[in,out] pHandle 非空、已配置的 MCSDK 编码器或对齐控制句柄。
 */
void EAC_StartAlignment(EncAlign_Handle_t *pHandle)
{
  rampTicks = alignment_ticks(ENCODER_ALIGN_RAMP_MS, pHandle->hEACFrequencyHz);
  const uint32_t holdMs = (pHandle->hDurationms > ENCODER_ALIGN_SETTLE_MS) ?
      pHandle->hDurationms : ENCODER_ALIGN_SETTLE_MS;
  holdTicks = alignment_ticks(holdMs, pHandle->hEACFrequencyHz);
  stableRequired = alignment_ticks(ENCODER_ALIGN_STABLE_MS, pHandle->hEACFrequencyHz);
  timeoutTicks = alignment_ticks(ENCODER_ALIGN_TIMEOUT_MS, pHandle->hEACFrequencyHz);
  calibrationRequested = gEncoderCalibration.request == 1U;
  gEncoderCalibration.request = 0U;
  if (calibrationRequested) {
    gEncoderCalibration.valid = 0U; gEncoderCalibration.active = 1U;
    gEncoderCalibration.error = 0U; gEncoderCalibration.forwardCovered = 0U;
    gEncoderCalibration.backwardCovered = 0U; gEncoderCalibration.elapsedTicks = 0U;
    stopAfter = true;
  }
  targetCurrent = pHandle->hFinalTorque;
  const uint32_t averageKey = __get_PRIMASK();
  __disable_irq();
  currentIdSum = currentIqSum = 0;
  currentSampleCount = 0U;
  averagedId_pu = averagedIq_pu = 0;
  currentAverageSequence = consumedAverageSequence = 0U;
  gEncoderAlignment.filteredId_A = gEncoderAlignment.filteredIq_A = 0.0f;
  __set_PRIMASK(averageKey);
  /* MCM Park convention: angle 0 maps positive Id to the positive alpha axis. */
  targetAngle = pHandle->ElAngle_pu;
  verifyTicks = alignment_ticks(ENCODER_ALIGN_CURRENT_TIMEOUT_MS, pHandle->hEACFrequencyHz);
  verifyStableRequired = alignment_ticks(ENCODER_ALIGN_CURRENT_STABLE_MS, pHandle->hEACFrequencyHz);
  /* Verify both directions within the existing sweep time budget. */
  sweepTicks = alignment_ticks(ENCODER_ALIGN_SWEEP_MS / 2U, pHandle->hEACFrequencyHz);
  u600Direction = 0;
  sweepBadCurrentTicks = 0U;
  phaseTicks = 0U;
  pHandle->hRemainingTicks = 0U; /* 本覆盖实现使用 32 位阶段计时。 */
  pHandle->EncAligned = false;
  gEncoderAlignment.elapsedTicks = 0U;
  gEncoderAlignment.stableTicks = 0U;
  gEncoderAlignment.angleRange_deg = 0.0f;
  gEncoderAlignment.error = 0U;
  gEncoderAlignment.stage = ENCODER_ALIGN_RAMP;
  gEncoderAlignment.sweepDeltaCounts = 0;
  gEncoderAlignment.sweepRangeCounts = 0U;
  gEncoderAlignment.sweepExpectedCounts = (pHandle->bElToMecRatio == 0U) ? 0U :
      ENCODER_COUNTS_PER_TURN / pHandle->bElToMecRatio;
  gEncoderAlignment.sweepMinimumCounts = gEncoderAlignment.sweepExpectedCounts * 64U / 100U;
  windowPosition = windowMinimum = windowMaximum = 0;
  STC_M1.Idq_ref_pu.D = STC_M1.Idq_ref_pu.Q = 0;
  OL_Handle_M1._Super.ElAngle = targetAngle;
  OL_Handle_M1._Super.ElSpeed = OL_Handle_M1._Super.ElSpeedLP = 0;
}

/**
 * @brief 推进电流建立、一电周期扫场及固定角判稳，通过后建立EB的RAM偏移。
 *
 * 中频周期调用；读取EB及高频完整分组电流均值，不访问SPI。
 * 电流建立确认和最终判稳使用新均值，未收到新组时清除连续稳定计数。
 * FOC原始反馈及保护不经此平均滤波。
 * 正向扫场净位移和范围均须达到理论值64%，反向超过4%立即失败。最终固定角保持及连续判稳均满足才捕获；失败清零给定，由调用方停PWM并报错。角增量按最短差展开。
 *
 * @param[in,out] pHandle 非空、已配置的 MCSDK 编码器或对齐控制句柄。
 * @param[in] openLoopAngle 保留SDK签名；捕获使用启动时锁存的最终目标，不使用外部漂移角。
 * @retval true 表示对齐完成；false 表示尚未完成或前提不满足。
 */
bool EAC_Exec(EncAlign_Handle_t *pHandle, fixp30_t openLoopAngle)
{
  (void)openLoopAngle;
  if (gEncoderAlignment.stage == ENCODER_ALIGN_COMPLETE)
    return pHandle->EncAligned;
  if ((gEncoderAlignment.stage != ENCODER_ALIGN_RAMP) &&
      (gEncoderAlignment.stage != ENCODER_ALIGN_SETTLE) &&
      (gEncoderAlignment.stage != ENCODER_ALIGN_FIELD_VERIFY) &&
      (gEncoderAlignment.stage != ENCODER_ALIGN_FIELD_SWEEP) &&
      (gEncoderAlignment.stage != ENCODER_ALIGN_CAL_FWD) &&
      (gEncoderAlignment.stage != ENCODER_ALIGN_CAL_BWD)) return false;
  const uint32_t key = __get_PRIMASK();
  __disable_irq();
  uint16_t rawNow = 0U;
  const bool ready = R00_Encoders_RotorSample(&rawNow, NULL);
  const int8_t direction = u600Direction;
  const int32_t averagedId = averagedId_pu;
  const int32_t averagedIq = averagedIq_pu;
  const uint32_t averageSequence = currentAverageSequence;
  __set_PRIMASK(key);
  const bool averageFresh = (averageSequence != consumedAverageSequence);
  consumedAverageSequence = averageSequence;
  if (!ready || (pHandle->bElToMecRatio == 0U) ||
      (pHandle->hEACFrequencyHz == 0U) || (targetCurrent <= 0) ||
      (targetAngle < 0) || (targetAngle >= (fixp30_t)1073741824L))
  {
    pHandle->EncAligned = false;
    alignment_fail(1U);
    return false;
  }
  const uint32_t ticks = ++gEncoderAlignment.elapsedTicks;
  if (ticks > timeoutTicks && gEncoderAlignment.stage != ENCODER_ALIGN_CAL_FWD &&
      gEncoderAlignment.stage != ENCODER_ALIGN_CAL_BWD)
  {
    alignment_fail(2U);
    return false;
  }
  const float scale = Mci[M1].flashParams->scale.current;
  if (averageFresh)
  {
    gEncoderAlignment.filteredId_A = FIXP30_toF(averagedId) * scale;
    gEncoderAlignment.filteredIq_A = FIXP30_toF(averagedIq) * scale;
  }
  STC_M1.Idq_ref_pu.Q = 0;
  /* 参考电角保持至本次读取之后再更新；不使用补偿后的反馈。 */
  if (gEncoderAlignment.stage == ENCODER_ALIGN_CAL_FWD ||
      gEncoderAlignment.stage == ENCODER_ALIGN_CAL_BWD)
  {
    /* 新鲜分组电流连续异常 200 ms 则停止扫描。 */
    const float scanIdError = (FIXP30_toF(averagedId) - FIXP30_toF(targetCurrent)) * scale;
    const float scanIq = FIXP30_toF(averagedIq) * scale;
    if (!averageFresh || scanIdError < -ENCODER_ALIGN_ID_ERROR_A || scanIdError > ENCODER_ALIGN_ID_ERROR_A ||
        scanIq < -ENCODER_ALIGN_IQ_LIMIT_A || scanIq > ENCODER_ALIGN_IQ_LIMIT_A)
      ++calibrationBadCurrentTicks;
    else calibrationBadCurrentTicks = 0U;
    if (calibrationBadCurrentTicks >= alignment_ticks(200U, pHandle->hEACFrequencyHz)) {
      alignment_fail(9U); return false;
    }
    const uint8_t reverse = gEncoderAlignment.stage == ENCODER_ALIGN_CAL_BWD;
    int32_t delta = encoder_cal_diff(rawNow, calibrationPreviousRaw);
    calibrationPreviousRaw = rawNow;
    calibrationMovement += direction * delta;
    gEncoderCalibration.motionCounts = calibrationMovement;
    gEncoderCalibration.elapsedTicks++;
    const uint16_t index = rawNow >> 8;
    const bool first = calibrationAccum.count[reverse][index] == 0U;
    const uint16_t reference = (uint16_t)((uint32_t)OL_Handle_M1._Super.ElAngle >> 14);
    if (!encoder_cal_add(&calibrationAccum, reverse, rawNow, reference)) { alignment_fail(6U); return false; }
    if (first) { if (reverse) ++gEncoderCalibration.backwardCovered; else ++gEncoderCalibration.forwardCovered; }
    ++phaseTicks;
    /* 每秒检查一次跟随位移，避免堵转持续到整圈结束。 */
    if (phaseTicks % pHandle->hEACFrequencyHz == 0U) {
      const int32_t moved = calibrationMovement - calibrationCheckpoint;
      const int32_t minimum = (int32_t)((uint32_t)ENCODER_CAL_SWEEP_HZ * 65536UL * 40UL / (pHandle->bElToMecRatio * 100UL));
      if ((!reverse && moved < minimum) || (reverse && moved > -minimum)) { alignment_fail(7U); return false; }
      calibrationCheckpoint = calibrationMovement;
    }
    if (phaseTicks >= calibrationSweepTicks) {
      if ((!reverse && calibrationMovement < 55705) || (reverse && calibrationMovement > -55705)) {
        alignment_fail(7U); return false;
      }
      if (!reverse) {
        gEncoderAlignment.stage = ENCODER_ALIGN_CAL_BWD; phaseTicks = 0U;
        calibrationMovement = 0; calibrationCheckpoint = 0; calibrationPreviousRaw = rawNow;
      } else {
        if (!encoder_cal_finish(&calibrationAccum, &gEncoderCalibrationTable, 21845U)) { alignment_fail(8U); return false; }
        gEncoderCalibration.valid = 1U; gEncoderCalibration.active = 0U;
        pHandle->EncAligned = false; gEncoderAlignment.stage = ENCODER_ALIGN_COMPLETE;
        return true;
      }
    }
    /* 指定电频率，额外两电周期覆盖启动和换向边界。 */
    uint64_t progress = (uint64_t)phaseTicks * ENCODER_CAL_SWEEP_HZ * 1073741824ULL / pHandle->hEACFrequencyHz;
    uint32_t phase = (uint32_t)progress & 0x3FFFFFFFU;
    OL_Handle_M1._Super.ElAngle = (fixp30_t)(((uint32_t)targetAngle + (reverse ? (0U - phase) : phase)) & 0x3FFFFFFFU);
    STC_M1.Idq_ref_pu.D = targetCurrent;
    return false;
  }
  if (gEncoderAlignment.stage == ENCODER_ALIGN_RAMP)
  {
    OL_Handle_M1._Super.ElAngle = targetAngle;
    STC_M1.Idq_ref_pu.D = (fixp30_t)((int64_t)targetCurrent * ticks / rampTicks);
    if (ticks >= rampTicks)
    {
      gEncoderAlignment.stage = ENCODER_ALIGN_FIELD_VERIFY;
      phaseTicks = 0U;
    }
    return false;
  }
  STC_M1.Idq_ref_pu.D = targetCurrent;
  phaseTicks++;
  const float idError = (FIXP30_toF(averagedId) - FIXP30_toF(targetCurrent)) * scale;
  const float iq = FIXP30_toF(averagedIq) * scale;
  const bool currentStable = averageFresh && (idError >= -ENCODER_ALIGN_ID_ERROR_A) &&
      (idError <= ENCODER_ALIGN_ID_ERROR_A) &&
      (iq >= -ENCODER_ALIGN_IQ_LIMIT_A) && (iq <= ENCODER_ALIGN_IQ_LIMIT_A);
  if (gEncoderAlignment.stage == ENCODER_ALIGN_FIELD_VERIFY)
  {
    OL_Handle_M1._Super.ElAngle = targetAngle;
    gEncoderAlignment.stableTicks = currentStable ? gEncoderAlignment.stableTicks + 1U : 0U;
    if (gEncoderAlignment.stableTicks >= verifyStableRequired)
    {
      previousRaw = rawNow;
      sweepPosition = sweepMinimum = sweepMaximum = 0;
      phaseTicks = 0U;
      gEncoderAlignment.stableTicks = 0U;
      gEncoderAlignment.stage = ENCODER_ALIGN_FIELD_SWEEP;
    }
    else if (phaseTicks >= verifyTicks) alignment_fail(3U);
    return false;
  }
  if (gEncoderAlignment.stage == ENCODER_ALIGN_FIELD_SWEEP)
  {
    const int32_t rawDelta = (int32_t)(((uint32_t)rawNow - previousRaw + 32768U) & 65535U) - 32768;
    previousRaw = rawNow;
    /* Before the first complete leg the sensor sign is unknown. Verify it on the return leg. */
    const int8_t commandDirection = direction == 0 ? ENCODER_ALIGN_SWEEP_DIRECTION : -ENCODER_ALIGN_SWEEP_DIRECTION;
    sweepPosition += rawDelta;
    sweepBadCurrentTicks = currentStable ? 0U : sweepBadCurrentTicks + 1U;
    if (sweepBadCurrentTicks >= alignment_ticks(200U, pHandle->hEACFrequencyHz))
    {
      alignment_fail(3U);
      return false;
    }
    if (sweepPosition < sweepMinimum) sweepMinimum = sweepPosition;
    if (sweepPosition > sweepMaximum) sweepMaximum = sweepPosition;
    gEncoderAlignment.sweepDeltaCounts = sweepPosition;
    gEncoderAlignment.sweepRangeCounts = (uint32_t)(sweepMaximum - sweepMinimum);
    const int32_t progress = (int32_t)((uint64_t)phaseTicks * 1073741824ULL / sweepTicks);
    const int32_t angleOffset = commandDirection * progress;
    OL_Handle_M1._Super.ElAngle = (fixp30_t)(((uint32_t)targetAngle + (uint32_t)angleOffset) & 0x3FFFFFFFU);
    /* Watch 保留 U600 坐标符号，判定时沿指令方向为正。 */
    const int32_t followedCounts = direction == 0 ?
        (sweepPosition < 0 ? -sweepPosition : sweepPosition) : commandDirection * direction * sweepPosition;
    if (followedCounts < -(int32_t)(gEncoderAlignment.sweepExpectedCounts * 4U / 100U))
    {
      alignment_fail(4U);
      return false;
    }
    if (phaseTicks >= sweepTicks)
    {
      const uint32_t minimumCounts = gEncoderAlignment.sweepMinimumCounts;
      if ((followedCounts < (int32_t)minimumCounts) ||
          ((uint32_t)(sweepMaximum - sweepMinimum) < minimumCounts))
      {
        alignment_fail(5U);
        return false;
      }
      const uint32_t maximumCounts = 2U * gEncoderAlignment.sweepExpectedCounts - minimumCounts;
      if ((uint32_t)(sweepMaximum - sweepMinimum) > maximumCounts)
      {
        alignment_fail(5U);
        return false;
      }
      if (direction == 0)
      {
        u600Direction = sweepPosition < 0 ? -commandDirection : commandDirection;
        sweepPosition = sweepMinimum = sweepMaximum = 0;
        phaseTicks = 0U;
        return false;
      }
      OL_Handle_M1._Super.ElAngle = targetAngle;
      phaseTicks = 0U;
      gEncoderAlignment.stableTicks = 0U;
      gEncoderAlignment.stage = ENCODER_ALIGN_SETTLE;
    }
    return false;
  }
  OL_Handle_M1._Super.ElAngle = targetAngle;
  if (gEncoderAlignment.stableTicks == 0U)
  {
    windowPosition = windowMinimum = windowMaximum = 0;
    previousRaw = rawNow;
    u600WindowPositionQ8 = 0;
  }
  const int32_t delta = (int32_t)(((uint32_t)rawNow - previousRaw + 32768U) & 65535U) - 32768;
  previousRaw = rawNow;
  windowPosition += delta;
  /* At 1 kHz this is about 16 ms, inside the 200 ms settling verification. */
  u600WindowPositionQ8 += ((int64_t)windowPosition * 256 - u600WindowPositionQ8) / 16;
  const int32_t stablePosition = (int32_t)(u600WindowPositionQ8 / 256);
  if (stablePosition < windowMinimum) windowMinimum = stablePosition;
  if (stablePosition > windowMaximum) windowMaximum = stablePosition;
  gEncoderAlignment.angleRange_deg = (float)(windowMaximum - windowMinimum) *
      pHandle->bElToMecRatio * (360.0f / 65536.0f);
  if (!currentStable || (gEncoderAlignment.angleRange_deg > ENCODER_ALIGN_ANGLE_RANGE_DEG))
    gEncoderAlignment.stableTicks = 0U;
  else
    gEncoderAlignment.stableTicks++;
  if ((phaseTicks >= holdTicks) &&
      (gEncoderAlignment.stableTicks > stableRequired))
  {
    /* Capture the same raw sample used to establish the FOC offset.
     * Keep the powered alignment result separate from the live angle after STOP. */
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    /* 不发布稳定判定后被新样本替换的未经判定角度；下一周期重评。 */
    uint16_t raw;
    uint32_t sampled;
    if (!R00_Encoders_RotorSample(&raw, &sampled) || raw != rawNow)
    {
      __set_PRIMASK(primask);
      return false;
    }
    const uint16_t anchor = (uint16_t)((int32_t)raw - windowPosition + stablePosition);
    if (calibrationRequested) {
      __set_PRIMASK(primask);
      if (!encoder_cal_begin(&calibrationAccum, anchor, (uint16_t)((uint32_t)targetAngle >> 14),
                             pHandle->bElToMecRatio, direction)) {
        alignment_fail(6U); return false;
      }
      calibrationSweepTicks = ((uint32_t)pHandle->bElToMecRatio + 2U) * pHandle->hEACFrequencyHz / ENCODER_CAL_SWEEP_HZ;
      if (!calibrationSweepTicks) { alignment_fail(6U); return false; }
      calibrationMovement = 0; calibrationPreviousRaw = raw; phaseTicks = 0U; calibrationBadCurrentTicks = 0U; calibrationCheckpoint = 0;
      gEncoderAlignment.stage = ENCODER_ALIGN_CAL_FWD;
      return false;
    }
    R00_RotorSetAlignment(anchor, (uint32_t)targetAngle / pHandle->bElToMecRatio, direction);
    gEncoderAlignment.rawAngleU16 = raw;
    gEncoderAlignment.anchorAngleU16 = anchor;
    gEncoderAlignment.rotorDirection = direction;
    gEncoderAlignment.sampleCycles = sampled;
    gEncoderAlignment.rawAngle_deg = raw * (360.0f / 65536.0f);
    gEncoderAlignment.rawElectricalPhase_deg =
        (uint16_t)((uint32_t)raw * pHandle->bElToMecRatio) * (360.0f / 65536.0f);
    gEncoderAlignment.targetElectricalAngle_deg = FIXP30_toF(targetAngle) * 360.0f;
    gEncoderAlignment.completedCount++;
    pHandle->EncAligned = true;
    gEncoderAlignment.stage = ENCODER_ALIGN_COMPLETE;
    if (primask == 0U) __enable_irq();
  }
  else if (ticks >= timeoutTicks)
  {
    alignment_fail(2U);
  }
  return pHandle->EncAligned;
}
