#include "vofa_telemetry.h"

#include <string.h>
#include <math.h>

#include "mc_config.h"
#include "mx_usart1.h"
#include "../Encoder/encoder_feedback.h"
#include "../Encoder/encoder_output.h"
#include "../Encoder/encoder_alignment.h"
#include "../Encoder/encoder_config.h"
#include "../Encoder/r00_encoders.h"
#include "user_app_threeloop.h"

#define VOFA_PERIOD_MS       5U   /* 200 samples/s; 28 bytes/sample at 115200 baud. */
#define VOFA_CHANNEL_COUNT   6U
#define VOFA_FRAME_SIZE      ((VOFA_CHANNEL_COUNT + 1U) * sizeof(float))

volatile VofaTelemetryStatus_t gVofaTelemetryStatus;
volatile VofaAdcSample_t gVofaAdcSample;

static uint32_t sLastSampleCycles;
static uint8_t sFrameTickCounter;
static volatile uint8_t sReady;
/* HAL_UART_Transmit_IT retains this buffer until the USART1 IRQ completes. */
static uint8_t sFrame[VOFA_FRAME_SIZE];

void USART1_IRQHandler(void);

void VofaTelemetry_Init(void)
{
  sReady = 0U;
  sLastSampleCycles = DWT->CYCCNT;
  sFrameTickCounter = 0U;
  gVofaTelemetryStatus.profile = VOFA_PROFILE_R00_U600_ALIGNMENT;
  gVofaTelemetryStatus.sentFrames = 0U;
  gVofaTelemetryStatus.failedFrames = 0U;
  gVofaTelemetryStatus.sampleIntervalLast_us = 0U;
  gVofaTelemetryStatus.sampleIntervalMax_us = 0U;
  memset((void *)&gVofaAdcSample, 0, sizeof(gVofaAdcSample));
  HAL_CORTEX_NVIC_SetPriority(USART1_IRQn, HAL_CORTEX_NVIC_PREEMP_PRIORITY_14,
                              HAL_CORTEX_NVIC_SUB_PRIORITY_0);
  HAL_CORTEX_NVIC_EnableIRQ(USART1_IRQn);
  sReady = 1U;
}

void VofaTelemetry_CaptureAdcRaw(uint32_t rawU, uint32_t rawV, uint32_t rawW)
{
  /* The ADC interrupt writes one coherent triple; SysTick copies it with IRQs masked. */
  gVofaAdcSample.rawU = rawU;
  gVofaAdcSample.rawV = rawV;
  gVofaAdcSample.rawW = rawW;
  gVofaAdcSample.timestampCycles = DWT->CYCCNT;
  gVofaAdcSample.sampleCount++;
}

/** @brief Display U600 and VSS from the same FOC sample, including while it is aligning. */
static void vofa_u600_alignment_channels(float channels[VOFA_CHANNEL_COUNT])
{
  const uint32_t turnMask = 0x3FFFFFFFU;
  const uint32_t halfTurn = 0x20000000U;
  const float degreesPerQ30Count = 360.0f / 1073741824.0f;
  const uint32_t key = __get_PRIMASK();
  __disable_irq();
  const uint32_t vss = gR00FocEncoder.vss_angle_q30 & turnMask;
  const uint8_t polePairs = ENCODER_M1.bElToMecRatio;
  uint16_t rawU16 = 0U;
  const bool valid = R00_Encoders_RotorSample(&rawU16, NULL) && polePairs != 0U;
  const bool aligned = EncAlignCtrl_M1.EncAligned;
  const int8_t direction = aligned ? R00_RotorDirection() : R00_U600_PREVIEW_DIRECTION;
  const uint32_t offset = aligned ? R00_RotorElectricalOffsetQ30() : 0U;
  const encoder_alignment_stage_t stage = gEncoderAlignment.stage;
  __set_PRIMASK(key);

  const uint32_t electrical = ((uint32_t)rawU16 << 14U) * polePairs;
  const uint32_t rotor = ((direction < 0 ? 0U - electrical : electrical) + offset) & turnMask;
  const int32_t difference = (int32_t)((rotor - vss + halfTurn) & turnMask) - (int32_t)halfTurn;
  channels[0] = (float)vss * degreesPerQ30Count;
  channels[1] = valid ? (float)rotor * degreesPerQ30Count : 999.0f;
  channels[2] = valid ? (float)difference * degreesPerQ30Count : 999.0f;
  channels[3] = valid ? 1.0f : 0.0f;
  channels[4] = aligned ? 1.0f : 0.0f;
  channels[5] = (float)stage;
}

/**
 * @brief 开环验证强拉固定偏置和正反平均 LUT，用同一 U600 原始码生成三种电角。
 *
 * 5 ms 遥测调用；短临界区复制 OL、原始码、当前实际 FOC 偏置及 LUT 插值结果。
 * 强拉角优先使用有效 FOC 偏置，否则使用有效 LUT 保存的强拉 anchorError。
 * LUT 使用建表时自己的 anchorError，不再叠加当前强拉偏置；不回退历史试验表。
 * 仅投影角度，不启动对齐、不改变电流/电压开环的角度源，不写表或偏置。
 * @param[out] channels 六路：VSS、补偿前、强拉后、LUT 后角（0..360°e）、强拉来源、强拉加 LUT 非线性修正（0..360°e）。
 * 强拉来源 0=无效、1=当前 FOC 偏置、2=LUT 保存的强拉基准；来源 2 仅用于遥测。
 * U600 失效时补偿前输出 999；强拉或表未就绪时对应角及合成偏置输出 999，VSS 始终保留。
 */
static void vofa_alignment_lut_channels(float channels[VOFA_CHANNEL_COUNT])
{
  const uint32_t key = __get_PRIMASK();
  __disable_irq();
  uint16_t raw = 0U;
  const uint32_t reference = (uint32_t)OL_Handle_M1._Super.ElAngle & 0x3FFFFFFFU;
  const uint8_t poles = ENCODER_M1.bElToMecRatio;
  const bool fresh = poles != 0U && R00_Encoders_RotorSample(&raw, NULL);
  const bool focAligned = fresh && EncAlignCtrl_M1.EncAligned;
  int8_t direction = R00_RotorDirection();
  if (direction == 0)
  {
    direction = gEncoderCalibration.valid ? gEncoderCalibrationTable.direction : R00_U600_PREVIEW_DIRECTION;
  }
  const bool tableValid = fresh && gEncoderCalibration.valid != 0U &&
      gEncoderCalibration.active == 0U && gEncoderCalibration.error == 0U &&
      gEncoderCalibrationTable.polePairs == poles &&
      gEncoderCalibrationTable.direction == direction;
  /* RAM 扫描完成会清 EncAligned，但有效表内仍保存此次强拉固定基准。
   * 只在遥测中使用它，绝不将其发布成已完成 FOC 对齐。 */
  const uint8_t alignmentSource = focAligned ? 1U : (tableValid ? 2U : 0U);
  const uint32_t offset = focAligned ? R00_RotorElectricalOffsetQ30() :
      (tableValid ? (uint32_t)gEncoderCalibrationTable.anchorError << 14 : 0U);
  const uint16_t lutAngle = tableValid ? encoder_cal_angle(&gEncoderCalibrationTable, raw) : 0U;
  const uint16_t anchor = tableValid ? gEncoderCalibrationTable.anchorError : 0U;
  __set_PRIMASK(key);

  const uint16_t before = (uint16_t)((int32_t)direction * raw * poles);
  const uint32_t after = (((uint32_t)before << 14) + offset) & 0x3FFFFFFFU;
  const float scale = 360.0f / 65536.0f;
  channels[0] = (float)reference * (360.0f / 1073741824.0f);
  channels[1] = fresh ? (float)before * scale : 999.0f;
  channels[2] = alignmentSource != 0U ? (float)after * (360.0f / 1073741824.0f) : 999.0f;
  channels[3] = tableValid ? (float)lutAngle * scale : 999.0f;
  channels[4] = (float)alignmentSource;
  /* 表角已包含 anchor；只提取非线性部分再加所选强拉偏置，避免重复计入基准。 */
  const int32_t nonlinear = encoder_cal_diff(lutAngle, (uint16_t)(before + anchor));
  const uint32_t combined = (offset + (uint32_t)(nonlinear * 16384)) & 0x3FFFFFFFU;
  channels[5] = tableValid && alignmentSource != 0U ?
      (float)combined * (360.0f / 1073741824.0f) : 999.0f;
}

/**
 * @brief 5 ms诊断快照：短临界区只读控制量，恢复IRQ后进行浮点换算。
 *
 * Iq期望取电流控制器限幅后给定，实际取FOC反馈；占用率对应dq各轴软件限幅，不能代替SVPWM矢量饱和判据。
 * 年龄取最近FOC消费EB时记录的值，不是本函数调用时的SPI年龄；停PWM或EB失效输出-1。
 * 角补偿为PWM角相对Park角叠加的指令量，并非独立测量的转子角误差。
 * 同帧复制不表示硬件同时采样，不改变控制状态。
 * @param[out] channels 六路：期望Iq A、实际Iq A、PWM角补偿°e、轴限幅占用率%、EB电角度°e、年龄μs。
 * EB角全程读取编码器句柄，含方向和RAM偏置；失效或停机可能保留末值，不切到OL。
 * 限幅参数无效输出-1；停机角补偿可能保留末值，200 Hz抽样不提供高频极值。
 */
static void vofa_current_diagnostic_channels(float channels[VOFA_CHANNEL_COUNT])
{
  const uint32_t key = __get_PRIMASK();
  __disable_irq();
  const Currents_Idq_t reference = STC_M1.Idq_ref_limited_pu;
  const Currents_Idq_t measured = FOCVars[M1].Idq_pu;
  const Duty_Ddq_t duty = FOCVars[M1].Ddq_pu;
  const fixp30_t limit = CurrCtrl_M1.maxModulation;
  const fixp30_t encoderAngle = ENCODER_M1._Super.ElAngle;
  const fixp30_t angleCompensation = FOCVars[M1].angle_compensation_pu;
  const uint32_t ageCycles = gEncoderFocSampleAgeCycles;
  const bool rotorReady = R00_RotorReady();
  const bool ageValid = FOCVars[M1].ctrlFlag.pwmControlEnable && rotorReady;
  __set_PRIMASK(key);

  const float currentScale = Mci[M1].flashParams->scale.current;
  channels[0] = FIXP30_toF(reference.Q) * currentScale;
  channels[1] = FIXP30_toF(measured.Q) * currentScale;
  channels[2] = FIXP30_toF(angleCompensation) * 360.0f;
  const float d = FIXP30_toF(duty.D);
  const float q = FIXP30_toF(duty.Q);
  const float absD = d < 0.0f ? -d : d;
  const float absQ = q < 0.0f ? -q : q;
  channels[3] = limit > 0 ? 100.0f * (absD > absQ ? absD : absQ) / FIXP30_toF(limit) : -1.0f;
  channels[4] = FIXP30_toF(encoderAngle) * 360.0f;
  channels[5] = ageValid && SystemCoreClock != 0U ?
      (float)ageCycles * (1000000.0f / (float)SystemCoreClock) : -1.0f;
}

/**
 * @brief 速度环5ms只读快照；临界区复制，IRQ恢复后换算与计算矢量模。
 * @param[out] channels 斜坡速度给定/EB反馈rpm、限幅后Iq给定/反馈A、Id反馈A、dq矢量占用%。
 * @note rpm为EB/电机侧机械速度；给定取速度PI实际使用的斜坡值，不取应用最终目标。
 * 速度反馈无效/过期或极对数/频率标度无效时反馈输出999；换算参数无效时速度给定也为999。
 * 调制限幅无效时占用率输出-1。电流为FOC瞬时抽样，停PWM可能保留旧值。
 * 不访问SPI、不修改PI或保护；软件同帧快照不保证硬件同时采样或高频极值。
 */
static void vofa_speed_diagnostic_channels(float channels[VOFA_CHANNEL_COUNT])
{
  const uint32_t key=__get_PRIMASK();
  __disable_irq();
  const fixp30_t speedReference=STC_M1.speed_ref_ramped_pu;
  const fixp30_t speedMeasured=ENCODER_M1._Super.ElSpeedLP;
  const bool speedReady=R00_RotorSpeedReady();
  const Currents_Idq_t reference=STC_M1.Idq_ref_limited_pu;
  const Currents_Idq_t measured=FOCVars[M1].Idq_pu;
  const Duty_Ddq_t duty=FOCVars[M1].Ddq_pu;
  const fixp30_t limit=CurrCtrl_M1.maxModulation;
  const float poles=FOCVars[M1].polePairs;
  const float currentScale=Mci[M1].flashParams->scale.current;
  const float frequencyScale=Mci[M1].flashParams->scale.frequency;
  __set_PRIMASK(key);

  const bool speedScaleValid=poles>0.0f && frequencyScale>0.0f &&
      isfinite(poles) && isfinite(frequencyScale);
  const float rpmScale=speedScaleValid ? frequencyScale*60.0f/poles : 0.0f;
  channels[0]=speedScaleValid ? FIXP30_toF(speedReference)*rpmScale : 999.0f;
  channels[1]=speedScaleValid && speedReady ? FIXP30_toF(speedMeasured)*rpmScale : 999.0f;
  channels[2]=FIXP30_toF(reference.Q)*currentScale;
  channels[3]=FIXP30_toF(measured.Q)*currentScale;
  channels[4]=FIXP30_toF(measured.D)*currentScale;
  const float d=FIXP30_toF(duty.D);
  const float q=FIXP30_toF(duty.Q);
  channels[5]=limit>0 ? 100.0f*sqrtf(d*d+q*q)/FIXP30_toF(limit) : -1.0f;
}

/**
 * @brief MIT 5 ms只读快照；电机侧多圈位置按减速比换算为输出轴单位。
 * @param[out] channels q目标/反馈rad、dq目标/反馈rad/s、Iq给定/反馈A。
 * @note 反馈无效时输出999；Iq通道仅在MIT RUN且PWM有效时输出。
 */
static void vofa_mit_diagnostic_channels(float channels[VOFA_CHANNEL_COUNT])
{
  const uint32_t key = __get_PRIMASK();
  __disable_irq();
  const float positionReference = gUserApp[0].MITMode.positionReference_rad;
  const float velocityReference = gUserApp[0].MITMode.velocityReference_rad_s;
  const float velocityFeedback = gUserApp[0].MITMode.velocity_rad_s;
  const float iqCommand = gUserApp[0].MITMode.iqCommand_A;
  const bool appFeedbackReady = gUserApp[0].MITMode.ready != 0U;
  const bool mitRunning = (gUserApp[0].state == APP_STATE_RUN) &&
      PWMC_IsPwmEnabled(&PWM_Handle_M1._Super) &&
      (gUserApp[0].ctrlMode == APP_CTRL_MODE_MIT);
  const fixp30_t iqMeasured = FOCVars[M1].Idq_pu.Q;
  const float currentScale = Mci[M1].flashParams->scale.current;
  __set_PRIMASK(key);

  encoder_motor_position_status_t motorPosition;
  const bool sampleFresh = encoder_motor_position_get(
      SystemCoreClock, &motorPosition);
  const bool feedbackValid = appFeedbackReady && sampleFresh &&
      (motorPosition.zeroValid != 0U) &&
      (motorPosition.positionContinuous != 0U);
  const bool currentScaleValid = (currentScale > 0.0f) && isfinite(currentScale);

  channels[0] = isfinite(positionReference) ? positionReference : 999.0f;
  channels[1] = feedbackValid ?
      (float)((double)motorPosition.positionCounts * (6.2831853071795864769 /
       ((double)ENCODER_COUNTS_PER_TURN * ENCODER_MOTOR_OUTPUT_RATIO))) : 999.0f;
  channels[2] = isfinite(velocityReference) ? velocityReference : 999.0f;
  channels[3] = feedbackValid && isfinite(velocityFeedback) ? velocityFeedback : 999.0f;
  channels[4] = feedbackValid && mitRunning && isfinite(iqCommand) ?
      iqCommand : 999.0f;
  channels[5] = feedbackValid && mitRunning && currentScaleValid ?
      FIXP30_toF(iqMeasured) * currentScale : 999.0f;
}

/**
 * @brief 打包并异步发送六个 JustFloat 通道；UART 空闲已由调用方确认。
 * @param[in,out] uart USART1 句柄；发送期间静态 sFrame 不重写。
 * @param[in] channels 六个已换算的 float；失败累计 failedFrames，不等待串口完成。
 */
static void vofa_send_frame(hal_uart_handle_t *uart, const float channels[VOFA_CHANNEL_COUNT])
{
  const uint32_t payloadSize = VOFA_CHANNEL_COUNT * sizeof(float);
  memcpy(sFrame, channels, payloadSize);
  sFrame[payloadSize + 0U] = 0x00U;
  sFrame[payloadSize + 1U] = 0x00U;
  sFrame[payloadSize + 2U] = 0x80U;
  sFrame[payloadSize + 3U] = 0x7FU;
  if (HAL_UART_Transmit_IT(uart, sFrame, sizeof(sFrame)) != HAL_OK)
    gVofaTelemetryStatus.failedFrames++;
}

/* One frame per ten 2 kHz callbacks, independent of HAL's tick increment.
 * Count callbacks to retain cadence despite small ISR latency variations;
 * DWT reports the actual interval so missed/delayed service remains visible. */
void VofaTelemetry_Tick2kHz(void)
{
  if (sReady == 0U)
  {
    return;
  }
  if (++sFrameTickCounter < 2U * VOFA_PERIOD_MS)
  {
    return;
  }
  sFrameTickCounter = 0U;
  const uint32_t now = DWT->CYCCNT;
  const uint32_t elapsed = now - sLastSampleCycles;
  const uint32_t cyclesPerUs = SystemCoreClock / 1000000U;
  if (cyclesPerUs == 0U) return;
  sLastSampleCycles = now;
  const uint32_t intervalUs = elapsed / cyclesPerUs;
  gVofaTelemetryStatus.sampleIntervalLast_us = intervalUs;
  if (intervalUs > gVofaTelemetryStatus.sampleIntervalMax_us)
    gVofaTelemetryStatus.sampleIntervalMax_us = intervalUs;

  const uint32_t profile = gVofaTelemetryStatus.profile;
  if (profile == VOFA_PROFILE_ADC_RAW) return;

  hal_uart_handle_t *uart = mx_usart1_uart_gethandle();
  if ((uart == NULL) || (HAL_UART_GetTxState(uart) != HAL_UART_TX_STATE_IDLE))
  {
    gVofaTelemetryStatus.failedFrames++;
    return;
  }

  if (profile == VOFA_PROFILE_R00_U600_ALIGNMENT)
  {
    float angles[VOFA_CHANNEL_COUNT];
    vofa_u600_alignment_channels(angles);
    vofa_send_frame(uart, angles);
    return;
  }
  if (profile == VOFA_PROFILE_ALIGNMENT_LUT_COMPARE)
  {
    float angles[VOFA_CHANNEL_COUNT];
    vofa_alignment_lut_channels(angles);
    vofa_send_frame(uart, angles);
    return;
  }
  if (profile == VOFA_PROFILE_CURRENT_DIAGNOSTIC)
  {
    float diagnostic[VOFA_CHANNEL_COUNT];
    vofa_current_diagnostic_channels(diagnostic);
    vofa_send_frame(uart, diagnostic);
    return;
  }
  if (profile == VOFA_PROFILE_SPEED_DIAGNOSTIC)
  {
    float speedDiagnostic[VOFA_CHANNEL_COUNT];
    vofa_speed_diagnostic_channels(speedDiagnostic);
    vofa_send_frame(uart, speedDiagnostic);
    return;
  }
  if (profile == VOFA_PROFILE_MIT_DIAGNOSTIC)
  {
    float mitDiagnostic[VOFA_CHANNEL_COUNT];
    vofa_mit_diagnostic_channels(mitDiagnostic);
    vofa_send_frame(uart, mitDiagnostic);
    return;
  }

  uint16_t compareU;
  uint16_t compareV;
  uint16_t compareW;
  uint16_t halfPeriod;
  Currents_Irst_t current;
  uint8_t running;
  as5047p_sample_t outputSample;
  uint16_t rotorRaw;
  uint8_t rotorValid;
  uint32_t rotorErrors;
  uint32_t rotorSampleCycles;
  int32_t rotorSpeedPu;
  encoder_alignment_status_t alignment;
  Currents_Idq_t alignmentReference;
  Currents_Idq_t alignmentCurrent;
  Currents_Idq_t limitedReference;
  /** @brief 本帧 OL 虚拟角及 FOC 最近消费的 U600 电角度，Q30 pu。 */
  fixp30_t openLoopElectricalAngle;
  fixp30_t encoderElectricalAngle;
  /** @brief U600 速度快照有效且新鲜。 */
  uint8_t rotorSpeedReady;

  /* Copy related FOC/PWM values without an interrupt changing them midway. */
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  compareU = PWM_Handle_M1._Super.CntPhA;
  compareV = PWM_Handle_M1._Super.CntPhB;
  compareW = PWM_Handle_M1._Super.CntPhC;
  halfPeriod = PWM_Handle_M1._Super.Half_PWMPeriod;
  current = FOCVars[M1].Irst_pu;
  outputSample = gR00Encoder[R00_ENCODER_B];
  rotorRaw = (uint16_t)(gR00FocEncoder.raw_angle << 2U);
  rotorValid = R00_RotorReady() ? 1U : 0U;
  rotorErrors = gR00FocEncoder.spi_errors;
  rotorErrors += gR00FocEncoder.parity_errors;
  rotorErrors += gR00FocEncoder.sensor_frame_errors;
  rotorSampleCycles = gR00FocEncoder.sample_cycles;
  rotorSpeedPu = gRotorElectricalSpeed_pu;
  /* 对齐结果和完成标志同帧复制；冻结值在 STOP 后继续保留。 */
  alignment = gEncoderAlignment;
  alignmentReference = STC_M1.Idq_ref_pu;
  alignmentCurrent = FOCVars[M1].Idq_pu;
  limitedReference = STC_M1.Idq_ref_limited_pu;
  openLoopElectricalAngle = OL_Handle_M1._Super.ElAngle;
  encoderElectricalAngle = ENCODER_M1._Super.ElAngle;
  rotorSpeedReady = R00_RotorSpeedReady() ? 1U : 0U;
  running = ((gUserApp[0].state == APP_STATE_RUN) &&
             PWMC_IsPwmEnabled(&PWM_Handle_M1._Super)) ? 1U : 0U;
  __set_PRIMASK(primask);

  float channels[VOFA_CHANNEL_COUNT] = { 0.0f };
  if (profile == VOFA_PROFILE_ENCODER_ANGLES)
  {
    encoder_motor_position_status_t position;
    const bool jointReady = encoder_motor_position_get(SystemCoreClock, &position) &&
        position.zeroValid && position.positionContinuous;
    channels[0] = (float)outputSample.raw_angle * (360.0f / AS5047P_COUNTS_PER_REVOLUTION);
    channels[1] = (float)rotorRaw * (360.0f / ENCODER_COUNTS_PER_TURN);
    channels[2] = jointReady ? (float)((double)position.positionCounts *
        (360.0 / ((double)ENCODER_COUNTS_PER_TURN * ENCODER_MOTOR_OUTPUT_RATIO))) : 999.0f;
    channels[3] = (float)R00_Encoders_OutputReady();
    channels[4] = (float)rotorValid;
    channels[5] = (float)jointReady;
  }
  else if (profile == VOFA_PROFILE_ENCODER_HEALTH)
  {
    const uint32_t nowCycles = DWT->CYCCNT;
    const float cyclesPerMs = (float)SystemCoreClock / 1000.0f;
    if (rotorSpeedReady && FOCVars[M1].polePairs != 0U)
    {
      channels[0] = FIXP30_toF(rotorSpeedPu) * Mci[M1].flashParams->scale.frequency *
          60.0f / FOCVars[M1].polePairs;
    }
    channels[1] = R00_Encoders_OutputReady() ? (float)outputSample.velocity_counts_per_second *
        (60.0f / AS5047P_COUNTS_PER_REVOLUTION) : 0.0f;
    channels[2] = outputSample.good_samples == 0U ? -1.0f :
        (float)(uint32_t)(nowCycles - outputSample.timestamp_cycles) / cyclesPerMs;
    channels[3] = rotorSampleCycles == 0U ? -1.0f :
        (float)(uint32_t)(nowCycles - rotorSampleCycles) / cyclesPerMs;
    channels[4] = (float)(outputSample.spi_errors + outputSample.parity_errors + outputSample.sensor_frame_errors);
    channels[5] = (float)rotorErrors;
  }
  else if (profile == VOFA_PROFILE_ALIGNMENT_ANGLES)
  {
    /* 对齐过程同帧观测；目标取 EAC_Exec 实际使用的 OL 角，不取上次冻结结果。 */
    const float currentScale = Mci[M1].flashParams->scale.current;
    channels[0] = FIXP30_toF(alignmentReference.D) * currentScale;
    channels[1] = FIXP30_toF(alignmentCurrent.D) * currentScale;
    channels[2] = FIXP30_toF(alignmentCurrent.Q) * currentScale;
    channels[3] = (float)rotorRaw * (360.0f / 65536.0f);
    channels[4] = FIXP30_toF(openLoopElectricalAngle) * 360.0f;
    channels[5] = (float)alignment.stage;
  }
  else if (profile == VOFA_PROFILE_ENCODER_VSS_U600)
  {
    /* Compare the virtual electrical angle with the U600 angle used by FOC. */
    const float olAngle_deg = FIXP30_toF(openLoopElectricalAngle) * 360.0f;
    const float ebAngle_deg = FIXP30_toF(encoderElectricalAngle) * 360.0f;
    const float angleScale = 360.0f / 65536.0f;

    float angleDifference_deg = ebAngle_deg - olAngle_deg;
    if (angleDifference_deg >= 180.0f) angleDifference_deg -= 360.0f;
    if (angleDifference_deg < -180.0f) angleDifference_deg += 360.0f;
    channels[0] = olAngle_deg;
    channels[1] = ebAngle_deg;
    channels[2] = angleDifference_deg;
    channels[3] = gEncoderCalibration.valid &&
        gEncoderCalibrationTable.direction == R00_RotorDirection() ?
      (float)encoder_cal_angle(&gEncoderCalibrationTable, rotorRaw) * angleScale :
      ebAngle_deg;
    float compensatedDifference_deg = olAngle_deg - channels[3];
    if (compensatedDifference_deg >= 180.0f) compensatedDifference_deg -= 360.0f;
    if (compensatedDifference_deg < -180.0f) compensatedDifference_deg += 360.0f;
    channels[4] = compensatedDifference_deg;
    channels[5] =  (float)rotorRaw * angleScale;;
  }
  else if (profile == VOFA_PROFILE_TORQUE_CLOSED_LOOP)
  {
    /* 电流控制器限幅后给定；U600 不新鲜时速度以 999 标记。 */
    const float currentScale = Mci[M1].flashParams->scale.current;
    channels[0] = FIXP30_toF(limitedReference.D) * currentScale;
    channels[1] = FIXP30_toF(alignmentCurrent.D) * currentScale;
    channels[2] = FIXP30_toF(limitedReference.Q) * currentScale;
    channels[3] = FIXP30_toF(alignmentCurrent.Q) * currentScale;
    channels[4] = ((rotorSpeedReady != 0U) && (FOCVars[M1].polePairs != 0U)) ?
        FIXP30_toF(rotorSpeedPu) * Mci[M1].flashParams->scale.frequency *
        60.0f / FOCVars[M1].polePairs : 999.0f;
    channels[5] = FIXP30_toF(encoderElectricalAngle) * 360.0f;
  }
  else if ((profile == VOFA_PROFILE_PWM_CURRENT) && (running != 0U) && (halfPeriod != 0U))
  {
    const float dutyScale = 1.0f / (float)halfPeriod;
    const float currentScale = Mci[M1].flashParams->scale.current;
    channels[0] = (float)compareU * dutyScale;
    channels[1] = (float)compareV * dutyScale;
    channels[2] = (float)compareW * dutyScale;
    channels[3] = FIXP30_toF(current.R) * currentScale;
    channels[4] = FIXP30_toF(current.S) * currentScale;
    channels[5] = FIXP30_toF(current.T) * currentScale;
  }

  vofa_send_frame(uart, channels);
}

void USART1_IRQHandler(void)
{
  HAL_UART_IRQHandler(mx_usart1_uart_gethandle());
}

void HAL_UART_TxCpltCallback(hal_uart_handle_t *uart)
{
  if (uart == mx_usart1_uart_gethandle())
  {
    gVofaTelemetryStatus.sentFrames++;
  }
}
