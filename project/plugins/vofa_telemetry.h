#ifndef VOFA_TELEMETRY_H
#define VOFA_TELEMETRY_H

#include <stdint.h>

/* All profiles use six JustFloat channels. Select profile in IAR Watch. */
typedef enum
{
  VOFA_PROFILE_PWM_CURRENT = 0,
  VOFA_PROFILE_ADC_RAW = 1, /* Disabled: no raw-ADC samples are captured in the active path. */
  VOFA_PROFILE_ENCODER_ANGLES = 2,
  VOFA_PROFILE_ENCODER_HEALTH = 3,
  /** @brief 沿用值 4：Id 给定/反馈、Iq 反馈、U600 原始机械角、OL 目标电角度、对齐阶段。 */
  VOFA_PROFILE_ALIGNMENT_ANGLES = 4,
  /** @brief OL/U600 电角度、原始角差、试验补偿角、补偿角差、U600 原始机械角。 */
  VOFA_PROFILE_ENCODER_VSS_U600 = 5,
  /** @brief VSS、无偏置 U600、强拉偏置 U600、正反平均 LUT 角、强拉来源及合成偏置。 */
  VOFA_PROFILE_ALIGNMENT_LUT_COMPARE = 6,
  /** @brief 转矩闭环：限幅后 Id/Iq 给定与反馈、U600 转速及电角度。 */
  VOFA_PROFILE_TORQUE_CLOSED_LOOP = 7,
  /** @brief 电流环诊断：期望Iq/实际Iq A、PWM角补偿°e、dq轴限幅占用率%、EB电角度°e、FOC样本年龄μs。 */
  VOFA_PROFILE_CURRENT_DIAGNOSTIC = 8,
  /** @brief 速度环：斜坡速度给定/EB反馈rpm、限幅后Iq给定/反馈A、Id反馈A、dq矢量占用%。 */
  VOFA_PROFILE_SPEED_DIAGNOSTIC = 9,
  /** @brief MIT: output position/velocity references and feedback, Iq command and measured Iq. */
  VOFA_PROFILE_MIT_DIAGNOSTIC = 10,
  /** @brief VSS, U600, signed angle difference, U600 valid, alignment valid, alignment stage. */
  VOFA_PROFILE_R00_U600_ALIGNMENT = 11
} VofaTelemetryProfile_t;

typedef struct
{
  uint32_t rawU;
  uint32_t rawV;
  uint32_t rawW;
  uint32_t sampleCount;
  uint32_t timestampCycles;
} VofaAdcSample_t;

typedef struct
{
  uint32_t profile;
  uint32_t sentFrames;
  uint32_t failedFrames;
  uint32_t sampleIntervalLast_us;  /* Actual DWT time between frame attempts. */
  uint32_t sampleIntervalMax_us;
} VofaTelemetryStatus_t;

extern volatile VofaTelemetryStatus_t gVofaTelemetryStatus;
extern volatile VofaAdcSample_t gVofaAdcSample;

void VofaTelemetry_Init(void);
void VofaTelemetry_Tick2kHz(void);
/* Optional raw-ADC diagnostic hook; not called from the active PWM sample path. */
void VofaTelemetry_CaptureAdcRaw(uint32_t rawU, uint32_t rawV, uint32_t rawW);

#endif
