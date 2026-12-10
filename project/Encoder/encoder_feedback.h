#ifndef ENCODER_FEEDBACK_H
#define ENCODER_FEEDBACK_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
  /** @brief 本次唤醒过程事件序号，表示观察顺序。 */
  uint32_t eventSequence;
  /** @brief 唤醒开始 DWT 时间戳，CPU cycle。 */
  uint32_t wakeStartCycles;
  /** @brief 唤醒结束 DWT 时间戳，CPU cycle。 */
  uint32_t wakeEndCycles;
  /** @brief 唤醒过程耗时，CPU cycle。 */
  uint32_t wakeElapsedCycles;
  /** @brief 唤醒结束 nFAULT 输入是否为高电平。 */
  uint32_t wakeEndNfaultHigh;
  /** @brief 本次唤醒过程 Break 观测次数。 */
  uint32_t breakCount;
  /** @brief 首个 Break 的事件序号。 */
  uint32_t breakSequence;
  /** @brief 首个 Break 的 DWT 时间戳，CPU cycle。 */
  uint32_t breakCycles;
  /** @brief 首个 Break 时定时器 SR。 */
  uint32_t breakTimSr;
  /** @brief 首个 Break 时定时器 CNT，timer count。 */
  uint32_t breakTimCnt;
  /** @brief 首个 Break 时故障 GPIO 输入寄存器。 */
  uint32_t breakGpioIdr;
  /** @brief 首个 Break 时 MCSDK 状态机值。 */
  uint32_t breakMcState;
  /** @brief 本次唤醒过程 FOC 超时观测次数。 */
  uint32_t durationCount;
  /** @brief 首个 FOC 超时的事件序号。 */
  uint32_t durationSequence;
  /** @brief 首个 FOC 超时的 DWT 时间戳，CPU cycle。 */
  uint32_t durationCycles;
  /** @brief 首个 FOC 超时的定时器 SR。 */
  uint32_t durationTimSr;
  /** @brief 首个 FOC 超时的定时器 CNT，timer count。 */
  uint32_t durationTimCnt;
  /** @brief 首个 FOC 超时的 FOC 执行耗时，CPU cycle。 */
  uint32_t durationFocCycles;
  /** @brief 首个 FOC 超时的 MCSDK 状态机值。 */
  uint32_t durationMcState;
} Drive101_Diag_t;

extern volatile Drive101_Diag_t gDrive101Diag;
extern volatile int32_t gRotorElectricalSpeed_pu;
extern volatile uint32_t gFocExecutionCycles, gFocExecutionCyclesMax;
extern volatile uint32_t gEncoderFocSampleTimestampCycles;
extern volatile uint32_t gEncoderFocRawAngle, gEncoderFocSequence;
extern volatile uint32_t gEncoderFocSampleAgeCycles, gEncoderFocSampleAgeCyclesMax;

bool R00_RotorReady(void);
bool R00_RotorSpeedReady(void);
void R00_RotorUpdateFeedback(void);
int8_t R00_RotorDirection(void);
void R00_RotorSetAlignment(uint16_t rawU16, uint32_t mechanicalQ30, int8_t direction);
void R00_RotorClearAlignment(void);
bool R00_RotorRestoreAlignment(void);
uint32_t R00_RotorMechanicalOffsetQ30(void);
uint32_t R00_RotorElectricalOffsetQ30(void);
void R00_Encoders_StartTim2Scheduler(void);

#endif
