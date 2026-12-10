#ifndef R00_ENCODERS_H
#define R00_ENCODERS_H

#include "as5047p.h"

/* 按 PCB 物理通道编号，首次编码器闭环使用 U600 电机侧。 */
typedef enum
{
  R00_ENCODER_A = 0,  /**< U600 / SPI3。 */
  R00_ENCODER_B,      /**< U601 / SPI1。 */
  R00_ENCODER_COUNT
} r00_encoder_channel_t;

/** @brief IAR Watch 观测用，由主循环降采样发布。 */
extern volatile as5047p_sample_t gR00Encoder[R00_ENCODER_COUNT];
extern volatile bool gR00EncoderPolling;
/** @brief Watch 写 1 可在电流开环 RUN 时同时读 U601。U600 每个 FOC 周期采样。 */
extern volatile bool gR00EncoderRunDiagEnable;

/** @brief 同一 ADC/FOC 拍的 U600 和 VSS 观测，由 FOC 发布。 */
typedef struct
{
  uint32_t foc_cycles;
  uint32_t sample_cycles;
  uint32_t sequence;
  uint32_t age_cycles;
  uint32_t missed;
  uint32_t spi_errors;
  uint32_t parity_errors;
  uint32_t sensor_frame_errors;
  uint32_t segment;
  uint32_t rotor_count;       /**< 累计机械角，65536 计数/圈，按 uint32_t 回卷。 */
  uint32_t vss_count;         /**< 累计 VSS 电角，65536 计数/圈，按 uint32_t 回卷。 */
  uint32_t vss_angle_q30;     /**< 本次 Park 所用 VSS 电角，Q30 圈。 */
  uint16_t raw_angle;         /**< U600 ANGLECOM，14 位机械角。 */
  uint16_t diagnostic;
  uint16_t magnitude;
  uint16_t error_flags;
  bool valid;                 /**< 同周期、未消费且在 FOC 年龄预算内。 */
  bool tracking;              /**< 有效样本，且正在使用 VSS 开环运行。 */
} r00_foc_encoder_sample_t;

extern volatile r00_foc_encoder_sample_t gR00FocEncoder;

void R00_Encoders_Init(void);
void R00_Encoders_Poll(void);
bool R00_Encoders_OutputReady(void);
void R00_Encoders_Tim2IRQ(void);
void R00_Encoders_FocSync(uint32_t focCycles, uint32_t vssAngleQ30, bool openRun);
void R00_Encoders_CopyFocSample(r00_foc_encoder_sample_t *sample);
/** @brief Copy a fresh, magnetically healthy U600 sample in 65536 counts/turn. */
bool R00_Encoders_RotorSample(uint16_t *angleU16, uint32_t *sampleCycles);

#endif /* R00_ENCODERS_H */
