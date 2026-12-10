#ifndef ENCODER_CALIBRATION_MATH_H
#define ENCODER_CALIBRATION_MATH_H
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
/* 纯计算模块：角度单位为每圈 65536 count，采样和驱动由调用方负责。 */
#define ENCODER_CAL_BINS 256U
#define ENCODER_CAL_MAX_SAMPLES 4096U
typedef struct {
  int32_t sum[2][ENCODER_CAL_BINS];
  uint16_t count[2][ENCODER_CAL_BINS];
  uint16_t anchorError;
  uint8_t polePairs;
  int8_t direction;
} encoder_cal_accumulator_t;
typedef struct {
  uint16_t anchorError;
  int16_t correction[ENCODER_CAL_BINS];
  uint8_t polePairs;
  int8_t direction;
} encoder_cal_table_t;
/* 周期差的范围 [-32768, 32767]，恰好半圈取负。 */
static inline int32_t encoder_cal_diff(uint16_t a, uint16_t b) {
  return (int32_t)(((uint32_t)a - b + 32768U) & 65535U) - 32768;
}
/* 使用强拉点建立参考；reference 为开环电角，raw 为 EB 机械角。 */
static inline bool encoder_cal_begin(encoder_cal_accumulator_t *a, uint16_t raw,
                                    uint16_t reference, uint8_t poles, int8_t direction) {
  if (!a || !poles || (direction != 1 && direction != -1)) return false;
  memset(a, 0, sizeof(*a));
  a->polePairs = poles; a->direction = direction;
  a->anchorError = (uint16_t)((int32_t)reference - (int32_t)direction * raw * poles);
  return true;
}
/* 需要时序对应的原始角及参考角；reverse 只能为 0 或 1。 */
static inline bool encoder_cal_add(encoder_cal_accumulator_t *a, uint8_t reverse,
                                  uint16_t raw, uint16_t reference) {
  if (!a || !a->polePairs || reverse > 1U) return false;
  const uint16_t i = raw >> 8;
  if (a->count[reverse][i] >= ENCODER_CAL_MAX_SAMPLES) return false;
  const uint16_t error = (uint16_t)((int32_t)reference - (int32_t)a->direction * raw * a->polePairs);
  a->sum[reverse][i] += encoder_cal_diff(error, a->anchorError);
  ++a->count[reverse][i];
  return true;
}
/* 各方向先独立求均值、再等权平均；覆盖不全时不改变输出。 */
static inline bool encoder_cal_finish(const encoder_cal_accumulator_t *a,
                                     encoder_cal_table_t *out, uint16_t limit) {
  if (!a || !out || !a->polePairs || limit > 32767U) return false;
  /* 校验与写入分两遍，失败时不修改输出，避免在中频中断栈上分配整表。
   * 调用方须保证累计数据在两遍之间不再修改，且发布前 valid 保持为 0。 */
  for (uint16_t i = 0; i < ENCODER_CAL_BINS; ++i) {
    if (!a->count[0][i] || !a->count[1][i]) return false;
    int32_t f = a->sum[0][i] / a->count[0][i];
    int32_t b = a->sum[1][i] / a->count[1][i];
    if (f > limit || f < -(int32_t)limit || b > limit || b < -(int32_t)limit) return false;
  }
  out->anchorError = a->anchorError;
  out->polePairs = a->polePairs;
  out->direction = a->direction;
  for (uint16_t i = 0; i < ENCODER_CAL_BINS; ++i) {
    int32_t f = a->sum[0][i] / a->count[0][i];
    int32_t b = a->sum[1][i] / a->count[1][i];
    out->correction[i] = (int16_t)((f + b) / 2);
  }
  return true;
}
/* 以分箱中心为节点做跨圈线性插值，输出电角 count。 */
static inline uint16_t encoder_cal_angle(const encoder_cal_table_t *t, uint16_t raw) {
  const uint16_t centered = (uint16_t)(raw - 128U);
  const uint16_t i = centered >> 8;
  const uint16_t next = (i + 1U) & 255U;
  const int32_t fraction = centered & 255U;
  const int32_t correction = t->correction[i] +
    ((int32_t)(t->correction[next] - t->correction[i]) * fraction) / 256;
  return (uint16_t)((int32_t)t->direction * raw * t->polePairs + t->anchorError + correction);
}
#endif
