#ifndef ENCODER_SPEED_MATH_H
#define ENCODER_SPEED_MATH_H

#include <stdint.h>
#include <stdbool.h>
#include <limits.h>

/**
 * @brief 根据实际采样间隔计算电速度并安全滤波。
 * @param deltaQ30 展开后的机械角差，Q30/机械圈，不包含半圈歧义值。
 * @param elapsedCycles 两个样本的 DWT 周期差，允许计数器回绕。
 * @param clockHz DWT 频率，Hz；当前平台与 SystemCoreClock 相同。
 * @param polePairs 电机极对数。
 * @param frequencyScaleHz MCSDK 电频率标幺基值，Hz。
 * @param previous 前一次滤波值，Q30。
 * @param alpha 滤波系数，Q30，范围 0..1。
 * @param result 输出滤波电速度，Q30；失败时不写入。
 * @retval true 计算有效；false 表示间隔、范围或输入无效。
 */
static inline bool encoder_speed_calculate(int32_t deltaQ30, uint32_t elapsedCycles,
                                            uint32_t clockHz, uint32_t polePairs,
                                            uint32_t frequencyScaleHz, int32_t previous,
                                            int32_t alpha, int32_t *result)
{
  if ((result == 0) || (elapsedCycles == 0U) || (clockHz == 0U) ||
      (elapsedCycles > clockHz / 200U) || (polePairs == 0U) ||
      (frequencyScaleHz == 0U) || (alpha < 0) || (alpha > 1073741824L) ||
      (deltaQ30 <= -536870912L) || (deltaQ30 >= 536870912L)) return false;

  const uint64_t magnitude = (deltaQ30 < 0) ? (uint64_t)(-(int64_t)deltaQ30) : (uint64_t)deltaQ30;
  if (magnitude > (uint64_t)INT64_MAX / polePairs / clockHz) return false;
  const uint64_t numerator = magnitude * polePairs * clockHz;
  const uint64_t denominator = (uint64_t)elapsedCycles * frequencyScaleHz;
  const uint64_t scaled = numerator / denominator;
  if (scaled > (uint64_t)INT32_MAX + (deltaQ30 < 0 ? 1U : 0U)) return false;
  const int64_t speed = (deltaQ30 < 0) ? -(int64_t)scaled : (int64_t)scaled;
  const int64_t difference = speed - previous;
  const int64_t filtered = (int64_t)previous + (difference * alpha) / 1073741824LL;
  if ((filtered > INT32_MAX) || (filtered < INT32_MIN)) return false;
  *result = (int32_t)filtered;
  return true;
}
#endif
