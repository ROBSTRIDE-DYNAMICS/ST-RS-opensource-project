#ifndef AS5047P_H
#define AS5047P_H

#include <stdbool.h>
#include <stdint.h>

#define AS5047P_COUNTS_PER_REVOLUTION 16384U
#define AS5047P_REG_NOP       0x0000U
#define AS5047P_REG_ERRFL     0x0001U
#define AS5047P_REG_DIAAGC    0x3FFCU
#define AS5047P_REG_MAG       0x3FFDU
#define AS5047P_REG_ANGLECOM  0x3FFFU
#define AS5047P_FRAME_ERROR   0x4000U
#define AS5047P_FRAME_DATA    0x3FFFU

typedef int (*as5047p_transfer16_t)(uint8_t channel, uint16_t tx, uint16_t *rx);

/** @brief 物理通道的最新读数及诊断。计数以 16384 counts/机械圈为单位。 */
typedef struct
{
  uint16_t raw_angle;
  uint16_t diagnostic;                  /**< DIAAGC，含 LF / COF / MAGH / MAGL。 */
  uint16_t magnitude;                   /**< MAG 寄存器。 */
  uint16_t error_flags;                 /**< 最近一次 ERRFL 非零值。 */
  uint8_t agc;
  bool online;                          /**< 本轮探测通过，断线或协议异常时置 false。 */
  bool valid;                           /**< 本次角度有效，停采期间置 false。 */
  int64_t position_counts;              /**< 当前连续读角区间内的软件解圈。 */
  int32_t velocity_counts_per_second;
  uint32_t timestamp_cycles;            /**< 最近成功角度的读取起始 CPU 周期。 */
  uint32_t good_samples;
  uint32_t spi_errors;
  uint32_t parity_errors;
  uint32_t sensor_frame_errors;
} as5047p_sample_t;

typedef struct
{
  as5047p_sample_t sample;
  as5047p_transfer16_t transfer16;
  uint8_t channel;
  uint32_t core_clock_hz;
  uint16_t previous_raw_angle;
  bool has_previous_angle;
  int64_t velocity_window_position_counts;
  uint32_t velocity_window_start_cycles;
} as5047p_t;

void as5047p_init(as5047p_t *device, uint8_t channel, uint32_t core_clock_hz,
                  as5047p_transfer16_t transfer16);
bool as5047p_even_parity(uint16_t word);
uint16_t as5047p_read_command(uint16_t address);
bool as5047p_diagnostics_ready(uint16_t diagnostic);
void as5047p_update_angle(as5047p_t *device, uint16_t angle, uint32_t sample_cycles);
int as5047p_probe(as5047p_t *device);
int as5047p_read_diagnostics(as5047p_t *device);
int as5047p_read_angle(as5047p_t *device, uint32_t sample_cycles);
void as5047p_pause(as5047p_t *device);

#endif /* AS5047P_H */
