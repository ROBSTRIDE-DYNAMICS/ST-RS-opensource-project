/* 协议与读角算法来自 200W_Joint_Module 的 AS5047P 驱动。 */
#include "as5047p.h"

#define AS5047P_DIAAGC_VALID_MASK  0x0FFFU
#define AS5047P_DIAAGC_LF          0x0100U
#define AS5047P_DIAAGC_COF         0x0200U

#define AS5047P_FRAME_PARITY  0x8000U
#define AS5047P_FRAME_READ    0x4000U
/* 20 ms 速度估算窗口，对测量差分做一阶滤波。 */
#define AS5047P_VELOCITY_WINDOW_MS       20U
#define AS5047P_VELOCITY_FILTER_SHIFT     2U
#define AS5047P_VELOCITY_ZERO_DELTA_COUNTS 2LL

bool as5047p_even_parity(uint16_t word)
{
  /* 折叠 16 bit，末位为奇偶校验结果。 */
  uint16_t folded = word;
  folded ^= (uint16_t)(folded >> 8);
  folded ^= (uint16_t)(folded >> 4);
  folded ^= (uint16_t)(folded >> 2);
  folded ^= (uint16_t)(folded >> 1);
  return (folded & 1U) == 0U;
}

uint16_t as5047p_read_command(uint16_t address)
{
  uint16_t command = (uint16_t)(AS5047P_FRAME_READ
                                | (address & AS5047P_FRAME_DATA));
  if (!as5047p_even_parity(command))
  {
    command |= AS5047P_FRAME_PARITY;
  }
  return command;
}

/** @brief 收发一个 16 位帧，失败时作废本次角度。 */
static int transfer_frame(as5047p_t *device, uint16_t address, uint16_t *response)
{
  if (device->transfer16(device->channel, as5047p_read_command(address), response) == 0)
  {
    return 0;
  }
  device->sample.spi_errors++;
  as5047p_pause(device);
  return -1;
}

/** @brief 检查应答的偶校验及协议错误位。ERRFL 的 EF 描述此前的错误。 */
static int validate_response(as5047p_t *device, uint16_t response, bool allow_error_flag)
{
  if (!as5047p_even_parity(response))
  {
    device->sample.parity_errors++;
  }
  else if (!allow_error_flag && (response & AS5047P_FRAME_ERROR) != 0U)
  {
    device->sample.sensor_frame_errors++;
  }
  else
  {
    return 0;
  }
  as5047p_pause(device);
  return -1;
}

/** @brief 读命令的响应在下一个独立 CS 帧返回。 */
static int read_register(as5047p_t *device, uint16_t address, uint16_t *data)
{
  uint16_t response;
  if (transfer_frame(device, address, &response) != 0 ||
      transfer_frame(device, AS5047P_REG_NOP, &response) != 0 ||
      validate_response(device, response, false) != 0)
  {
    return -1;
  }
  *data = response & AS5047P_FRAME_DATA;
  return 0;
}

void as5047p_init(as5047p_t *device, uint8_t channel, uint32_t core_clock_hz,
                  as5047p_transfer16_t transfer16)
{
  *device = (as5047p_t){0};
  device->channel = channel;
  device->core_clock_hz = core_clock_hz;
  device->transfer16 = transfer16;
}

void as5047p_pause(as5047p_t *device)
{
  device->sample.valid = false;
  device->sample.online = false;
  device->sample.velocity_counts_per_second = 0;
  /* 停采或通信中断时，无法确认断点前后经过了几圈。 */
  device->has_previous_angle = false;
}

bool as5047p_diagnostics_ready(uint16_t diagnostic)
{
  /* LF also distinguishes a ready device from a parity-correct stuck-low reply. */
  return (diagnostic & (uint16_t)~AS5047P_DIAAGC_VALID_MASK) == 0U &&
         (diagnostic & (AS5047P_DIAAGC_LF | AS5047P_DIAAGC_COF)) == AS5047P_DIAAGC_LF;
}

int as5047p_read_diagnostics(as5047p_t *device)
{
  uint16_t diagnostic;
  uint16_t magnitude;

  if (read_register(device, AS5047P_REG_DIAAGC, &diagnostic) != 0 ||
      read_register(device, AS5047P_REG_MAG, &magnitude) != 0)
  {
    return -1;
  }
  device->sample.diagnostic = diagnostic;
  device->sample.magnitude = magnitude;
  device->sample.agc = (uint8_t)diagnostic;
  if (!as5047p_diagnostics_ready(diagnostic))
  {
    as5047p_pause(device);
    return -1;
  }
  device->sample.online = true;
  return 0;
}

/** @brief 读清 ERRFL，以额外一帧确认流水线恢复，再探测诊断寄存器。 */
int as5047p_probe(as5047p_t *device)
{
  uint16_t response;
  if (transfer_frame(device, AS5047P_REG_ERRFL, &response) != 0 ||
      transfer_frame(device, AS5047P_REG_NOP, &response) != 0 ||
      validate_response(device, response, true) != 0)
  {
    return -1;
  }
  if ((response & AS5047P_FRAME_DATA) != 0U)
  {
    device->sample.error_flags = response & AS5047P_FRAME_DATA;
  }
  if (transfer_frame(device, AS5047P_REG_NOP, &response) != 0 ||
      validate_response(device, response, false) != 0)
  {
    return -1;
  }
  return as5047p_read_diagnostics(device);
}

static void update_velocity(as5047p_t *device, uint32_t sample_cycles)
{
  const uint32_t elapsed = sample_cycles - device->velocity_window_start_cycles;
  const uint32_t window = (device->core_clock_hz / 1000U) * AS5047P_VELOCITY_WINDOW_MS;
  if (window == 0U || elapsed < window)
  {
    return;
  }
  const int64_t delta = device->sample.position_counts - device->velocity_window_position_counts;
  const int64_t instantaneous =
      (delta >= -AS5047P_VELOCITY_ZERO_DELTA_COUNTS && delta <= AS5047P_VELOCITY_ZERO_DELTA_COUNTS)
      ? 0 : (delta * device->core_clock_hz) / elapsed;
  device->sample.velocity_counts_per_second +=
      (int32_t)((instantaneous - device->sample.velocity_counts_per_second) /
                (1U << AS5047P_VELOCITY_FILTER_SHIFT));
  device->velocity_window_position_counts = device->sample.position_counts;
  device->velocity_window_start_cycles = sample_cycles;
}

void as5047p_update_angle(as5047p_t *device, uint16_t angle, uint32_t sample_cycles)
{
  if (!device->has_previous_angle)
  {
    device->sample.position_counts = angle;
    device->velocity_window_position_counts = angle;
    device->velocity_window_start_cycles = sample_cycles;
    device->has_previous_angle = true;
  }
  else
  {
    int32_t delta = (int32_t)angle - device->previous_raw_angle;
    const int32_t turn = AS5047P_COUNTS_PER_REVOLUTION;
    if (delta > turn / 2)
    {
      delta -= turn;
    }
    else if (delta < -turn / 2)
    {
      delta += turn;
    }
    device->sample.position_counts += delta;
    update_velocity(device, sample_cycles);
  }
  device->previous_raw_angle = angle;
  device->sample.raw_angle = angle;
  device->sample.timestamp_cycles = sample_cycles;
  device->sample.good_samples++;
  device->sample.valid = true;
}

int as5047p_read_angle(as5047p_t *device, uint32_t sample_cycles)
{
  uint16_t angle;
  if (!device->sample.online || read_register(device, AS5047P_REG_ANGLECOM, &angle) != 0)
  {
    return -1;
  }
  as5047p_update_angle(device, angle, sample_cycles);
  return 0;
}
