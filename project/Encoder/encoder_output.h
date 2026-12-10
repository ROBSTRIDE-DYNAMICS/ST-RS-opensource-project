#ifndef ENCODER_OUTPUT_H
#define ENCODER_OUTPUT_H

#include <stdbool.h>
#include <stdint.h>

/* Joint position derived from the U600 motor angle and the reduction ratio. */
typedef struct
{
  uint8_t valid;
  uint8_t zeroValid;
  uint8_t positionContinuous;
  int64_t positionCounts; /* Motor encoder counts from the captured joint zero. */
  float motorSpeed_rpm;
  uint32_t timestampCycles;
} encoder_motor_position_status_t;

void encoder_motor_position_init(void);
void encoder_motor_position_request_zero(void);
bool encoder_motor_position_zero_raw(uint16_t *raw);
void encoder_motor_position_restore_zero(uint16_t raw);
void encoder_motor_position_update(uint16_t rawAngle, uint32_t timestampCycles,
                                   uint32_t coreClockHz);
bool encoder_motor_position_get(uint32_t coreClockHz,
                                encoder_motor_position_status_t *status);

#endif
