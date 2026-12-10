#ifndef ENCODER_CONFIG_H
#define ENCODER_CONFIG_H

#include "../generated/middleware/motor_parameters.h"

/* Preview sign before the U600 alignment verifies the installed direction. */
#define R00_U600_PREVIEW_DIRECTION (-1)
#define R00_U600_SPEED_FILTER_TAU_MS 20U
#define ENCODER_MOTOR_OUTPUT_RATIO MOTOR_GEAR_RATIO_M1
#define ENCODER_TIM2_COMPARE_TICKS 10U
#define ENCODER_TIM2_IRQ_PRIORITY 2U
#define ENCODER_POSITION_TIMEOUT_MS 10U
#define ENCODER_COUNTS_PER_TURN 65536UL /* 14-bit AS5047P angle expanded to 16 bits. */

#endif
