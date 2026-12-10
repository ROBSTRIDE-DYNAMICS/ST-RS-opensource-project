#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

/* R00 uses Watch for control and USART1 for read-only diagnostics. */
#ifndef BOARD_VOFA_ENABLED
#define BOARD_VOFA_ENABLED                1
#endif
/* Choose one read-only protocol for USART1. */
#define BOARD_TTL_DIAG_ENABLED            (!BOARD_VOFA_ENABLED)

/* J201 motor NTC model for telemetry. Confirm R25 and beta for the fitted sensor. */
#ifndef BOARD_MOTOR_NTC_R25_OHM
#define BOARD_MOTOR_NTC_R25_OHM           10000.0f
#endif
#ifndef BOARD_MOTOR_NTC_BETA_K
#define BOARD_MOTOR_NTC_BETA_K            3950.0f
#endif

#define BOARD_OPEN_LOOP_DEFAULT_HZ        2.0f
#define BOARD_OPEN_LOOP_DEFAULT_DUTY_PU   0.01f
#define BOARD_OPEN_LOOP_RAMP_MS           500U
#define BOARD_OPEN_LOOP_MAX_HZ            5.0f
#define BOARD_OPEN_LOOP_MAX_DUTY_PU       0.03f
/* Software phase-current trip in A peak, shared by all PWM control modes. */
#define BOARD_OPEN_LOOP_PHASE_TRIP_A      2.0f

#endif /* BOARD_CONFIG_H */
