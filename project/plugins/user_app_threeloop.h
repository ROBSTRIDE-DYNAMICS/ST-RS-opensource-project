#ifndef USER_APP_THREELOOP_H
#define USER_APP_THREELOOP_H

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#define APP_MIT_MAX_TORQUE_CONSTANT_NM_PER_A 100.0f
#define APP_MIT_POSITION_LIMIT_RAD 12.566370614359172954f

/** @brief Position stiffness may act only within the absolute CAN position range. */
static inline bool APP_MitPositionsInRange(float_t measured_rad, float_t reference_rad)
{
  return fabsf(measured_rad) < APP_MIT_POSITION_LIMIT_RAD &&
         fabsf(reference_rad) < APP_MIT_POSITION_LIMIT_RAD;
}

/** @brief 双向实测的关节输出转矩/电机 Iq 峰值电流斜率，Nm/A；0 表示未标定。 */
#ifndef APP_MIT_CALIBRATED_POS_NM_PER_A
#define APP_MIT_CALIBRATED_POS_NM_PER_A 0.0f
#endif
#ifndef APP_MIT_CALIBRATED_NEG_NM_PER_A
#define APP_MIT_CALIBRATED_NEG_NM_PER_A 0.0f
#endif

/** @brief 标明是否使用双向实测系数换算 MIT 总转矩。 */
static inline bool APP_MitHasTorqueCalibration(void)
{
  return APP_MIT_CALIBRATED_POS_NM_PER_A >= 0.001f &&
         APP_MIT_CALIBRATED_POS_NM_PER_A <= APP_MIT_MAX_TORQUE_CONSTANT_NM_PER_A &&
         APP_MIT_CALIBRATED_NEG_NM_PER_A >= 0.001f &&
         APP_MIT_CALIBRATED_NEG_NM_PER_A <= APP_MIT_MAX_TORQUE_CONSTANT_NM_PER_A;
}

/** @brief 按 MIT 总请求转矩的符号选取已标定的斜率，返回 Nm/A。 */
static inline float_t APP_MitCalibratedTorqueConstant(float_t torque_Nm)
{
  return torque_Nm < 0.0f ? APP_MIT_CALIBRATED_NEG_NM_PER_A : APP_MIT_CALIBRATED_POS_NM_PER_A;
}

typedef enum
{
  APP_STATE_IDLE = 0,
  APP_STATE_STARTING,
  APP_STATE_RUN,
  APP_STATE_STOPPING,
  APP_STATE_FAULT,
  APP_STATE_SAVING_ALIGNMENT   /**< 5，PWM 关闭，等待 Flash 写入及读回。 */
} APP_State_t;

typedef enum
{
  APP_CTRL_MODE_VOLTAGE_OPEN = 0, /* Open-loop V/F debug mode. */
  APP_CTRL_MODE_CURRENT_OPEN = 1, /* Open-loop electrical angle + closed Id/Iq current loops. */
  APP_CTRL_MODE_TORQUE = 2,       /* Encoder angle + closed Id/Iq current loops. */
  APP_CTRL_MODE_SPEED = 3,        /* Encoder angle + speed loop + closed Id/Iq current loops. */
  APP_CTRL_MODE_MIT = 4           /* Output-side impedance loop; motor-side encoder plus captured joint zero. */
} APP_CtrlMode_t;

typedef struct
{
  /* Editable voltage-open-loop commands. */
  float_t electricalFrequency_Hz; /* Signed electrical frequency. */
  uint16_t durationms;            /* Frequency ramp duration; 0 means immediate. */
  float_t voltageAmplitude_pu;    /* V/F D-axis amplitude at commanded frequency. */
  float_t vfBoost_pu;              /* V/F modulation amplitude at zero electrical frequency. */

  float_t liveElectricalAngle_pu;  /* VSS electrical angle, 0 <= angle < 1 turn. */
} APP_VFMode_t;

typedef struct
{
  /* Commands for the VSS angle and closed d/q current loops. */
  float_t electricalFrequency_Hz; /* Signed VSS electrical frequency. */
  uint16_t durationms;            /* Frequency ramp time in ms. */
  float_t idReference_A;         /* D-axis current target in A. */
  float_t iqReference_A;         /* Q-axis current target in A. */

  float_t liveElectricalAngle_pu; /* VSS electrical angle, 0 <= angle < 1 turn. */
} APP_OpenCurrMode_t;

typedef struct
{
  float_t idReference_A;
  float_t iqReference_A;
  uint16_t durationms;            /* Torque current ramp duration. */
} APP_TorqueMode_t;

typedef struct
{
  float_t speedReference_rpm;     /* Motor mechanical rpm. */
  float_t idReference_A;
  uint16_t durationms;            /* Speed ramp duration. */
} APP_SpeedMode_t;

typedef struct
{
  /* Editable MIT commands; output-side units. */
  float_t positionReference_rad;       /* Relative to the RAM output zero. */
  float_t velocityReference_rad_s;
  float_t kp_Nm_per_rad;
  float_t kd_Nm_s_per_rad;
  float_t torqueFeedforward_Nm;
  float_t torqueConstant_Nm_per_A;      /**< 未配置双向实测标定时使用的关节侧名义 Nm/A。 */
  uint8_t outputZeroReq;               /* Capture the joint zero while stopped. */

  /* Firmware-owned MIT readouts. */
  float_t position_rad;
  float_t velocity_rad_s;
  float_t torqueCommand_Nm;
  float_t iqCommand_A;
  uint8_t ready;                        /* Fresh motor encoder, captured joint zero and continuous position. */
  uint8_t outputZeroAccepted;
} APP_MITMode_t;

typedef struct
{
  uint8_t forceEncoderAlignmentReq; /* Re-align FOC on next closed-loop start. */
  uint8_t stopAfterAlignment;       /* 1: force alignment then STOP; defaults to 1 for Watch. */
  uint8_t saveAlignmentReq;          /* Save the current FOC offset while stopped. */
  uint8_t saveAlignmentStatus;       /* 0 idle, 1 pending, 2 verified, 3 rejected, 4 failed. */
} APP_Alignment_t;

typedef struct
{
  /* Commands: editable in IAR Watch/Live Watch. */
  uint8_t EnableRun;
  uint8_t forceRecalibrationReq;  /* Consumed on next idle start. */
  APP_CtrlMode_t ctrlMode;        /* Change while stopped, then EnableRun=1. */
  float_t currentLimit_A;          /* Positive d/q reference limit in A. Phase trips use a board threshold. */
  APP_VFMode_t VFMode;
  APP_OpenCurrMode_t OpenCurrMode;
  APP_TorqueMode_t TorqueMode;
  APP_SpeedMode_t SpeedMode;
  APP_MITMode_t MITMode;
  APP_Alignment_t FOCAlignment;

  /* Application status: firmware-owned; do not edit. */
  APP_State_t state;
  uint8_t commandError;          /* 1=invalid, 2=start rejected, 3=encoder unavailable, 4=mode changed while active, 6=MIT motor position unavailable. */

  /* Bench readouts in physical units; MC/encoder detail stays in its source object. */
  uint32_t currentFaults;
  uint32_t occurredFaults;
  uint16_t busVoltage_V;
  int16_t temperature_C;
  float_t measuredId_A;
  float_t measuredIq_A;
  uint8_t rotorReady;            /* Fresh U600 motor encoder sample. */
  uint8_t outputReady;           /* Fresh U601 output encoder sample. */
} UserApp_t;

extern volatile UserApp_t gUserApp[1];

void UserApp_Init(void);
void APP_ThreeLoop_SwitchTask(void);

/** @brief 中频提交有效的 MIT 位置给定，连续给定从当前插补点接续。
 * @param[in] target_rad 本次目标位置，输出端 rad。
 * @param[in] kp_Nm_per_rad 本次位置增益，零值撤销位置控制。
 * @param[in] measured_rad 当前连续关节位置，输出端 rad，用作首次接入的起点。
 */
void APP_CommitMitPosition(float_t target_rad, float_t kp_Nm_per_rad, float_t measured_rad);

#endif
