#include "user_app_threeloop.h"
#include "vofa_telemetry.h"
#include "easymotor_can.h"
#include <stddef.h>
#include "mc_config.h"
#include "mc_app_fct.h"
#include "drive_parameters.h"
#include "../Encoder/encoder_feedback.h"
#include "../Encoder/encoder_output.h"
#include "../Encoder/encoder_alignment.h"
#include "../Encoder/encoder_alignment_flash.h"
#include "../Encoder/r00_encoders.h"
#include "../Encoder/encoder_config.h"

#define APP_TWO_PI 6.2831853071795864769f
#define APP_MIT_MAX_POSITION_ERROR_RAD 25.132741228718345907f
#define APP_MIT_MAX_VELOCITY_RAD_S 15.0f
#define APP_MIT_MAX_KP_NM_PER_RAD 5000.0f
#define APP_MIT_MAX_KD_NM_S_PER_RAD 100.0f
#define APP_MIT_INTERPOLATION_DEFAULT_MS 20U /**< 200W 首条有效位置给定的过渡时间。 */
#define APP_MIT_INTERPOLATION_MIN_MS 5U      /**< 连续给定的最短过渡时间。 */
#define APP_MIT_INTERPOLATION_MAX_MS 50U     /**< 连续给定的最长过渡时间。 */

volatile UserApp_t gUserApp[1] =
{
  { .EnableRun = 0U,
    .FOCAlignment = { .stopAfterAlignment = 1U },
    .ctrlMode = APP_CTRL_MODE_VOLTAGE_OPEN,
    .currentLimit_A = BOARD_OPEN_LOOP_PHASE_TRIP_A,
    .VFMode = {
      .electricalFrequency_Hz = BOARD_OPEN_LOOP_DEFAULT_HZ,
      .durationms = BOARD_OPEN_LOOP_RAMP_MS,
      .voltageAmplitude_pu = BOARD_OPEN_LOOP_DEFAULT_DUTY_PU
    },
    .OpenCurrMode = {
      .electricalFrequency_Hz = BOARD_OPEN_LOOP_DEFAULT_HZ,
      .durationms = BOARD_OPEN_LOOP_RAMP_MS
    },
    .TorqueMode = { .durationms = BOARD_OPEN_LOOP_RAMP_MS },
    .SpeedMode = { .durationms = BOARD_OPEN_LOOP_RAMP_MS } }
};

static bool sStartIssued;
static bool sRampValid;
static float_t sFrequency;
static uint16_t sDuration;
static APP_CtrlMode_t sMode;
static bool sTorqueRampValid;
static float_t sTorqueTarget_A;
static uint16_t sTorqueDurationms;

/** @brief MIT 位置线性插补，仅由 1 kHz 中频任务及其 CAN 命令处理访问。 */
static struct
{
  float_t start_rad;      /**< 本段起点，输出端 rad。 */
  float_t target_rad;     /**< 本段终点，输出端 rad。 */
  uint16_t elapsed_ms;   /**< 距上次给定的时间，计到 50 ms 为止。 */
  uint16_t duration_ms;  /**< 本段过渡时间，5～50 ms。 */
  bool enabled;          /**< 当前运行中已有 Kp 大于零的位置给定。 */
} sMitPosition;

/** @brief 读取本中频拍的插补位置，调用前须已建立有效位置给定，返回输出端 rad。 */
static float_t APP_MitPositionSetpoint(void)
{
  if (sMitPosition.elapsed_ms >= sMitPosition.duration_ms)
  {
    return sMitPosition.target_rad;
  }
  const float_t fraction = (float_t)sMitPosition.elapsed_ms / sMitPosition.duration_ms;
  return sMitPosition.start_rad + (sMitPosition.target_rad - sMitPosition.start_rad) * fraction;
}

void APP_CommitMitPosition(float_t target_rad, float_t kp_Nm_per_rad, float_t measured_rad)
{
  if (kp_Nm_per_rad == 0.0f)
  {
    sMitPosition.enabled = false;
    return;
  }

  uint16_t duration_ms = APP_MIT_INTERPOLATION_DEFAULT_MS;
  float_t start_rad = measured_rad;
  if (sMitPosition.enabled)
  {
    start_rad = APP_MitPositionSetpoint();
    /* 中频计时已在 50 ms 饱和，此处补齐 200W 的下限。 */
    duration_ms = (sMitPosition.elapsed_ms < APP_MIT_INTERPOLATION_MIN_MS) ?
        APP_MIT_INTERPOLATION_MIN_MS : sMitPosition.elapsed_ms;
  }
  sMitPosition.start_rad = start_rad;
  sMitPosition.target_rad = target_rad;
  sMitPosition.elapsed_ms = 0U;
  sMitPosition.duration_ms = duration_ms;
  sMitPosition.enabled = true;
}

/** @brief MIT damping uses the same filtered electrical speed as the speed loop. */
static bool APP_ReadMitVelocity(float_t polePairs, float_t frequencyScale_Hz, float_t *velocity_rad_s)
{
  if (!R00_RotorSpeedReady() || !(polePairs > 0.0f) || !(frequencyScale_Hz > 0.0f) ||
      !isfinite(polePairs) || !isfinite(frequencyScale_Hz)) return false;

  const float_t velocity = FIXP30_toF(gRotorElectricalSpeed_pu) *
      (frequencyScale_Hz * APP_TWO_PI / (polePairs * ENCODER_MOTOR_OUTPUT_RATIO));
  if (!isfinite(velocity)) return false;
  *velocity_rad_s = velocity;
  return true;
}

static bool APP_ComputeMitCurrent(float_t positionReference_rad,
                                  float_t velocityReference_rad_s,
                                  float_t kp_Nm_per_rad,
                                  float_t kd_Nm_s_per_rad,
                                  float_t torqueFeedforward_Nm,
                                  float_t torqueConstant_Nm_per_A,
                                  float_t currentLimit_A,
                                  float_t measuredPosition_rad,
                                  float_t measuredVelocity_rad_s,
                                  float_t *torqueCommand_Nm,
                                  float_t *iqCommand_A)
{
  float_t torque;
  float_t current;

  if ((torqueCommand_Nm == NULL) || (iqCommand_A == NULL) ||
      !isfinite(positionReference_rad) || !isfinite(velocityReference_rad_s) ||
      !isfinite(kp_Nm_per_rad) || !isfinite(kd_Nm_s_per_rad) ||
      !isfinite(torqueFeedforward_Nm) ||
      !isfinite(currentLimit_A) || !isfinite(measuredPosition_rad) ||
      !isfinite(measuredVelocity_rad_s) ||
      (currentLimit_A <= 0.0f))
  {
    return false;
  }

  float_t positionError = positionReference_rad - measuredPosition_rad;
  if (positionError > APP_MIT_MAX_POSITION_ERROR_RAD)
    positionError = APP_MIT_MAX_POSITION_ERROR_RAD;
  if (positionError < -APP_MIT_MAX_POSITION_ERROR_RAD)
    positionError = -APP_MIT_MAX_POSITION_ERROR_RAD;

  torque = kp_Nm_per_rad * positionError +
      kd_Nm_s_per_rad * (velocityReference_rad_s - measuredVelocity_rad_s) +
      torqueFeedforward_Nm;
  if (!isfinite(torque))
  {
    return false;
  }
  if (APP_MitHasTorqueCalibration())
  {
    torqueConstant_Nm_per_A = APP_MitCalibratedTorqueConstant(torque);
  }
  if (!isfinite(torqueConstant_Nm_per_A) || torqueConstant_Nm_per_A <= 0.0f)
  {
    return false;
  }
  current = torque / torqueConstant_Nm_per_A;
  if (current > currentLimit_A) current = currentLimit_A;
  if (current < -currentLimit_A) current = -currentLimit_A;

  *iqCommand_A = current;
  *torqueCommand_Nm = current * torqueConstant_Nm_per_A;
  return true;
}

/**
  * @brief  Converts the application current commands to MCSDK7 per-unit data.
  * @param  pMCI Pointer to the motor-control interface handle.
  * @param  mode Application control mode.
  * @param  id_A D-axis current reference expressed in A.
  * @param  iq_A Q-axis current reference expressed in A.
  */
static void APP_SetCurrentReferences(MCI_Handle_t *pMCI, APP_CtrlMode_t mode,
                                     float_t id_A, float_t iq_A)
{
  Currents_Idq_t Idq_ref_pu;
  const fixp30_t I_max_pu = pMCI->pSTC->I_max_pu;
  const float_t currentScale_A = pMCI->flashParams->scale.current;

  Idq_ref_pu.D = FIXP_sat(FIXP30(id_A / currentScale_A),
                          I_max_pu, -I_max_pu);
  Idq_ref_pu.Q = (mode == APP_CTRL_MODE_SPEED) ? FIXP30(0.0f) :
      FIXP_sat(FIXP30(iq_A / currentScale_A), I_max_pu, -I_max_pu);

  MCI_SetCurrentReferences_PU(pMCI, Idq_ref_pu);
  if ((mode == APP_CTRL_MODE_CURRENT_OPEN) || (mode == APP_CTRL_MODE_MIT))
  {
    /* Open-current and MIT modes apply their Iq command without a torque ramp. */
    pMCI->pSTC->Iq_ref_active_pu = pMCI->pSTC->Idq_ref_pu.Q;
    pMCI->pSTC->Iq_ref_ramped_pu = pMCI->pSTC->Idq_ref_pu.Q;
  }
}

/**
  * @brief  按应用层给定时间配置转矩模式 Iq 斜坡。
  * @param  pMCI 电机控制接口句柄。
  * @param  durationms 从当前已斜坡电流到新目标的时间，单位 ms；0 表示立即生效。
  * @note   UserApp 发布目标后，由 STC 根据目标差值和时间计算每个中频周期的步长。
  */
static void APP_ConfigureTorqueRamp(MCI_Handle_t *pMCI, uint16_t durationms)
{
  const float_t currentScale_A = pMCI->flashParams->scale.current;
  const float_t targetIq_A = FIXP30_toF(pMCI->pSTC->Idq_ref_pu.Q) * currentScale_A;
  const float_t rampedIq_A = FIXP30_toF(pMCI->pSTC->Iq_ref_ramped_pu) * currentScale_A;
  const float_t deltaIq_A = fabsf(targetIq_A - rampedIq_A);

  /* STC 的 0 ms 分支从 active 复制到 ramped，因此先发布本次目标。 */
  pMCI->pSTC->Iq_ref_active_pu = pMCI->pSTC->Idq_ref_pu.Q;
  STC_SetTorqueRamp(pMCI->pSTC, pMCI->flashParams, deltaIq_A, (float_t)durationms);
}

void UserApp_Init(void)
{
  gUserApp[0].EnableRun = 0U;
  gUserApp[0].forceRecalibrationReq = 0U;
  gUserApp[0].FOCAlignment = (APP_Alignment_t){ .stopAfterAlignment = 1U };
  gUserApp[0].ctrlMode = APP_CTRL_MODE_VOLTAGE_OPEN;
  gUserApp[0].VFMode = (APP_VFMode_t){
    .electricalFrequency_Hz = BOARD_OPEN_LOOP_DEFAULT_HZ,
    .durationms = BOARD_OPEN_LOOP_RAMP_MS,
    .voltageAmplitude_pu = BOARD_OPEN_LOOP_DEFAULT_DUTY_PU
  };
  gUserApp[0].OpenCurrMode = (APP_OpenCurrMode_t){
    .electricalFrequency_Hz = BOARD_OPEN_LOOP_DEFAULT_HZ,
    .durationms = BOARD_OPEN_LOOP_RAMP_MS
  };
  gUserApp[0].TorqueMode = (APP_TorqueMode_t){ .durationms = BOARD_OPEN_LOOP_RAMP_MS };
  gUserApp[0].SpeedMode = (APP_SpeedMode_t){ .durationms = BOARD_OPEN_LOOP_RAMP_MS };
  gUserApp[0].currentLimit_A = BOARD_OPEN_LOOP_PHASE_TRIP_A;
  gUserApp[0].MITMode = (APP_MITMode_t){
    .kp_Nm_per_rad = 1.0f,
    .kd_Nm_s_per_rad = 0.1f,
    .torqueConstant_Nm_per_A = MOTOR_OUTPUT_KT_NM_ARMS_M1 / 1.41421356f
  };
  gUserApp[0].state = APP_STATE_IDLE;
  sStartIssued = false;
  sRampValid = false;
  sTorqueRampValid = false;
  sMitPosition.enabled = false;
  OL_VF(&OL_Handle_M1, false);
  OL_Handle_M1.duty = 0;
  /* Bench testing: configure commands, then explicitly set EnableRun to 1. */
}

/* Executes in the same medium-frequency context as the MC state machine. */
void APP_ThreeLoop_SwitchTask(void)
{
  volatile UserApp_t *app = &gUserApp[0];
  MCI_Handle_t *mci = &Mci[M1];
  MCI_State_t state = MCI_GetSTMState(mci);
  encoder_motor_position_status_t mitPosition;
  const bool mitPositionReady = encoder_motor_position_get(
      SystemCoreClock, &mitPosition);
  const bool mitPositionValid = mitPositionReady &&
      (mitPosition.zeroValid != 0U) &&
      (mitPosition.positionContinuous != 0U);
  float_t mitPosition_rad = app->MITMode.position_rad;
  float_t mitVelocity_rad_s = 0.0f;
  const bool mitVelocityValid = mitPositionValid && APP_ReadMitVelocity(
      mci->pFOCVars->polePairs, mci->flashParams->scale.frequency, &mitVelocity_rad_s);
  app->MITMode.ready = mitVelocityValid ? 1U : 0U;
  if (mitPositionValid)
  {
    mitPosition_rad = (float_t)((double)mitPosition.positionCounts *
        (6.2831853071795864769 /
         ((double)ENCODER_COUNTS_PER_TURN * ENCODER_MOTOR_OUTPUT_RATIO)));
    app->MITMode.position_rad = mitPosition_rad;
    app->MITMode.velocity_rad_s = mitVelocity_rad_s;
  }
  if (app->MITMode.outputZeroReq != 0U)
  {
    app->MITMode.outputZeroReq = 0U;
    app->MITMode.outputZeroAccepted = 0U;
    if ((state == IDLE) && (app->EnableRun == 0U) &&
        R00_RotorReady()
        && mitPositionReady
       )
    {
      encoder_motor_position_request_zero();
      app->MITMode.outputZeroAccepted = 1U;
    }
  }
  const APP_CtrlMode_t mode = app->ctrlMode;
  const bool voltageOpenMode = (mode == APP_CTRL_MODE_VOLTAGE_OPEN);
  const bool currentOpenMode = (mode == APP_CTRL_MODE_CURRENT_OPEN);
  volatile APP_VFMode_t *voltageOpen = &app->VFMode;
  volatile APP_OpenCurrMode_t *currentOpen = &app->OpenCurrMode;
  const float_t speed_rpm = app->SpeedMode.speedReference_rpm;
  float_t frequency = 0.0f;
  uint16_t duration = 0U;
  float_t id = 0.0f;
  float_t iq = 0.0f;
  switch (mode)
  {
    case APP_CTRL_MODE_VOLTAGE_OPEN:
      frequency = voltageOpen->electricalFrequency_Hz;
      duration = voltageOpen->durationms;
      break;
    case APP_CTRL_MODE_CURRENT_OPEN:
      frequency = currentOpen->electricalFrequency_Hz;
      duration = currentOpen->durationms;
      id = currentOpen->idReference_A;
      iq = currentOpen->iqReference_A;
      break;
    case APP_CTRL_MODE_TORQUE:
      duration = app->TorqueMode.durationms;
      id = app->TorqueMode.idReference_A;
      iq = app->TorqueMode.iqReference_A;
      break;
    case APP_CTRL_MODE_SPEED:
      frequency = speed_rpm * mci->pFOCVars->polePairs / 60.0f;
      duration = app->SpeedMode.durationms;
      id = app->SpeedMode.idReference_A;
      break;
    default:
      break;
  }
  const float_t amplitude = voltageOpen->voltageAmplitude_pu;
  const float_t vfBoost = voltageOpen->vfBoost_pu;
  const float_t maxFrequency = 0.9f * mci->flashParams->scale.frequency;
  const float_t currentLimit = app->currentLimit_A;
  const float_t mitPositionReference = app->MITMode.positionReference_rad;
  const float_t mitVelocityReference = app->MITMode.velocityReference_rad_s;
  const float_t mitKp = app->MITMode.kp_Nm_per_rad;
  const float_t mitKd = app->MITMode.kd_Nm_s_per_rad;
  /* Let FOC alignment start before filtered speed is ready. Active damping needs live speed. */
  const bool mitFeedbackValid = mitPositionValid &&
      ((state != RUN) ||
       (((mitKp == 0.0f) || APP_MitPositionsInRange(mitPosition_rad, mitPositionReference)) &&
        ((mitKd == 0.0f) || mitVelocityValid)));
  const float_t mitTorqueFeedforward = app->MITMode.torqueFeedforward_Nm;
  const float_t mitTorqueConstant = app->MITMode.torqueConstant_Nm_per_A;
  const bool motionReferenceValid = (mode == APP_CTRL_MODE_SPEED) ?
      ((speed_rpm >= -(float_t)MAX_APPLICATION_SPEED_RPM_M1) &&
       (speed_rpm <=  (float_t)MAX_APPLICATION_SPEED_RPM_M1)) :
      ((mode == APP_CTRL_MODE_TORQUE) || (mode == APP_CTRL_MODE_MIT) ||
       ((frequency >= -maxFrequency) && (frequency <= maxFrequency)));
  const bool mitCommandValid = (mode != APP_CTRL_MODE_MIT) ||
      ((mitPositionReference >= -APP_MIT_POSITION_LIMIT_RAD) &&
       (mitPositionReference <= APP_MIT_POSITION_LIMIT_RAD) &&
       (mitVelocityReference >= -APP_MIT_MAX_VELOCITY_RAD_S) &&
       (mitVelocityReference <= APP_MIT_MAX_VELOCITY_RAD_S) &&
       (mitKp >= 0.0f) && (mitKp <= APP_MIT_MAX_KP_NM_PER_RAD) &&
       (mitKd >= 0.0f) && (mitKd <= APP_MIT_MAX_KD_NM_S_PER_RAD) &&
       (APP_MitHasTorqueCalibration() ||
        ((mitTorqueConstant >= 0.001f) &&
         (mitTorqueConstant <= APP_MIT_MAX_TORQUE_CONSTANT_NM_PER_A))));
  const bool voltageOpenCommandValid = !voltageOpenMode ||
      ((frequency >= -BOARD_OPEN_LOOP_MAX_HZ) && (frequency <= BOARD_OPEN_LOOP_MAX_HZ) &&
       (amplitude >= 0.0f) && (amplitude <= BOARD_OPEN_LOOP_MAX_DUTY_PU) &&
       (vfBoost >= 0.0f) && (vfBoost <= amplitude) &&
       (currentLimit <= BOARD_OPEN_LOOP_PHASE_TRIP_A));
  const bool valid = voltageOpenCommandValid && ((unsigned)mode <= (unsigned)APP_CTRL_MODE_MIT)
                  && motionReferenceValid
                  && mitCommandValid
                  && (currentLimit >= 0.01f) && (currentLimit <= mci->flashParams->motor.maxCurrent)
                  && (id >= -currentLimit) && (id <= currentLimit)
                  && (iq >= -currentLimit) && (iq <= currentLimit); /* Comparisons also reject NaN. */

  app->currentFaults = MCI_GetCurrentFaults(mci);
  app->occurredFaults = MCI_GetOccurredFaults(mci);
  if (!valid) app->commandError = 1U;
  else if ((app->EnableRun != 0U) && (mode == APP_CTRL_MODE_MIT) &&
           !mitFeedbackValid) app->commandError = 6U;
  else if (app->EnableRun != 0U) app->commandError = 0U;

  if ((state == FAULT_NOW) || (state == FAULT_OVER)
      || (app->currentFaults != 0U) || (app->occurredFaults != 0U))
  {
    app->EnableRun = 0U;
    app->state = APP_STATE_FAULT;
    sStartIssued = false;
    sRampValid = false;
    sTorqueRampValid = false;
    OL_Handle_M1.duty = 0;
  }

  if (!valid || ((app->EnableRun != 0U) && (mode == APP_CTRL_MODE_MIT) &&
                 !mitFeedbackValid))
  {
    app->EnableRun = 0U;
  }
  if ((state != IDLE) && sStartIssued && (mode != sMode))
  {
    app->commandError = 4U;
    app->EnableRun = 0U;
  }
  if (valid) MCI_SetMaxCurrent(mci, FIXP16(currentLimit));

  if (app->state != APP_STATE_FAULT)
  {
    if (app->EnableRun == 0U)
    {
      OL_Handle_M1.duty = 0;
      sRampValid = false;
      sTorqueRampValid = false;
      /* Also cancel a start accepted while MC is still IDLE. */
      if ((state != IDLE) || sStartIssued)
      {
        if (state == IDLE)
        {
          /* MCI_StopMotor rejects IDLE, even with a pending start. */
          mci->DirectCommand = MCI_NO_COMMAND;
        }
        else
        {
          (void)MCI_StopMotor(mci);
        }
        app->state = APP_STATE_STOPPING;
      }
      else
      {
        app->state = APP_STATE_IDLE;
      }
      sStartIssued = false;
    }
    else
    {
      if (state == ALIGNMENT_SAVE)
      {
        app->state = APP_STATE_SAVING_ALIGNMENT;
      }
      else if (app->state == APP_STATE_SAVING_ALIGNMENT)
      {
        app->state = APP_STATE_STARTING;
      }
      if ((state == IDLE) && !sStartIssued && !encoder_alignment_flash_busy())
      {
        OL_VF(&OL_Handle_M1, false);
        OL_Handle_M1.duty = 0;
        MCI_SetSpeedReference_F(mci, 0.0f);
        mci->pSTC->speed_ref_ramped_pu = 0;
        MC_ControlMode_t mcMode = MCM_OPEN_LOOP_VOLTAGE_MODE;
        if (mode == APP_CTRL_MODE_CURRENT_OPEN) mcMode = MCM_OPEN_LOOP_CURRENT_MODE;
        if ((mode == APP_CTRL_MODE_TORQUE) || (mode == APP_CTRL_MODE_MIT))
          mcMode = MCM_TORQUE_MODE;
        if (mode == APP_CTRL_MODE_SPEED) mcMode = MCM_SPEED_MODE;
        sMode = mode;
        APP_SetCurrentReferences(mci, mode, 0.0f, 0.0f);
        encoder_alignment_prepare(app->FOCAlignment.stopAfterAlignment != 0U);
        if ((app->FOCAlignment.stopAfterAlignment == 0U) &&
            (app->FOCAlignment.forceEncoderAlignmentReq == 0U) &&
            ((mode == APP_CTRL_MODE_TORQUE) || (mode == APP_CTRL_MODE_SPEED) ||
             (mode == APP_CTRL_MODE_MIT)))
        {
          (void)R00_RotorRestoreAlignment();
        }
        if (((app->FOCAlignment.forceEncoderAlignmentReq != 0U) || (app->FOCAlignment.stopAfterAlignment != 0U)) &&
            ((mode == APP_CTRL_MODE_TORQUE) || (mode == APP_CTRL_MODE_SPEED) ||
             (mode == APP_CTRL_MODE_MIT)))
        {
          EncAlignCtrl_M1.EncAligned = false;
          app->FOCAlignment.forceEncoderAlignmentReq = 0U;
        }
        if (!MCI_SetControlMode(mci, mcMode))
        {
          app->commandError = 3U;
          app->EnableRun = 0U;
          sStartIssued = false;
        }
        else if ((app->forceRecalibrationReq != 0U)
            || (mci->pFOCVars->PolarizationState != COMPLETED))
        {
          sStartIssued = MCI_StartWithPolarizationMotor(mci);
        }
        else
        {
          sStartIssued = MCI_StartMotor(mci);
        }
        if (sStartIssued)
        {
          app->forceRecalibrationReq = 0U;
          sRampValid = false;
          sTorqueRampValid = false;
          app->state = APP_STATE_STARTING;
        }
        else
        {
          if (app->commandError == 0U) app->commandError = 2U;
          app->EnableRun = 0U;
        }
      }
      if (state == RUN)
      {
        app->state = APP_STATE_RUN;
        /* Compute V/F here; the SDK V/F helper multiplies raw Q30 operands. */
        OL_VF(&OL_Handle_M1, false);
        if ((mode != APP_CTRL_MODE_TORQUE) && (mode != APP_CTRL_MODE_MIT) &&
            (!sRampValid || (frequency != sFrequency) || (duration != sDuration)))
        {
          MCI_ExecSpeedHzRamp_F(mci, frequency, duration);
          sFrequency = frequency;
          sDuration = duration;
          sRampValid = true;
        }
        if (voltageOpenMode)
        {
          const float_t rampedHz = FIXP30_toF(mci->pSTC->speed_ref_ramped_pu) *
              mci->flashParams->scale.frequency;
          const float_t targetHz = fabsf(frequency);
          float_t vfRatio = (targetHz > 0.0f) ? fabsf(rampedHz) / targetHz : 0.0f;
          if (vfRatio > 1.0f) vfRatio = 1.0f;
          OL_Handle_M1.duty = FIXP30(vfBoost +
              (amplitude - vfBoost) * vfRatio);
        }
        else
        {
          OL_Handle_M1.duty = 0;
        }
        float_t mitTorqueCommand = 0.0f;
        float_t mitIqCommand = 0.0f;
        float_t iqCommand = iq;
        if (mode == APP_CTRL_MODE_MIT)
        {
          if (!mitFeedbackValid)
          {
            app->commandError = 6U;
            app->EnableRun = 0U;
          }
          else
          {
            /* CAN 已逐帧提交；Watch 无帧事件，仅在位置目标变化或重新启用 Kp 时提交。 */
            if (!sMitPosition.enabled || (mitKp == 0.0f) ||
                (mitPositionReference != sMitPosition.target_rad))
            {
              APP_CommitMitPosition(mitPositionReference, mitKp, mitPosition_rad);
            }
            const float_t positionSetpoint_rad = sMitPosition.enabled ?
                APP_MitPositionSetpoint() : mitPosition_rad;
            if (!APP_ComputeMitCurrent(positionSetpoint_rad, mitVelocityReference,
                                       mitKp, mitKd, mitTorqueFeedforward,
                                       mitTorqueConstant, currentLimit,
                                       mitPosition_rad, mitVelocity_rad_s,
                                       &mitTorqueCommand, &mitIqCommand))
            {
              app->commandError = 1U;
              app->EnableRun = 0U;
            }
          }
          iqCommand = mitIqCommand;
        }
        APP_SetCurrentReferences(mci, mode, id, iqCommand);
        app->MITMode.torqueCommand_Nm = mitTorqueCommand;
        app->MITMode.iqCommand_A = mitIqCommand;
        if (mode == APP_CTRL_MODE_TORQUE)
        {
          if (!sTorqueRampValid || (iq != sTorqueTarget_A) ||
              (duration != sTorqueDurationms))
          {
            APP_ConfigureTorqueRamp(mci, duration);
            sTorqueTarget_A = iq;
            sTorqueDurationms = duration;
            sTorqueRampValid = true;
          }
        }
        else
        {
          sTorqueRampValid = false;
        }
      }
      else if (state == STOP)
      {
        /* An external stop must not cause an automatic restart. */
        app->EnableRun = 0U;
        OL_Handle_M1.duty = 0;
        app->state = APP_STATE_STOPPING;
        sStartIssued = false;
        sRampValid = false;
        sTorqueRampValid = false;
      }
    }
  }
  else if ((state == IDLE) && (app->currentFaults == 0U)
           && (app->occurredFaults == 0U))
  {
    app->state = APP_STATE_IDLE;
  }

  if ((state != RUN) || (app->EnableRun == 0U) || (mode != APP_CTRL_MODE_MIT))
  {
    sMitPosition.enabled = false;
  }
  else if (sMitPosition.enabled && (sMitPosition.elapsed_ms < APP_MIT_INTERPOLATION_MAX_MS))
  {
    /* 每拍末计 1 ms，使下一拍 CAN 提交和 MIT 计算使用相同的插补时刻。 */
    ++sMitPosition.elapsed_ms;
  }

  app->busVoltage_V = VBS_GetAvBusVoltage_V(&BusVoltageSensor_M1._Super);
  app->temperature_C = NTC_GetAvTemp_C(&TempSensor_M1);
  const float_t virtualAngle = FIXP30_toF(OL_Handle_M1._Super.ElAngle);
  voltageOpen->liveElectricalAngle_pu = voltageOpenMode ? virtualAngle : 0.0f;
  currentOpen->liveElectricalAngle_pu = currentOpenMode ? virtualAngle : 0.0f;
  app->measuredId_A = FIXP30_toF(mci->pFOCVars->Idq_pu.D) * mci->flashParams->scale.current;
  app->measuredIq_A = FIXP30_toF(mci->pFOCVars->Idq_pu.Q) * mci->flashParams->scale.current;
  app->rotorReady = R00_RotorReady() ? 1U : 0U;
  app->outputReady = R00_Encoders_OutputReady() ? 1U : 0U;
}

/* Strong overrides of SDK weak application hooks; no generated task edits. */
void MC_APP_BootHook(void)
{
  UserApp_Init();
  if (BOARD_VOFA_ENABLED) VofaTelemetry_Init();
}

void MC_APP_PostMediumFrequencyHook_M1(void)
{
  /* CAN整组命令和超时在同一1 kHz上下文执行，随后应用消费；主循环拥塞不影响停机。 */
  EasyMotorCan_MediumTick();
  APP_ThreeLoop_SwitchTask();
}
