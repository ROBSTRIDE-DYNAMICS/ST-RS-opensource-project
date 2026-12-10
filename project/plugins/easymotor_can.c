/**
 * @file easymotor_can.c
 * @brief C552 EasyMotor接口：ISR入队，1 kHz应用任务提交命令，主循环发送。
 */
#include "easymotor_can.h"
#include "../board_config.h"
#include "../generated/middleware/motor_parameters.h"
#include "easymotor_protocol.h"
#include "user_app_threeloop.h"
#include "mx_fdcan1.h"
#include "mc_config.h"
#include "stm32c5xx_ll_system.h"
#include "../Encoder/encoder_output.h"
#include "../Encoder/encoder_feedback.h"
#include "../Encoder/encoder_config.h"
#include "../Encoder/encoder_alignment_flash.h"
#include "../Encoder/encoder_alignment.h"
#include <string.h>

/** @brief 两个单生产者/单消费者队列容量16，实际15帧；请求最大排队50 ms。 */
#define QUEUE_CAPACITY 16U
#define REQUEST_MAX_AGE_MS 50U
#define COMMAND_TIMEOUT_MS 250U
/** @brief 对齐200W的非MIT运动超时1 s，兼容App每250 ms速度刷新。 */
#define SPEED_COMMAND_TIMEOUT_MS 1000U
/** @brief MIT/速度零给定RUN等待首条运动命令的上限，ms。 */
#define FIRST_COMMAND_TIMEOUT_MS 10000U
#define START_TIMEOUT_MS 13000U
#define DEMO_MAX_MOTOR_RPM 100.0f
#define DEMO_ACCEL_MOTOR_RPM_S 10.0f
#define MOTOR_RPM_PER_OUTPUT_RAD_S (60.0f * ENCODER_MOTOR_OUTPUT_RATIO / 6.28318530718f)

enum
{
  STOP_REQUEST = 1U,
  STOP_FAULT_ACK_REQUEST = 2U
};

/** @brief ISR发布请求和接收时间；处理时刻不能冒充运动命令的接收时刻。 */
typedef struct { EasyMotorFrame frame; uint32_t cycles; } ReceivedFrame;
volatile EasyMotorCanStatus gEasyMotorCan;
static ReceivedFrame sRx[QUEUE_CAPACITY];
static EasyMotorFrame sTx[QUEUE_CAPACITY];
static volatile uint8_t sRxHead, sRxTail, sTxHead, sTxTail;
static volatile uint8_t sStopRequest;
static volatile uint8_t sOverflow;
static volatile bool sRecoveryPending;
static EasyMotorProtocol sProtocol;
static uint32_t sPreviousCycles, sCycleRemainder, sNowMs, sLastReport, sLastHealth;
static uint32_t sLastCommandMs, sStartMs;
static uint8_t sLastFaults;
static uint8_t sLastMode;
static bool sHostSeen, sWasBusOff, sRunningSeen, sZeroReplyPending;
/** @brief MIT/速度Type3零给定启动置位，首条有效运动命令或停机撤销。 */
static bool sFirstCommandPending;
static bool sTxRetryPending;
static bool sSaveReplyPending;
static uint32_t sReportedWatchSaveCount;
static bool sZeroSavePending;
static uint32_t sZeroRequestMs;
static uint32_t sTxRetryCycles;
static volatile bool sIdentityReplyPending;

/** @brief 中频判定完全停止；检查实时MC状态，避免使用上一周期的IDLE快照。 */
static bool IsIdle(void)
{
  return gUserApp[0].state == APP_STATE_IDLE && gUserApp[0].EnableRun == 0U &&
         !PWMC_IsPwmEnabled(Mci[0].pPWM) && MCI_GetSTMState(&Mci[0]) == IDLE &&
         !encoder_alignment_flash_busy();
}

/** @brief 配置已分配扩展滤波槽；HAL仅写消息RAM，无等待循环。 */
static bool SetNodeFilter(uint8_t index, uint8_t nodeId)
{
  hal_fdcan_filter_t filter;
  memset(&filter, 0, sizeof(filter));
  filter.filter_index = index;
  filter.id_type = HAL_FDCAN_ID_EXTENDED;
  filter.filter_type = HAL_FDCAN_FILTER_TYPE_CLASSIC;
  filter.filter_config = HAL_FDCAN_FILTER_TO_RX_FIFO_0;
  filter.filter_id1 = nodeId; filter.filter_id2 = 0xFFU;
  return HAL_FDCAN_SetFilter(mx_fdcan1_gethandle(), &filter) == HAL_OK;
}
uint8_t EasyMotorCan_GetNodeId(void) { return EasyMotorProtocol_GetNodeId(); }
bool EasyMotorCan_SetNodeId(uint8_t nodeId)
{
  const uint32_t key = __get_PRIMASK();
  __disable_irq();
  if (nodeId > 0x7FU) {
    gEasyMotorCan.idChangeError = 1U; __set_PRIMASK(key); return false;
  }
  if (!gEasyMotorCan.ready || gEasyMotorCan.busOff || sRecoveryPending || !IsIdle() ||
      gEasyMotorCan.canOwned || sZeroReplyPending || sSaveReplyPending) {
    gEasyMotorCan.idChangeError = 2U; __set_PRIMASK(key); return false;
  }
  const uint8_t previous = EasyMotorCan_GetNodeId();
  if (nodeId != previous) {
    if (!SetNodeFilter(0U, nodeId)) {
      gEasyMotorCan.idChangeError = 3U; gEasyMotorCan.filterUpdateErrors++;
      __set_PRIMASK(key); return false;
    }
    if (!encoder_configuration_set_node_id(nodeId)) {
      gEasyMotorCan.idChangeError = 4U;
      if (!SetNodeFilter(0U, previous)) {
        gEasyMotorCan.filterUpdateErrors++; gEasyMotorCan.ready = 0U;
      }
      __set_PRIMASK(key); return false;
    }
    (void)EasyMotorProtocol_SetNodeId(nodeId);
    gEasyMotorCan.nodeId = nodeId; gEasyMotorCan.idChanges++;
    sRxTail = sRxHead; /* 丢弃旧地址待执行的Enable等请求，保留TX队列避免与主循环消费竞争。 */
  }
  gEasyMotorCan.idChangeError = 0U; sIdentityReplyPending = true;
  __set_PRIMASK(key); return true;
}

/** @brief 使用新鲜的中频U600速度判静止，门限电机5 rpm；无有效速度拒绝置零。 */
static bool RotorStopped(void)
{
  encoder_motor_position_status_t position;
  if (!encoder_motor_position_get(SystemCoreClock, &position) ||
      fabsf(position.motorSpeed_rpm) > 5.0f) { return false; }
  float rpm;
  if (!R00_RotorReady() || !R00_RotorSpeedReady()) { return false; }
  rpm = FIXP30_toF(gRotorElectricalSpeed_pu) * Mci[0].flashParams->scale.frequency *
        60.0f / Mci[0].pFOCVars->polePairs;
  return isfinite(rpm) && fabsf(rpm) <= 5.0f;
}

/** @brief 中频读取 U600 一致快照，CAN 反馈位置按协议回绕。
 */
static EasyMotorSnapshot Snapshot(void)
{
  EasyMotorSnapshot s = {0};
  encoder_motor_position_status_t position;
  uint32_t faults = MCI_GetCurrentFaults(&Mci[0]) | MCI_GetOccurredFaults(&Mci[0]);
  s.nativeFaults = faults;
  s.iq_A = gUserApp[0].measuredIq_A;
  s.busVoltage_V = (float)gUserApp[0].busVoltage_V;
  s.boardTemperature_dC = (int16_t)(gUserApp[0].temperature_C * 10);
  s.currentLimit_A = gUserApp[0].currentLimit_A;
  s.torqueCalibrated = APP_MitHasTorqueCalibration();
  const float torqueConstant_Nm_per_A = s.torqueCalibrated ?
      fminf(APP_MIT_CALIBRATED_POS_NM_PER_A, APP_MIT_CALIBRATED_NEG_NM_PER_A) :
      gUserApp[0].MITMode.torqueConstant_Nm_per_A;
  s.torqueLimit_Nm = s.currentLimit_A * torqueConstant_Nm_per_A;
  s.positionReference_rad = gUserApp[0].MITMode.positionReference_rad;
  s.positionKp_Nm_per_rad = gUserApp[0].MITMode.kp_Nm_per_rad;
  s.speedLimit_rad_s = DEMO_MAX_MOTOR_RPM / MOTOR_RPM_PER_OUTPUT_RAD_S;
  s.acceleration_rad_s2 = DEMO_ACCEL_MOTOR_RPM_S / MOTOR_RPM_PER_OUTPUT_RAD_S;
  {
    uint8_t rejectStatus = gEasyMotorCan.lastRejectStatus;
    uint32_t rejectedId = gEasyMotorCan.lastRejectedRequestId;
    uint16_t rejectedParameter = gEasyMotorCan.lastRejectedParameter;
    s.lastRejectInfo = ((uint32_t)rejectStatus << 24) |
        (((rejectedId >> 24) & 0x1FU) << 16) | rejectedParameter;
    s.lastRejectedRequestId = rejectedId;
  }
  s.iqReference_A = (gUserApp[0].ctrlMode == APP_CTRL_MODE_CURRENT_OPEN)
      ? gUserApp[0].OpenCurrMode.iqReference_A : gUserApp[0].TorqueMode.iqReference_A;
  s.speedReference_rad_s = gUserApp[0].SpeedMode.speedReference_rpm / MOTOR_RPM_PER_OUTPUT_RAD_S;
  /* Type3/4为异步请求，尚未进入实际IDLE不能给上位机确认停止。 */
  s.mode = (MCI_GetSTMState(&Mci[0]) == RUN && gUserApp[0].EnableRun != 0U) ? 2U :
           ((gUserApp[0].EnableRun != 0U ||
             (MCI_GetSTMState(&Mci[0]) != IDLE &&
              gUserApp[0].state != APP_STATE_FAULT)) ? 1U : 0U);
  s.runMode = gUserApp[0].ctrlMode == APP_CTRL_MODE_SPEED ? 2U :
              (gUserApp[0].ctrlMode == APP_CTRL_MODE_MIT ? 0U :
               (gUserApp[0].ctrlMode == APP_CTRL_MODE_TORQUE ? 3U : 0xFFU));
  s.alignmentValid = encoder_alignment_is_valid() ? 1U : 0U;
  if ((faults & MC_UNDER_VOLT) != 0U) { s.faultCode |= 1UL << 2; }
  if ((faults & MC_OVER_VOLT) != 0U) { s.faultCode |= 1UL << 3; }
  if ((faults & MC_OVER_TEMP) != 0U) { s.faultCode |= 1UL << 0; }
  if ((faults & (MC_OVER_CURR | MC_OVERCURR_SW | MC_DP_FAULT)) != 0U)
  { s.faultCode |= 1UL << 1; }
  if ((faults & MC_SPEED_FDBK) != 0U) { s.faultCode |= 1UL << 9; }
  if ((faults & MC_UNDER_VOLT) != 0U) { s.faults |= 0x01U; }
  if ((faults & (MC_OVER_CURR | MC_OVERCURR_SW | MC_DP_FAULT)) != 0U) { s.faults |= 0x02U; }
  if ((faults & MC_OVER_TEMP) != 0U) { s.faults |= 0x04U; }
  if ((faults & MC_SPEED_FDBK) != 0U) { s.faults |= 0x08U; }
  if ((faults & ~(MC_UNDER_VOLT | MC_OVER_CURR | MC_OVERCURR_SW | MC_DP_FAULT |
                 MC_OVER_TEMP | MC_SPEED_FDBK)) != 0U) { s.faults |= 0x20U; }
  s.outputValid = encoder_motor_position_get(SystemCoreClock, &position) &&
                  position.zeroValid != 0U && position.positionContinuous != 0U &&
                  gUserApp[0].MITMode.outputZeroReq == 0U;
  s.zeroValid = s.outputValid && !sZeroReplyPending &&
      gEncoderJointZeroFlashStatus != 1U && gEncoderJointZeroFlashStatus != 3U &&
      gEncoderJointZeroFlashStatus != 4U ? 1U : 0U;
  if (s.outputValid)
  {
    const float radians = (float)((double)position.positionCounts *
        (6.2831853071795864769 / ((double)ENCODER_COUNTS_PER_TURN * ENCODER_MOTOR_OUTPUT_RATIO)));
    s.continuousPosition_rad = radians;
    /* 200W在编码前按±4π回绕；MIT内部仍使用连续累计位置。 */
    const float span = 12.5663706f - (-12.5663706f);
    float wrapped = fmodf(radians - (-12.5663706f), span);
    if (wrapped < 0.0f) wrapped += span;
    s.position_rad = -12.5663706f + wrapped;
    s.velocity_rad_s = position.motorSpeed_rpm / MOTOR_RPM_PER_OUTPUT_RAD_S;
  }
  return s;
}

/** @brief 仅在参数读取时查询PI实际读回值；不在每次中频状态发布时重复换算。 */
static float OutputRadToElectricalHz(void)
{
  return ENCODER_MOTOR_OUTPUT_RATIO *
      Mci[0].pFOCVars->polePairs / 6.28318530718f;
}

static void ReadControllerParameters(EasyMotorSnapshot *s)
{
  const float outputRadToElectricalHz = OutputRadToElectricalHz();
  /* 本SDK的duty对应Vbus/2，Kp物理值为SDK读回值的一半；Ki=Kp*Wi。 */
  s->currentKp_V_per_A = 0.5f * MCI_GetPidCurrentKp(&Mci[0]);
  s->currentKi_V_per_As = s->currentKp_V_per_A * MCI_GetPidCurrentWi(&Mci[0]);
  /* SDK为A/电Hz；线接口速度为输出rad/s，按10:1及实际极对数换算。 */
  s->speedKp_A_per_rad_s = MCI_GetPidSpeedKp(&Mci[0]) * outputRadToElectricalHz;
  s->speedKi_A_per_rad = MCI_GetPidSpeedKi(&Mci[0]) * outputRadToElectricalHz;
}

/** @brief 保存不被正常轮询覆盖的拒绝上下文；调用方负责入队相应错误回复。 */
static void RecordReject(const EasyMotorFrame *r, EasyMotorStatus status, EasyMotorReject reason)
{
  uint8_t type = (uint8_t)(r->id >> 24);
  gEasyMotorCan.rejected++;
  gEasyMotorCan.lastReject = (uint8_t)reason;
  gEasyMotorCan.lastRejectStatus = (uint8_t)status;
  gEasyMotorCan.lastRejectedRequestId = r->id;
  gEasyMotorCan.lastRejectedParameter = (type == 17U || type == 18U) ?
      (uint16_t)((uint16_t)r->data[0] | ((uint16_t)r->data[1] << 8)) : 0U;
}

/** @brief 将内部状态门限/参数拒绝原因转换成可在线读取的线协议状态。 */
static EasyMotorStatus RejectStatus(EasyMotorReject reason)
{
  if (reason == EASYMOTOR_REJECT_PARAMETER) { return EASYMOTOR_STATUS_UNKNOWN; }
  if (reason == EASYMOTOR_REJECT_READ_ONLY) { return EASYMOTOR_STATUS_READ_ONLY; }
  if (reason == EASYMOTOR_REJECT_UNAVAILABLE || reason == EASYMOTOR_REJECT_FEEDBACK)
  { return EASYMOTOR_STATUS_UNAVAILABLE; }
  if (reason == EASYMOTOR_REJECT_RANGE) { return EASYMOTOR_STATUS_RANGE; }
  if (reason == EASYMOTOR_REJECT_PROTOCOL || reason == EASYMOTOR_REJECT_FORMAT)
  { return EASYMOTOR_STATUS_FORMAT; }
  return EASYMOTOR_STATUS_STATE;
}

/** @brief 中频生产回复；队满返回false，重要状态由调用方保留并重试，不阻塞停机。 */
static bool QueueReply(const EasyMotorFrame *frame)
{
  uint8_t next = (uint8_t)((sTxHead + 1U) % QUEUE_CAPACITY);
  if (next == sTxTail) { gEasyMotorCan.txDropped++; return false; }
  sTx[sTxHead] = *frame;
  __DMB(); sTxHead = next;
  return true;
}

/** @brief 用现有 Type17 格式上报当前 FOC 对齐有效性，返回是否已入队。 */
static bool QueueAlignmentStatus(const EasyMotorSnapshot *snapshot)
{
  EasyMotorFrame request = { (17UL << 24) | (EASYMOTOR_HOST_ID << 8) | EasyMotorCan_GetNodeId(),
                             {0x33U, 0x70U} };
  EasyMotorFrame reply;
  return EasyMotorProtocol_Handle(&sProtocol, &request, snapshot, &reply) && QueueReply(&reply);
}

/** @brief 中频撤销CAN运动所有权和给定；不清故障、不自动重启，由UserApp执行停止。 */
static void StopOwned(EasyMotorStopReason reason)
{
  if (gEasyMotorCan.canOwned != 0U || reason == EASYMOTOR_STOP_HOST)
  {
    gUserApp[0].EnableRun = 0U;
    gUserApp[0].SpeedMode.speedReference_rpm = 0.0f;
    gUserApp[0].SpeedMode.idReference_A = 0.0f;
    gUserApp[0].TorqueMode.idReference_A = 0.0f;
    gUserApp[0].TorqueMode.iqReference_A = 0.0f;
    gUserApp[0].OpenCurrMode.idReference_A = 0.0f;
    gUserApp[0].OpenCurrMode.iqReference_A = 0.0f;
    gUserApp[0].MITMode.kp_Nm_per_rad = 0.0f;
    gUserApp[0].MITMode.kd_Nm_s_per_rad = 0.0f;
    gUserApp[0].MITMode.torqueFeedforward_Nm = 0.0f;
  }
  gEasyMotorCan.canOwned = 0U;
  gEasyMotorCan.stopReason = (uint8_t)reason;
  sRunningSeen = false;
  sFirstCommandPending = false;
}

/** @brief 中频整组提交已解码命令；失败返回原因，且不更新运动看门狗。 */
static EasyMotorReject Apply(const EasyMotorAction *a, uint32_t receivedMs)
{
  volatile UserApp_t *app = &gUserApp[0];
  bool idle = IsIdle();
  if (a->kind == EASYMOTOR_ACTION_SAVE)
  {
    if (!idle || sZeroReplyPending) return EASYMOTOR_REJECT_STATE;
    return encoder_configuration_flash_request() ? EASYMOTOR_REJECT_NONE : EASYMOTOR_REJECT_STATE;
  }
  if (a->kind == EASYMOTOR_ACTION_SET_ID)
  {
    if (a->rawValue > 0x7FU) return EASYMOTOR_REJECT_RANGE;
    if (!idle || gEasyMotorCan.canOwned || sZeroReplyPending || sSaveReplyPending) return EASYMOTOR_REJECT_STATE;
    return EasyMotorCan_SetNodeId((uint8_t)a->rawValue) ? EASYMOTOR_REJECT_NONE : EASYMOTOR_REJECT_UNAVAILABLE;
  }
  if (a->kind == EASYMOTOR_ACTION_ENABLE)
  {
    if (sZeroReplyPending) return EASYMOTOR_REJECT_STATE;
    if (gEasyMotorCan.canOwned != 0U) { return EASYMOTOR_REJECT_STATE; }
    if (!idle || MCI_GetCurrentFaults(&Mci[0]) != 0U ||
        MCI_GetOccurredFaults(&Mci[0]) != 0U) { return EASYMOTOR_REJECT_STATE; }
    if (app->ctrlMode != APP_CTRL_MODE_MIT && app->ctrlMode != APP_CTRL_MODE_SPEED &&
        app->ctrlMode != APP_CTRL_MODE_TORQUE) { return EASYMOTOR_REJECT_STATE; }
    if (!isfinite(app->currentLimit_A) || app->currentLimit_A < 0.01f ||
        app->currentLimit_A > NOMINAL_CURRENT_A_M1) { return EASYMOTOR_REJECT_RANGE; }
    if (!R00_RotorReady() ||
        (app->ctrlMode == APP_CTRL_MODE_MIT && !Snapshot().zeroValid))
    { return EASYMOTOR_REJECT_FEEDBACK; }
    /* Type3以零电流/零增益启动，不能带入旧Watch或CAN目标。 */
    app->SpeedMode.speedReference_rpm = 0.0f;
    app->SpeedMode.idReference_A = 0.0f;
    app->TorqueMode.idReference_A = 0.0f;
    app->TorqueMode.iqReference_A = 0.0f;
    app->MITMode.kp_Nm_per_rad = 0.0f; app->MITMode.kd_Nm_s_per_rad = 0.0f;
    app->MITMode.torqueFeedforward_Nm = 0.0f; app->MITMode.velocityReference_rad_s = 0.0f;
    app->MITMode.positionReference_rad = 0.0f;
    app->FOCAlignment.stopAfterAlignment = 0U;
    app->EnableRun = 1U;
    gEasyMotorCan.canOwned = 1U;
    gEasyMotorCan.stopReason = EASYMOTOR_STOP_NONE;
    sLastCommandMs = receivedMs; sStartMs = receivedMs; sRunningSeen = false;
    sFirstCommandPending = app->ctrlMode == APP_CTRL_MODE_MIT ||
        app->ctrlMode == APP_CTRL_MODE_SPEED;
    return EASYMOTOR_REJECT_NONE;
  }
  if (a->kind == EASYMOTOR_ACTION_ZERO)
  {
    if (!idle || sZeroReplyPending) { return EASYMOTOR_REJECT_STATE; }
    if (!RotorStopped()) { return EASYMOTOR_REJECT_FEEDBACK; }
    /* 与Watch共用UserApp请求入口；本次中频稍后消费，下一有效U600样本捕获。
     * 请求待消费时Snapshot屏蔽旧零位，避免Type2/0x7029提前确认。 */
    app->MITMode.outputZeroAccepted = 0U;
    app->MITMode.outputZeroReq = 1U;
    return EASYMOTOR_REJECT_NONE;
  }
  if (a->kind == EASYMOTOR_ACTION_MIT)
  {
    if (gEasyMotorCan.canOwned == 0U || app->ctrlMode != APP_CTRL_MODE_MIT ||
        app->state != APP_STATE_RUN || app->EnableRun == 0U)
    { return EASYMOTOR_REJECT_STATE; }
    const EasyMotorSnapshot snapshot = Snapshot();
    if (!snapshot.outputValid) { return EASYMOTOR_REJECT_FEEDBACK; }
    if (a->kp > 0.0f && !APP_MitPositionsInRange(snapshot.continuousPosition_rad, a->position_rad))
    {
      StopOwned(EASYMOTOR_STOP_APPLICATION);
      return EASYMOTOR_REJECT_RANGE;
    }
    /* 仅中频写入，本调用结束后APP_ThreeLoop才读取五字段，避免半组命令。 */
    app->MITMode.positionReference_rad = a->position_rad;
    app->MITMode.velocityReference_rad_s = a->velocity_rad_s;
    app->MITMode.kp_Nm_per_rad = a->kp; app->MITMode.kd_Nm_s_per_rad = a->kd;
    app->MITMode.torqueFeedforward_Nm = a->torque_Nm;
    APP_CommitMitPosition(a->position_rad, a->kp, snapshot.continuousPosition_rad);
    sFirstCommandPending = false;
    sLastCommandMs = receivedMs;
    return EASYMOTOR_REJECT_NONE;
  }
  if (a->kind == EASYMOTOR_ACTION_WRITE)
  {
    float value;
    const EasyMotorParameterInfo *info = EasyMotorProtocol_Parameter(a->index);
    if (info == NULL) { return EASYMOTOR_REJECT_PARAMETER; }
    if (!info->readable) { return EASYMOTOR_REJECT_UNAVAILABLE; }
    if (!info->writable) { return EASYMOTOR_REJECT_READ_ONLY; }
    memcpy(&value, &a->rawValue, sizeof(value));
    if (a->index == 0x7033U)
    {
      if (a->rawValue != 0U) return EASYMOTOR_REJECT_RANGE;
      if (!idle) return EASYMOTOR_REJECT_STATE;
      return encoder_alignment_request_realign() ? EASYMOTOR_REJECT_NONE : EASYMOTOR_REJECT_STATE;
    }
    if (a->index == 0x7005U)
    {
      APP_CtrlMode_t mode;
      if (a->rawValue == 0U) { mode = APP_CTRL_MODE_MIT; }
      else if (a->rawValue == 2U) { mode = APP_CTRL_MODE_SPEED; }
      else if (a->rawValue == 3U) { mode = APP_CTRL_MODE_TORQUE; }
      else { return EASYMOTOR_REJECT_RANGE; }
      /* 重复选择当前模式不续命；真正切模式必须完全停止。 */
      if (!idle && app->ctrlMode != mode) { return EASYMOTOR_REJECT_STATE; }
      app->ctrlMode = mode;
      if (idle) { app->SpeedMode.speedReference_rpm = 0.0f; app->TorqueMode.iqReference_A = 0.0f; }
      return EASYMOTOR_REJECT_NONE;
    }
    if (a->index == 0x700AU || a->index == 0x7006U)
    {
      bool speed = a->index == 0x700AU;
      float limit = speed ? DEMO_MAX_MOTOR_RPM : app->currentLimit_A;
      if (gEasyMotorCan.canOwned == 0U || app->state != APP_STATE_RUN || app->EnableRun == 0U ||
          app->ctrlMode != (speed ? APP_CTRL_MODE_SPEED : APP_CTRL_MODE_TORQUE))
      { return EASYMOTOR_REJECT_STATE; }
      if (speed)
      {
        /* 200W的0x700A口径：输出rad/s→电机rpm，再四舍五入到整数rpm。
         * 先检查有限性再舍入，避免非法值进入速度斜坡。 */
        value *= MOTOR_RPM_PER_OUTPUT_RAD_S;
        if (!isfinite(value)) { return EASYMOTOR_REJECT_RANGE; }
        value = roundf(value);
      }
      if (!isfinite(value) || value < -limit || value > limit) { return EASYMOTOR_REJECT_RANGE; }
      if (speed)
      {
        /* 与200W演示一致，10 motor rpm/s；从当前斜坡值计算时长。 */
        const float_t rampedHz = FIXP30_toF(Mci[0].pSTC->speed_ref_ramped_pu) *
            Mci[0].flashParams->scale.frequency;
        const float_t rampedRpm = rampedHz * 60.0f / Mci[0].pFOCVars->polePairs;
        float duration = fabsf(value - rampedRpm) * (1000.0f / DEMO_ACCEL_MOTOR_RPM_S);
        if (!isfinite(duration) || duration > 65535.0f) { return EASYMOTOR_REJECT_RANGE; }
        app->SpeedMode.durationms = (uint16_t)(duration + 0.5f);
        app->SpeedMode.speedReference_rpm = value;
        sFirstCommandPending = false;
      }
      else { app->TorqueMode.iqReference_A = value; }
      sLastCommandMs = receivedMs;
      return EASYMOTOR_REJECT_NONE;
    }
    if (!idle) { return EASYMOTOR_REJECT_STATE; }
    if (a->index == 0x701FU || a->index == 0x7020U)
    {
      const bool proportional = a->index == 0x701FU;
      const float limit = proportional ? 0.20f : 1.00f;
      const float conversion = OutputRadToElectricalHz();
      if (!isfinite(value) || value < 0.0f || value > limit) return EASYMOTOR_REJECT_RANGE;
      if (!isfinite(conversion) || !(conversion > 0.0f)) return EASYMOTOR_REJECT_UNAVAILABLE;
      if (proportional) MCI_SetPidSpeedKp(&Mci[0], value / conversion);
      else MCI_SetPidSpeedKi(&Mci[0], value / conversion);
      return EASYMOTOR_REJECT_NONE;
    }
    if (a->index == 0x7018U)
    {
      const float maxCurrent_A = (app->ctrlMode == APP_CTRL_MODE_VOLTAGE_OPEN)
          ? BOARD_OPEN_LOOP_PHASE_TRIP_A : NOMINAL_CURRENT_A_M1;
      if (!isfinite(value) || value < 0.01f || value > maxCurrent_A)
      { return EASYMOTOR_REJECT_RANGE; }
      app->currentLimit_A = value; return EASYMOTOR_REJECT_NONE;
    }
    if (a->index == 0x7026U)
    {
      if (a->rawValue < 1U || a->rawValue > 200U) { return EASYMOTOR_REJECT_RANGE; }
      sProtocol.reportPeriodCode = (uint16_t)a->rawValue; return EASYMOTOR_REJECT_NONE;
    }
    if (a->index == 0x7028U)
    {
      if (a->rawValue > 100000U || (a->rawValue != 0U && a->rawValue < 20U))
      { return EASYMOTOR_REJECT_RANGE; }
      /* 0仅关闭可选vendor超时；各模式固定上限看门狗始终有效。 */
      sProtocol.timeoutCode = a->rawValue; return EASYMOTOR_REJECT_NONE;
    }
    return EASYMOTOR_REJECT_PARAMETER;
  }
  return EASYMOTOR_REJECT_PROTOCOL;
}

bool EasyMotorCan_Init(void)
{
  uint32_t uid[2];
  hal_fdcan_nominal_bit_timing_t timing;
  hal_fdcan_clock_divider_t divider;
  uint32_t bitQuanta, divisor;
  memset((void *)&gEasyMotorCan, 0, sizeof(gEasyMotorCan));
  sRxHead = 0U; sRxTail = 0U; sTxHead = 0U; sTxTail = 0U;
  sStopRequest = 0U; sOverflow = 0U; sRecoveryPending = false;
  sHostSeen = false; sWasBusOff = false; sRunningSeen = false; sZeroReplyPending = false;
  sFirstCommandPending = false;
  sTxRetryPending = false;
  sSaveReplyPending = false;
  sReportedWatchSaveCount = 0U;
  sZeroSavePending = false;
  sIdentityReplyPending = false;
  memset(&sProtocol, 0, sizeof(sProtocol));
  (void)EasyMotorProtocol_SetNodeId(encoder_configuration_node_id());
  gEasyMotorCan.nodeId = EasyMotorCan_GetNodeId();
  sProtocol.reportPeriodCode = 19U; /* 100 ms；200W定义10+(code-1)*5。 */
  sProtocol.timeoutCode = 0U;
  /* 将96位UID折叠为协议64位；不冒充200W型号或承诺全球唯一。 */
  uid[0] = LL_GetUID_Word0() ^ LL_GetUID_Word2(); uid[1] = LL_GetUID_Word1();
  memcpy(sProtocol.uid, uid, sizeof(uid));
  sPreviousCycles = DWT->CYCCNT; sCycleRemainder = 0U; sNowMs = 0U;
  sLastReport = 0U; sLastHealth = 0U; sLastFaults = 0xFFU; sLastMode = 0xFFU;
  /* 读回实际RCC/分频及NBTP配置，不能只相信源码注释或上位机标签。
   * HAL时钟值是RCC计算值，不能代替示波器对振荡器实际频率的测量。 */
  gEasyMotorCan.kernelClockHz = HAL_FDCAN_GetClockFreq(mx_fdcan1_gethandle());
  divider = HAL_FDCAN_GetClockDivider(mx_fdcan1_gethandle());
  gEasyMotorCan.clockDivider = divider == HAL_FDCAN_CLOCK_DIV_1 ? 1U : (uint16_t)(2U * divider);
  HAL_FDCAN_GetNominalBitTiming(mx_fdcan1_gethandle(), &timing);
  gEasyMotorCan.nominalPrescaler = (uint16_t)timing.nominal_prescaler;
  gEasyMotorCan.nominalSeg1 = (uint16_t)timing.nominal_time_seg1;
  gEasyMotorCan.nominalSeg2 = (uint16_t)timing.nominal_time_seg2;
  gEasyMotorCan.nominalSjw = (uint16_t)timing.nominal_jump_width;
  bitQuanta = 1U + timing.nominal_time_seg1 + timing.nominal_time_seg2;
  divisor = (uint32_t)gEasyMotorCan.clockDivider * timing.nominal_prescaler * bitQuanta;
  if (gEasyMotorCan.kernelClockHz == 0U || divisor == 0U || timing.nominal_jump_width == 0U ||
      timing.nominal_jump_width > timing.nominal_time_seg2)
  { gEasyMotorCan.initError = 1U; return false; }
  gEasyMotorCan.nominalBitrate = gEasyMotorCan.kernelClockHz / divisor;
  gEasyMotorCan.samplePointPermille = (uint16_t)((1U + timing.nominal_time_seg1) * 1000U / bitQuanta);
  {
    uint32_t actualDivider = gEasyMotorCan.clockDivider;
    uint32_t kernelHz = gEasyMotorCan.kernelClockHz;
    gEasyMotorCan.nominalSjw_ns = (uint32_t)((uint64_t)timing.nominal_jump_width *
        timing.nominal_prescaler * actualDivider * 1000000000ULL / kernelHz);
  }
  if (gEasyMotorCan.nominalBitrate != 1000000U)
  { gEasyMotorCan.initError = 1U; return false; }
  if (!SetNodeFilter(0U, EasyMotorCan_GetNodeId()) || !SetNodeFilter(1U, 0xFEU))
  { gEasyMotorCan.initError = 4U; return false; }
  if (HAL_FDCAN_EnableInterrupts(mx_fdcan1_gethandle(), HAL_FDCAN_IT_RX_FIFO_0_MSG_LOST) != HAL_OK)
  { gEasyMotorCan.initError = 2U; return false; }
  if (HAL_FDCAN_Start(mx_fdcan1_gethandle()) != HAL_OK)
  { gEasyMotorCan.initError = 3U; return false; }
  gEasyMotorCan.ready = 1U;
  return true;
}

/** @brief RX IRQ仅检查封装及入队；Type4独立锁存，绕过RX拥塞，下一中频周期执行。 */
void HAL_FDCAN_RxFifo0Callback(hal_fdcan_handle_t *hfdcan, uint32_t events)
{
  uint32_t count, i;
  if (hfdcan != mx_fdcan1_gethandle()) { return; }
  gEasyMotorCan.rxInterrupts++;
  if ((events & HAL_FDCAN_IT_RX_FIFO_0_MSG_LOST) != 0U)
  { gEasyMotorCan.fifoLost++; sOverflow = 1U; }
  HAL_FDCAN_GetRxFifoFillLevel(hfdcan, HAL_FDCAN_RX_FIFO_0, &count);
  if (count > 3U) { count = 3U; }
  for (i = 0U; i < count; ++i)
  {
    hal_fdcan_rx_header_t header;
    uint8_t data[64]; /* HAL按DLC复制，先接64字节再检查长度。 */
    uint8_t next, head;
    if (HAL_FDCAN_GetReceivedMessage(hfdcan, HAL_FDCAN_RX_FIFO_0, &header, data) != HAL_OK)
    { gEasyMotorCan.invalidFrames++; break; }
    gEasyMotorCan.rxFrames++;
    gEasyMotorCan.lastRxId = header.b.identifier;
    if (header.b.identifier_type != HAL_FDCAN_ID_EXTENDED || header.b.frame_type != HAL_FDCAN_FRAME_DATA ||
        header.b.frame_format != HAL_FDCAN_HEADER_FRAME_FORMAT_CAN ||
        header.b.data_length != HAL_FDCAN_DATA_LEN_CAN_FDCAN_8_BYTE)
    { gEasyMotorCan.invalidFrames++; continue; }
    if (header.b.identifier == ((4UL << 24) | (EASYMOTOR_HOST_ID << 8) | EasyMotorCan_GetNodeId()))
    {
      uint8_t j, valid = data[0] <= 1U ? 1U : 0U;
      for (j = 1U; j < 8U; ++j) { if (data[j] != 0U) { valid = 0U; } }
      if (valid != 0U)
      {
        sStopRequest |= (data[0] == 1U) ? STOP_REQUEST | STOP_FAULT_ACK_REQUEST : STOP_REQUEST;
        continue;
      }
    }
    head = sRxHead;
    next = (uint8_t)((head + 1U) % QUEUE_CAPACITY);
    if (next == sRxTail) { gEasyMotorCan.rxDropped++; sOverflow = 1U; continue; }
    sRx[head].frame.id = header.b.identifier;
    memcpy(sRx[head].frame.data, data, 8U);
    sRx[head].cycles = DWT->CYCCNT;
    __DMB(); sRxHead = next;
  }
}

void EasyMotorCan_MediumTick(void)
{
  uint32_t now = DWT->CYCCNT, delta, mask;
  uint8_t stop, overflow, i;
  bool discard = false;
  if (gEasyMotorCan.ready == 0U || SystemCoreClock < 1000U) { return; }
  gEasyMotorCan.mediumTicks++;
  if (sSaveReplyPending && !encoder_alignment_flash_busy())
  {
    EasyMotorSnapshot snapshot = Snapshot();
    if (gEncoderAlignmentFlashStatus == 2U)
    {
      if (QueueAlignmentStatus(&snapshot)) sSaveReplyPending = false;
    }
    else
    {
      EasyMotorFrame request = { (22UL << 24) | (EASYMOTOR_HOST_ID << 8) | EasyMotorCan_GetNodeId(), {0} };
      EasyMotorFrame reply;
      RecordReject(&request, EASYMOTOR_STATUS_UNAVAILABLE, EASYMOTOR_REJECT_UNAVAILABLE);
      EasyMotorProtocol_Reject(&request, EASYMOTOR_STATUS_UNAVAILABLE, &snapshot, &reply);
      QueueReply(&reply);
      sSaveReplyPending = false;
    }
  }
  delta = now - sPreviousCycles; sPreviousCycles = now;
  /* 每1 ms累计，可跨多次DWT回绕；不依赖2 kHz HAL tick。 */
  {
    uint64_t total = (uint64_t)sCycleRemainder + delta;
    uint32_t cyclesPerMs = SystemCoreClock / 1000U;
    sNowMs += (uint32_t)(total / cyclesPerMs);
    sCycleRemainder = (uint32_t)(total % cyclesPerMs);
  }
  if ((uint32_t)(sNowMs - sLastHealth) >= 10U)
  {
    hal_fdcan_protocol_status_t status;
    hal_fdcan_error_counters_t errors;
    sLastHealth = sNowMs;
    if (HAL_FDCAN_GetErrorCounters(mx_fdcan1_gethandle(), &errors) == HAL_OK)
    {
      gEasyMotorCan.txErrorCounter = errors.tx_error_cnt; gEasyMotorCan.rxErrorCounter = errors.rx_error_cnt;
      gEasyMotorCan.errorLogCount += errors.global_cnt;
    }
    {
      uint8_t pending = 0U, buffer;
      gEasyMotorCan.txFifoFree = (uint8_t)HAL_FDCAN_GetTxFifoFreeLevel(mx_fdcan1_gethandle());
      for (buffer = 0U; buffer < 3U; ++buffer)
      {
        if (HAL_FDCAN_GetTxBufferMessageStatus(mx_fdcan1_gethandle(), 1UL << buffer) == HAL_FDCAN_TX_BUFFER_PENDING)
        { pending |= (uint8_t)(1U << buffer); }
      }
      gEasyMotorCan.txPendingMask = pending;
    }
    if (HAL_FDCAN_GetProtocolStatus(mx_fdcan1_gethandle(), &status) == HAL_OK)
    {
      gEasyMotorCan.busOff = status.bus_off == HAL_FDCAN_BUS_OFF_FLAG_SET ? 1U : 0U;
      gEasyMotorCan.errorPassive = status.error_status != 0U ? 1U : 0U;
      gEasyMotorCan.errorWarning = status.error_warning != 0U ? 1U : 0U;
      gEasyMotorCan.lastErrorCode = (uint8_t)status.last_error_code;
      if (status.last_error_code >= 1U && status.last_error_code <= 6U)
      {
        gEasyMotorCan.lastProtocolError = (uint8_t)status.last_error_code;
        gEasyMotorCan.lastProtocolErrorCycles = now;
        gEasyMotorCan.errorCodeSamples[(uint8_t)status.last_error_code]++;
      }
      if (gEasyMotorCan.busOff != 0U && !sWasBusOff)
      {
        gEasyMotorCan.busOffCount++; StopOwned(EASYMOTOR_STOP_BUS_OFF);
        sProtocol.reporting = false; sHostSeen = false; sRecoveryPending = true;
        discard = true;
      }
      sWasBusOff = gEasyMotorCan.busOff != 0U;
    }
  }
  /* RX=13可抢占SysTick中频=15；临界区保证事件取走和清除的原子性。 */
  mask = __get_PRIMASK(); __disable_irq();
  stop = sStopRequest; sStopRequest = 0U;
  overflow = sOverflow; sOverflow = 0U;
  __set_PRIMASK(mask);
  if (overflow != 0U)
  { StopOwned(EASYMOTOR_STOP_RX_OVERFLOW); discard = true; }
  if ((stop & STOP_REQUEST) != 0U)
  {
    StopOwned(EASYMOTOR_STOP_HOST);
    if ((stop & STOP_FAULT_ACK_REQUEST) != 0U)
    {
      /* Keep the SDK's active-fault check and acknowledgement atomic. */
      mask = __get_PRIMASK(); __disable_irq();
      (void)MCI_FaultAcknowledged(&Mci[0]);
      __set_PRIMASK(mask);
    }
    discard = true;
  }
  if (gEasyMotorCan.canOwned != 0U)
  {
    uint32_t timeout = gUserApp[0].ctrlMode == APP_CTRL_MODE_SPEED ?
        SPEED_COMMAND_TIMEOUT_MS : COMMAND_TIMEOUT_MS;
    uint32_t optional = sProtocol.timeoutCode / 20U;
    /* 参考200W区分零给定待命与运动命令超时；本板待命额外限制10 s。
     * 读参数/报告/重复Enable不续命，首条Type1/0x700A后不再回到待命。 */
    if (sFirstCommandPending) { timeout = FIRST_COMMAND_TIMEOUT_MS; }
    if (optional != 0U && optional < timeout) { timeout = optional; }
    if (gUserApp[0].EnableRun == 0U || MCI_GetCurrentFaults(&Mci[0]) != 0U ||
        MCI_GetOccurredFaults(&Mci[0]) != 0U)
    { StopOwned(EASYMOTOR_STOP_APPLICATION); discard = true; }
    else
    {
      if (gUserApp[0].state == APP_STATE_RUN && !sRunningSeen)
      { sRunningSeen = true; sLastCommandMs = sNowMs; }
      if ((!sRunningSeen && (uint32_t)(sNowMs - sStartMs) >= START_TIMEOUT_MS) ||
          (sRunningSeen && (uint32_t)(sNowMs - sLastCommandMs) >= timeout))
      {
        gEasyMotorCan.commandTimeouts++; StopOwned(EASYMOTOR_STOP_TIMEOUT); discard = true;
      }
    }
  }
  if (discard || gEasyMotorCan.busOff != 0U || sRecoveryPending)
  {
    /* RX可抢占，必须原子丢弃此时全部请求，避免漏留故障前的使能。 */
    mask = __get_PRIMASK(); __disable_irq();
    sRxTail = sRxHead;
    __set_PRIMASK(mask);
    if ((stop & STOP_REQUEST) != 0U)
    {
      EasyMotorFrame reply; EasyMotorSnapshot snapshot = Snapshot();
      EasyMotorProtocol_Feedback(&snapshot, &reply); QueueReply(&reply);
    }
    return;
  }
  for (i = 0U; i < 2U; ++i)
  {
    uint8_t head = sRxHead;
    ReceivedFrame request;
    EasyMotorFrame reply;
    EasyMotorAction action;
    EasyMotorSnapshot snapshot;
    uint32_t ageMs;
    if (sRxTail == head) { break; }
    __DMB(); request = sRx[sRxTail];
    __DMB();
    sRxTail = (uint8_t)((sRxTail + 1U) % QUEUE_CAPACITY);
    /* 先复制帧再取当前时间；RX可在本tick入口之后发布较新的帧。 */
    ageMs = (uint32_t)(DWT->CYCCNT - request.cycles) / (SystemCoreClock / 1000U);
    gEasyMotorCan.lastRequestId = request.frame.id;
    if (ageMs >= REQUEST_MAX_AGE_MS)
    {
      gEasyMotorCan.staleFrames++; gEasyMotorCan.lastReject = EASYMOTOR_REJECT_STALE;
      continue;
    }
    snapshot = Snapshot();
    if ((request.frame.id >> 24) == 17U)
    {
      const uint16_t index = (uint16_t)(request.frame.data[0] |
          ((uint16_t)request.frame.data[1] << 8));
      if (index == 0x3006U)
      {
        snapshot.motorTemperatureValid = R00_ReadMotorTemperature_dC(&snapshot.motorTemperature_dC);
      }
      else
      {
        ReadControllerParameters(&snapshot);
      }
    }
    if (EasyMotorProtocol_Handle(&sProtocol, &request.frame, &snapshot, &reply))
    {
      if ((request.frame.id >> 24) == 0U)
      {
        gEasyMotorCan.enumRequests++; gEasyMotorCan.enumReplies++;
        gEasyMotorCan.lastEnumRxCycles = request.cycles;
      }
      if ((request.frame.id >> 24) == 17U)
      {
        EasyMotorStatus status = (EasyMotorStatus)((reply.id >> 16) & 0xFFU);
        gEasyMotorCan.parameterReads++;
        gEasyMotorCan.lastParameter = (uint16_t)((uint16_t)request.frame.data[0] |
            ((uint16_t)request.frame.data[1] << 8));
        if (status != EASYMOTOR_STATUS_OK)
        {
          gEasyMotorCan.parameterReadErrors++;
          RecordReject(&request.frame, status, status == EASYMOTOR_STATUS_UNKNOWN ?
                       EASYMOTOR_REJECT_PARAMETER : EASYMOTOR_REJECT_UNAVAILABLE);
        }
      }
      /* 单次 Type2 轮询只回复当前快照，不启用连接后的异步通知。 */
      if ((request.frame.id >> 24) != 2U) sHostSeen = true;
      QueueReply(&reply); continue;
    }
    if (EasyMotorProtocol_DecodeAction(&request.frame, &action))
    {
      EasyMotorReject rejected;
      gEasyMotorCan.lastParameter = action.kind == EASYMOTOR_ACTION_WRITE ? action.index : 0U;
      rejected = Apply(&action, sNowMs - ageMs);
      gEasyMotorCan.lastReject = (uint8_t)rejected;
      if (rejected == EASYMOTOR_REJECT_NONE) { gEasyMotorCan.commandsAccepted++; }
      else
      {
        EasyMotorStatus status = RejectStatus(rejected);
        RecordReject(&request.frame, status, rejected);
        snapshot = Snapshot();
        EasyMotorProtocol_Reject(&request.frame, status, &snapshot, &reply);
        QueueReply(&reply); gEasyMotorCan.rejectionReplies++;
      }
      if (action.kind == EASYMOTOR_ACTION_WRITE)
      {
        gEasyMotorCan.parameterWrites++;
        if (rejected != EASYMOTOR_REJECT_NONE) { gEasyMotorCan.parameterWriteErrors++; }
      }
      if (action.kind == EASYMOTOR_ACTION_SAVE)
      {
        if (rejected == EASYMOTOR_REJECT_NONE) sSaveReplyPending = true;
        sHostSeen = true;
        continue; /* 等待主循环完成读回校验，再确认保存成功。 */
      }
      if (action.kind == EASYMOTOR_ACTION_ZERO && rejected == EASYMOTOR_REJECT_NONE)
      {
        sZeroReplyPending = true; sHostSeen = true;
        sZeroSavePending = false;
        sZeroRequestMs = sNowMs;
        continue;
      }
      if (action.kind == EASYMOTOR_ACTION_SET_ID) {
        sHostSeen = true;
        continue; /* 成功以新地址Type0回复，失败已在上方发送Type21。 */
      }
      if (action.kind == EASYMOTOR_ACTION_ZERO)
      {
        /* 拒绝已发送Type21；旧GUI会把mode0/零占位误判成功，因此不再发送Type2。 */
        snapshot = Snapshot();
        sLastMode = snapshot.mode; sHostSeen = true;
        continue;
      }
      snapshot = Snapshot();
      EasyMotorProtocol_Feedback(&snapshot, &reply); QueueReply(&reply); sHostSeen = true;
    }
    else
    {
      if (EasyMotorProtocol_IsAppRequest(&request.frame))
      {
        uint8_t type = (uint8_t)(request.frame.id >> 24);
        EasyMotorStatus status = EASYMOTOR_STATUS_FORMAT;
        EasyMotorReject reason = EASYMOTOR_REJECT_FORMAT;
        if (type == 7U || type == 22U)
        {
          uint8_t j;
          bool zeros = true;
          for (j = 0U; j < 8U; ++j) { if (request.frame.data[j] != 0U) { zeros = false; } }
          if (zeros)
          { status = EASYMOTOR_STATUS_UNAVAILABLE; reason = EASYMOTOR_REJECT_UNAVAILABLE; }
          if (type == 7U && ((request.frame.id >> 16) & 0xFFU) > 0x7FU)
          { status = EASYMOTOR_STATUS_RANGE; reason = EASYMOTOR_REJECT_RANGE; }
        }
        RecordReject(&request.frame, status, reason);
        snapshot = Snapshot();
        EasyMotorProtocol_Reject(&request.frame, status, &snapshot, &reply);
        QueueReply(&reply); gEasyMotorCan.rejectionReplies++; sHostSeen = true;
      }
      else { gEasyMotorCan.rejected++; gEasyMotorCan.lastReject = EASYMOTOR_REJECT_PROTOCOL; }
    }
  }
  if (sIdentityReplyPending) {
    EasyMotorFrame request = { (EASYMOTOR_HOST_ID << 8) | EasyMotorCan_GetNodeId(), {0} };
    EasyMotorFrame reply;
    EasyMotorSnapshot snapshot = Snapshot();
    if (EasyMotorProtocol_Handle(&sProtocol, &request, &snapshot, &reply) && QueueReply(&reply))
      sIdentityReplyPending = false;
  }
  /* 自动或 IAR 保存经读回校验后，刷新 App 的 0x7033。队满时保留待报状态。 */
  const uint32_t watchSaveCount = gEncoderAlignmentWatchSaveCount;
  if (sHostSeen && watchSaveCount != sReportedWatchSaveCount)
  {
    EasyMotorSnapshot snapshot = Snapshot();
    if (QueueAlignmentStatus(&snapshot)) sReportedWatchSaveCount = watchSaveCount;
  }
  /* Type6在捕获下一健康样本后自动保存；只有读回成功才确认置零成功。 */
  if (sZeroReplyPending)
  {
    EasyMotorSnapshot snapshot = Snapshot();
    bool failed = !sZeroSavePending &&
      ((gUserApp[0].MITMode.outputZeroReq == 0U && gUserApp[0].MITMode.outputZeroAccepted == 0U) ||
       (uint32_t)(sNowMs - sZeroRequestMs) >= 1000U);
    if (failed) gEncoderJointZeroFlashStatus = 3U;
    if (!failed && !sZeroSavePending && gUserApp[0].MITMode.outputZeroAccepted && snapshot.outputValid) {
      sZeroSavePending = encoder_joint_zero_flash_request();
      failed = !sZeroSavePending;
      if (failed && gEncoderJointZeroFlashStatus != 1U) gEncoderJointZeroFlashStatus = 3U;
    }
    if (failed || (sZeroSavePending && !encoder_alignment_flash_busy())) {
      EasyMotorFrame reply;
      if (!failed && gEncoderJointZeroFlashStatus == 2U) {
        EasyMotorProtocol_Feedback(&snapshot, &reply);
      } else {
        EasyMotorFrame request = { (6UL << 24) | (EASYMOTOR_HOST_ID << 8) | EasyMotorCan_GetNodeId(), {1U} };
        RecordReject(&request, EASYMOTOR_STATUS_UNAVAILABLE, EASYMOTOR_REJECT_UNAVAILABLE);
        EasyMotorProtocol_Reject(&request, EASYMOTOR_STATUS_UNAVAILABLE, &snapshot, &reply);
      }
      if (QueueReply(&reply)) { sZeroReplyPending = false; sZeroSavePending = false; }
    }
  }
  {
    EasyMotorSnapshot snapshot = Snapshot();
    if (sHostSeen && !sZeroReplyPending && snapshot.mode != sLastMode)
    {
      EasyMotorFrame reply;
      /* 状态变化即上报，不依赖Type24；速度演示需等待真实MOTOR。 */
      {
        EasyMotorProtocol_Feedback(&snapshot, &reply);
        /* 上位机在RUN后关闭主动报告；IDLE入队失败时必须下周期重试。 */
        if (QueueReply(&reply))
        {
          sLastMode = snapshot.mode;
        }
      }
    }
    else if (!sHostSeen) { sLastMode = snapshot.mode; }
  }
  if (!sZeroReplyPending &&
      (uint32_t)(sNowMs - sLastReport) >= (10U + ((uint32_t)sProtocol.reportPeriodCode - 1U) * 5U))
  {
    EasyMotorSnapshot snapshot = Snapshot();
    EasyMotorFrame reply;
    uint8_t faults = (uint8_t)(snapshot.faults | (snapshot.outputValid ? 0U : 0x20U));
    sLastReport = sNowMs;
    if (sHostSeen && faults != sLastFaults)
    { EasyMotorProtocol_Fault(&snapshot, &reply); QueueReply(&reply); }
    else if (sHostSeen && sProtocol.reporting)
    { EasyMotorProtocol_Feedback(&snapshot, &reply); QueueReply(&reply); }
    sLastFaults = faults;
  }
}

void EasyMotorCan_Poll(void)
{
  EasyMotorFrame reply;
  uint32_t mask;
  uint8_t head, tail;
  if (gEasyMotorCan.ready == 0U) { return; }
  gEasyMotorCan.mainPolls++;
  if (sRecoveryPending)
  {
    (void)HAL_FDCAN_ReqAbortOfTxBuffer(mx_fdcan1_gethandle(), 7U);
    if (HAL_FDCAN_Recover(mx_fdcan1_gethandle()) == HAL_OK) { gEasyMotorCan.recoverRequests++; }
    /* 中频可抢占，清队列时保证索引一致；不在临界区调用HAL。 */
    mask = __get_PRIMASK(); __disable_irq();
    sTxTail = sTxHead; sRecoveryPending = false;
    sTxRetryPending = false;
    __set_PRIMASK(mask);
    return;
  }
  if (sTxRetryPending && (uint32_t)(DWT->CYCCNT - sTxRetryCycles) < SystemCoreClock / 1000U)
  { return; }
  head = sTxHead; tail = sTxTail;
  if (gEasyMotorCan.busOff != 0U || tail == head ||
      HAL_FDCAN_GetTxFifoFreeLevel(mx_fdcan1_gethandle()) == HAL_FDCAN_TX_FIFO_FREE_LEVEL_0)
  { return; }
  __DMB(); reply = sTx[sTxTail];
  {
    hal_fdcan_tx_header_t header = {0};
    header.b.identifier = reply.id; header.b.identifier_type = HAL_FDCAN_ID_EXTENDED;
    header.b.frame_type = HAL_FDCAN_FRAME_DATA;
    header.b.frame_format = HAL_FDCAN_HEADER_FRAME_FORMAT_CAN;
    header.b.bit_rate_switch = HAL_FDCAN_BIT_RATE_SWITCH_OFF;
    header.b.data_length = HAL_FDCAN_DATA_LEN_CAN_FDCAN_8_BYTE;
    if (HAL_FDCAN_ReqTransmitMsgFromFIFOQ(mx_fdcan1_gethandle(), &header, reply.data) == HAL_OK)
    {
      /* 提交成功才释放软件队列槽；失败时保留同一回复，1 ms后非阻塞重试。 */
      __DMB(); sTxTail = (uint8_t)((tail + 1U) % QUEUE_CAPACITY);
      sTxRetryPending = false;
      gEasyMotorCan.txQueued++; gEasyMotorCan.lastTxId = reply.id;
      if ((reply.id >> 24) == 0U)
      { gEasyMotorCan.enumTxSubmitted++; gEasyMotorCan.lastEnumTxCycles = DWT->CYCCNT; }
    }
    else
    {
      gEasyMotorCan.txErrors++;
      sTxRetryCycles = DWT->CYCCNT; sTxRetryPending = true;
    }
  }
}
