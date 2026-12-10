/** @file easymotor_protocol.c
 * @brief RS04 字段编码：反馈大端 u16，参数索引及数值小端；保留真实不可用状态。
 */
#include "easymotor_protocol.h"
#include <string.h>
#include <math.h>
#include <stddef.h>
static volatile uint8_t sNodeId = EASYMOTOR_NODE_ID;
uint8_t EasyMotorProtocol_GetNodeId(void) { return sNodeId; }
bool EasyMotorProtocol_SetNodeId(uint8_t nodeId)
{
  if (nodeId > 0x7FU) return false;
  sNodeId = nodeId;
  return true;
}
/** @brief 单播匹配当前地址；0xFE广播只用于只读身份枚举。 */
static bool IsTarget(const EasyMotorFrame *r)
{
  return (r->id & 0xFFU) == sNodeId ||
    ((r->id >> 24) == 0U && (r->id & 0xFFU) == 0xFEU);
}

/** @brief 与App全参数表对应的常量合同；拒绝原因不再全部落入未知参数。 */
static const EasyMotorParameterInfo sParameters[] =
{
#define EASYMOTOR_PARAMETER(index, kind, readable, writable) \
  { index, EASYMOTOR_VALUE_##kind, (readable) != 0, (writable) != 0 },
#include "easymotor_parameters.def"
#undef EASYMOTOR_PARAMETER
};

const EasyMotorParameterInfo *EasyMotorProtocol_Parameter(uint16_t index)
{
  size_t i;
  for (i = 0U; i < sizeof(sParameters) / sizeof(sParameters[0]); ++i)
  { if (sParameters[i].index == index) { return &sParameters[i]; } }
  return NULL;
}

bool EasyMotorProtocol_IsAppRequest(const EasyMotorFrame *r)
{
  uint8_t type = (uint8_t)(r->id >> 24);
  if (r->id > 0x1FFFFFFFU || !IsTarget(r)) { return false; }
  if (type == 1U) { return true; } /* Type1中间16位为转矩。 */
  if (((r->id >> 8) & 0xFFU) != EASYMOTOR_HOST_ID) { return false; }
  if (type != 7U && ((r->id >> 16) & 0xFFU) != 0U) { return false; }
  return type == 0U || type == 3U || type == 4U || type == 6U || type == 7U ||
         type == 17U || type == 18U || type == 22U || type == 24U;
}

/** @brief 读取参数位型；不依赖对齐访问或主机字节序。 */
static uint32_t GetU32(const uint8_t *in)
{
  return (uint32_t)in[0] | ((uint32_t)in[1] << 8) |
         ((uint32_t)in[2] << 16) | ((uint32_t)in[3] << 24);
}
/** @brief 读取大端uint16并线性还原线协议物理量。 */
static float DecodeU16(const uint8_t *in, float low, float high)
{
  uint16_t raw = (uint16_t)(((uint16_t)in[0] << 8) | in[1]);
  return low + (float)raw * ((high - low) / 65535.0f);
}
/** @brief 检查保留字节，避免将截断或其他协议帧当作合法命令。 */
static bool Zeros(const uint8_t *data, uint8_t start, uint8_t end)
{
  uint8_t i;
  for (i = start; i < end; ++i) { if (data[i] != 0U) { return false; } }
  return true;
}

bool EasyMotorProtocol_DecodeAction(const EasyMotorFrame *r, EasyMotorAction *a)
{
  uint8_t type = (uint8_t)(r->id >> 24);
  if (r->id > 0x1FFFFFFFU || !IsTarget(r)) { return false; }
  memset(a, 0, sizeof(*a));
  if (type == 1U)
  {
    uint16_t torque = (uint16_t)(r->id >> 8);
    a->kind = EASYMOTOR_ACTION_MIT;
    a->position_rad = DecodeU16(r->data, -12.5663706f, 12.5663706f);
    a->velocity_rad_s = DecodeU16(r->data + 2, -15.0f, 15.0f);
    a->kp = DecodeU16(r->data + 4, 0.0f, 5000.0f);
    a->kd = DecodeU16(r->data + 6, 0.0f, 100.0f);
    /* 两个中点码均表示精确零，其余编码按关节输出侧 ±120 Nm 线性映射。 */
    a->torque_Nm = (torque == 0x7FFFU || torque == 0x8000U) ? 0.0f :
        -120.0f + ((float)torque / 65535.0f) * 240.0f;
    return true;
  }
  if (type == 7U && ((r->id >> 8) & 0xFFU) == EASYMOTOR_HOST_ID && Zeros(r->data, 0U, 8U))
  { a->kind = EASYMOTOR_ACTION_SET_ID; a->rawValue = (r->id >> 16) & 0xFFU; return true; }
  if (((r->id >> 8) & 0xFFFFU) != EASYMOTOR_HOST_ID) { return false; }
  if (type == 18U && Zeros(r->data, 2U, 4U))
  {
    a->kind = EASYMOTOR_ACTION_WRITE;
    a->index = (uint16_t)((uint16_t)r->data[0] | ((uint16_t)r->data[1] << 8));
    a->rawValue = GetU32(r->data + 4);
    return true;
  }
  if (type == 22U && Zeros(r->data, 0U, 8U)) { a->kind = EASYMOTOR_ACTION_SAVE; return true; }
  if (type == 3U && Zeros(r->data, 0U, 8U)) { a->kind = EASYMOTOR_ACTION_ENABLE; return true; }
  if (type == 4U && r->data[0] <= 1U && Zeros(r->data, 1U, 8U))
  { a->kind = EASYMOTOR_ACTION_STOP; a->rawValue = r->data[0]; return true; }
  if (type == 6U && r->data[0] == 1U && Zeros(r->data, 1U, 8U))
  { a->kind = EASYMOTOR_ACTION_ZERO; return true; }
  return false;
}

/** @brief 运行时节点回复；Type0按200W目标0xFE，其他回复目标固定主机0xFD。 */
static uint32_t ResponseId(uint8_t type, uint8_t status)
{
  return ((uint32_t)type << 24) | ((uint32_t)status << 16)
       | ((uint32_t)sNodeId << 8) | (type == 0U ? 0xFEU : EASYMOTOR_HOST_ID);
}
/** @brief 将有限物理量量化为大端 u16；非法值使用物理零，调用方须同时报告无效。 */
static void EncodeU16(uint8_t *out, float value, float low, float high)
{
  uint32_t raw;
  if (!isfinite(value)) { value = 0.0f; }
  if (value < low) { value = low; }
  if (value > high) { value = high; }
  raw = (uint32_t)((value - low) * (65535.0f / (high - low)) + 0.5f);
  if (raw > 65535U) { raw = 65535U; }
  out[0] = (uint8_t)(raw >> 8); out[1] = (uint8_t)raw;
}
/** @brief 小端写入无符号 32 位，不依赖主机字节序。 */
static void PutU32(uint8_t *out, uint32_t value)
{
  uint8_t i;
  for (i = 0U; i < 4U; ++i) { out[i] = (uint8_t)(value >> (8U * i)); }
}
/** @brief 将 IEEE754 float 的位型写入小端值域。 */
static void PutFloat(uint8_t *out, float value)
{
  uint32_t bits;
  memcpy(&bits, &value, sizeof(bits)); PutU32(out, bits);
}
/** @brief 合并输出无效标志；无效零占位不代表真实静止。 */
static uint8_t Faults(const EasyMotorSnapshot *s)
{
  bool valid = s->outputValid && isfinite(s->position_rad) && isfinite(s->velocity_rad_s);
  return (uint8_t)((s->faults | (valid ? 0U : 0x20U)) & 0x3FU);
}
void EasyMotorProtocol_Feedback(const EasyMotorSnapshot *s, EasyMotorFrame *reply)
{
  memset(reply, 0, sizeof(*reply));
  reply->id = ResponseId(2U, (uint8_t)((s->mode << 6) | Faults(s)));
  EncodeU16(reply->data, s->outputValid ? s->position_rad : 0.0f, -12.5663706f, 12.5663706f);
  EncodeU16(reply->data + 2, s->outputValid ? s->velocity_rad_s : 0.0f, -15.0f, 15.0f);
  reply->data[4] = 0x80U; /* 力矩未经标定；0x8000 为协议物理零，不能用 Iq 冒充 Nm。 */
}
void EasyMotorProtocol_Fault(const EasyMotorSnapshot *s, EasyMotorFrame *reply)
{
  uint32_t fault = s->faultCode;
  memset(reply, 0, sizeof(*reply)); reply->id = ResponseId(21U, 0U);
  /* Type21与Type2位定义不同，按200W RS04合同逐项映射。 */
  if ((s->faults & 0x01U) != 0U) { fault |= 1UL << 2; }
  if ((s->faults & 0x02U) != 0U) { fault |= 1UL << 1; }
  if ((s->faults & 0x04U) != 0U) { fault |= 1UL << 0; }
  if ((s->faults & 0x08U) != 0U || !s->outputValid) { fault |= 1UL << 9; }
  if ((Faults(s) & 0x20U) != 0U) { fault |= 1UL << 7; }
  PutU32(reply->data, fault);
}
void EasyMotorProtocol_Reject(const EasyMotorFrame *r, EasyMotorStatus status,
                             const EasyMotorSnapshot *s, EasyMotorFrame *out)
{
  uint8_t type = (uint8_t)(r->id >> 24);
  if (type == 17U)
  {
    memset(out, 0, sizeof(*out));
    out->id = ResponseId(17U, (uint8_t)status);
    out->data[0] = r->data[0]; out->data[1] = r->data[1];
    return;
  }
  EasyMotorProtocol_Fault(s, out);
  PutU32(out->data + 4, 0x80000000UL | ((uint32_t)type << 16) | ((uint32_t)status << 8));
}
bool EasyMotorProtocol_Handle(EasyMotorProtocol *p, const EasyMotorFrame *r,
                             const EasyMotorSnapshot *s, EasyMotorFrame *out)
{
  uint8_t type = (uint8_t)(r->id >> 24);
  uint16_t index;
  uint8_t error = 0U;
  const EasyMotorParameterInfo *info;
  /* 固定主机，避免来自其他节点的响应被误当请求或改变上报目标。 */
  if (r->id > 0x1FFFFFFFU || !IsTarget(r) || ((r->id >> 8) & 0xFFFFU) != EASYMOTOR_HOST_ID)
  { return false; }
  memset(out, 0, sizeof(*out));
  if (type == 0U)
  {
    if (!Zeros(r->data, 0U, 8U)) { return false; }
    out->id = ResponseId(0U, 0U); memcpy(out->data, p->uid, 8U); return true;
  }
  /* 整机 SDK 轮询：指定节点的 Type2 单次查询，不改变主动上报设置。 */
  if (type == 2U)
  {
    if (r->data[0] != 1U || !Zeros(r->data, 1U, 8U)) { return false; }
    EasyMotorProtocol_Feedback(s, out);
    return true;
  }
  if (type == 24U)
  {
    uint8_t i;
    for (i = 0U; i < 7U; ++i) { if (r->data[i] != 0U) { return false; } }
    if (r->data[7] > 1U) { return false; }
    p->reporting = r->data[7] != 0U; EasyMotorProtocol_Feedback(s, out); return true;
  }
  /* 运动、写参数、Type7改ID及Type22保存由动作入口处理。 */
  if (type != 17U || !Zeros(r->data, 2U, 8U)) { return false; }
  index = (uint16_t)((uint16_t)r->data[0] | ((uint16_t)r->data[1] << 8));
  out->data[0] = r->data[0]; out->data[1] = r->data[1];
  info = EasyMotorProtocol_Parameter(index);
  if (info == NULL || !info->readable)
  {
    error = info == NULL ? EASYMOTOR_STATUS_UNKNOWN : EASYMOTOR_STATUS_UNAVAILABLE;
    out->id = ResponseId(17U, error); return true;
  }
  switch (index)
  {
    case 0x3005U:
      out->data[4] = (uint8_t)s->boardTemperature_dC;
      out->data[5] = (uint8_t)((uint16_t)s->boardTemperature_dC >> 8); break;
    case 0x3006U:
      if (!s->motorTemperatureValid) { error = EASYMOTOR_STATUS_UNAVAILABLE; break; }
      out->data[4] = (uint8_t)s->motorTemperature_dC;
      out->data[5] = (uint8_t)((uint16_t)s->motorTemperature_dC >> 8);
      break;
    case 0x7005U:
      if (s->runMode > 3U) { error = 2U; }
      else { out->data[4] = s->runMode; } break;
    case 0x7006U: PutFloat(out->data + 4, s->iqReference_A); break;
    case 0x700AU: PutFloat(out->data + 4, s->speedReference_rad_s); break;
    case 0x700BU: PutFloat(out->data + 4, s->torqueLimit_Nm); break;
    case 0x7010U: PutFloat(out->data + 4, s->currentKp_V_per_A); break;
    case 0x7011U: PutFloat(out->data + 4, s->currentKi_V_per_As); break;
    case 0x7016U: PutFloat(out->data + 4, s->positionReference_rad); break;
    case 0x7017U: PutFloat(out->data + 4, s->speedLimit_rad_s); break;
    case 0x7018U: PutFloat(out->data + 4, s->currentLimit_A); break;
    case 0x7019U:
      if (!s->outputValid || !isfinite(s->position_rad)) { error = 2U; }
      else { PutFloat(out->data + 4, s->position_rad); } break;
    case 0x701AU:
      if (!isfinite(s->iq_A)) { error = 2U; }
      else { PutFloat(out->data + 4, s->iq_A); } break;
    case 0x701BU:
      if (!s->outputValid || !isfinite(s->velocity_rad_s)) { error = 2U; }
      else { PutFloat(out->data + 4, s->velocity_rad_s); } break;
    case 0x701CU:
      if (!isfinite(s->busVoltage_V)) { error = 2U; }
      else { PutFloat(out->data + 4, s->busVoltage_V); } break;
    case 0x701EU: PutFloat(out->data + 4, s->positionKp_Nm_per_rad); break;
    case 0x701FU: PutFloat(out->data + 4, s->speedKp_A_per_rad_s); break;
    case 0x7020U: PutFloat(out->data + 4, s->speedKi_A_per_rad); break;
    case 0x7024U: PutFloat(out->data + 4, s->speedLimit_rad_s); break;
    case 0x7025U: PutFloat(out->data + 4, s->acceleration_rad_s2); break;
    case 0x7026U:
      out->data[4] = (uint8_t)p->reportPeriodCode;
      out->data[5] = (uint8_t)(p->reportPeriodCode >> 8); break;
    case 0x7028U: PutU32(out->data + 4, p->timeoutCode); break;
    case 0x7029U: out->data[4] = s->zeroValid; break;
    case 0x7032U: out->data[4] = s->torqueCalibrated ? 1U : 0U; break;
    case 0x7033U: out->data[4] = s->alignmentValid; break;
    case 0x7040U: PutU32(out->data + 4, s->nativeFaults); break; /* C552 扩展，原生故障。 */
    case 0x7041U: PutU32(out->data + 4, s->lastRejectInfo); break;
    case 0x7042U: PutU32(out->data + 4, s->lastRejectedRequestId); break;
    case 0x7043U:
      if (!s->outputValid || !isfinite(s->continuousPosition_rad)) { error = 2U; }
      else { PutFloat(out->data + 4, s->continuousPosition_rad); } break;
    default: error = 1U; break; /* 未实现参数明确拒绝，不返回假值。 */
  }
  if (error == 0U && info->kind == EASYMOTOR_VALUE_F32)
  {
    uint32_t bits = GetU32(out->data + 4);
    float value;
    memcpy(&value, &bits, sizeof(value));
    if (!isfinite(value)) { error = EASYMOTOR_STATUS_UNAVAILABLE; }
  }
  if (error != 0U) { memset(out->data + 4, 0, 4U); }
  out->id = ResponseId(17U, error); return true;
}
