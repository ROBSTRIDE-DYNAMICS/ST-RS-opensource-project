/** @file easymotor_protocol.h
 * @brief EasyMotor 经典 CAN 编解码；无 HAL 依赖，命令须由中频任务验证后执行。
 */
#ifndef EASYMOTOR_PROTOCOL_H
#define EASYMOTOR_PROTOCOL_H
#include <stdint.h>
#include <stdbool.h>

/** @brief 电机默认节点127和固定主机253；运行时地址由GetNodeId读取。 */
#define EASYMOTOR_NODE_ID 0x7FU
#define EASYMOTOR_HOST_ID 0xFDU
/** @brief 当前节点地址；仅通信层在完成硬件滤波器切换后设置。 */
uint8_t EasyMotorProtocol_GetNodeId(void);
bool EasyMotorProtocol_SetNodeId(uint8_t nodeId);

/** @brief Type17回复状态；0～2保留既有含义，其余用于明确拒绝原因。 */
typedef enum
{
  EASYMOTOR_STATUS_OK = 0, EASYMOTOR_STATUS_UNKNOWN = 1,
  EASYMOTOR_STATUS_UNAVAILABLE = 2, EASYMOTOR_STATUS_READ_ONLY = 3,
  EASYMOTOR_STATUS_RANGE = 4, EASYMOTOR_STATUS_STATE = 5,
  EASYMOTOR_STATUS_FORMAT = 6
} EasyMotorStatus;
/** @brief 线协议值类型；所有类型占4字节值域，未使用的高位清零。 */
typedef enum
{
  EASYMOTOR_VALUE_U8, EASYMOTOR_VALUE_I16, EASYMOTOR_VALUE_U16,
  EASYMOTOR_VALUE_U32, EASYMOTOR_VALUE_F32
} EasyMotorValueKind;
/** @brief 全部上位机已知参数的能力表；unavailable条目也必须有独立合同。 */
typedef struct
{
  uint16_t index;
  EasyMotorValueKind kind;
  bool readable, writable;
} EasyMotorParameterInfo;
/** @brief 返回常量参数描述；未知索引返回空指针，不访问外设。 */
const EasyMotorParameterInfo *EasyMotorProtocol_Parameter(uint16_t index);

/** @brief 29 位扩展数据帧；本协议仅接受长度为 8 的经典帧。 */
typedef struct { uint32_t id; uint8_t data[8]; } EasyMotorFrame;

/** @brief 中频取得的一致快照；位置 rad、速度 rad/s、电流 A、电压 V。 */
typedef struct
{
  float position_rad, velocity_rad_s, iq_A, busVoltage_V;
  float continuousPosition_rad;
  uint32_t nativeFaults; /**< MCSDK 原始故障，仅扩展只读参数返回。 */
  uint32_t faultCode;    /**< Type21的32位RS04故障位，区别于Type2六位故障。 */
  float currentLimit_A, iqReference_A, speedReference_rad_s;
  float torqueLimit_Nm, positionReference_rad, positionKp_Nm_per_rad;
  float currentKp_V_per_A, currentKi_V_per_As;
  float speedKp_A_per_rad_s, speedKi_A_per_rad;
  float speedLimit_rad_s, acceleration_rad_s2;
  uint32_t lastRejectInfo, lastRejectedRequestId; /**< C552诊断，见0x7041/42。 */
  int16_t boardTemperature_dC; /**< 板级 NTC，0.1 °C；不是 MCU 内核或电机温度。 */
  int16_t motorTemperature_dC; /**< J201 电机 NTC，0.1 °C。 */
  bool motorTemperatureValid;
  uint8_t zeroValid, alignmentValid;
  uint8_t mode;         /**< RS04 状态：0 停止、1 启动、2 运行。 */
  uint8_t runMode;      /**< RS04 模式：0 MIT、2 速度、3 电流。 */
  uint8_t faults;       /**< RS04 六位故障掩码。 */
  bool torqueCalibrated; /**< 已配置双向关节转矩标定，用于 0x7032 回读。 */
  bool outputValid;     /**< EB 电机累计角新鲜、已置关节零位且多圈连续。 */
} EasyMotorSnapshot;

/** @brief 中频任务独占配置；EPScan_time: 1=10 ms、每增加1加5 ms；cantimeout单位为1/20 ms。 */
typedef struct
{
  uint8_t uid[8];
  bool reporting;
  uint16_t reportPeriodCode;
  uint32_t timeoutCode;
} EasyMotorProtocol;

/** @brief 纯解码结果，不含硬件或应用写操作。 */
typedef enum
{
  EASYMOTOR_ACTION_MIT, EASYMOTOR_ACTION_ENABLE, EASYMOTOR_ACTION_STOP,
  EASYMOTOR_ACTION_ZERO, EASYMOTOR_ACTION_WRITE, EASYMOTOR_ACTION_SAVE, EASYMOTOR_ACTION_SET_ID
} EasyMotorActionKind;
/** @brief MIT 为 rad、rad/s、Nm/rad、Nm·s/rad、Nm；参数原始值保持小端位型。 */
typedef struct
{
  EasyMotorActionKind kind;
  float position_rad, velocity_rad_s, kp, kd, torque_Nm;
  uint16_t index;
  uint32_t rawValue;
} EasyMotorAction;

/** @brief 校验地址及保留字节。Type 1 的 ID bit[23:8] 解码为关节侧前馈转矩，单位 Nm；执行条件由中频判断。 */
bool EasyMotorProtocol_DecodeAction(const EasyMotorFrame *request, EasyMotorAction *action);

/** @brief 生成 Type 2；无有效输出时用物理零占位并置未标定bit5，未知电机温度/力矩用零。 */
void EasyMotorProtocol_Feedback(const EasyMotorSnapshot *snapshot, EasyMotorFrame *reply);
/** @brief 生成 Type 21；使用200W的32位故障定义，位置无效置bit9，warning保留0。 */
void EasyMotorProtocol_Fault(const EasyMotorSnapshot *snapshot, EasyMotorFrame *reply);
/**
 * @brief 生成明确的命令拒绝Type21，不将未实现功能伪装成硬件故障。
 * @param[in] request 原请求；警告bit31=拒绝标志、bits23..16=类型、bits15..8=状态。
 * @param[in] status 非零拒绝码；原有Type21解析器可显示完整warning。
 * @param[in] snapshot 真实故障快照，保持原有故障位。
 * @param[out] reply 拒绝帧；参数索引及完整请求ID另由0x7041/42读取。
 */
void EasyMotorProtocol_Reject(const EasyMotorFrame *request, EasyMotorStatus status,
                             const EasyMotorSnapshot *snapshot, EasyMotorFrame *reply);
/** @brief 校验本节点/主机的已知App请求；用于对不能执行的有效请求回复拒绝。 */
bool EasyMotorProtocol_IsAppRequest(const EasyMotorFrame *request);
/**
 * @brief 中频任务解析枚举、只读参数和 Type 24；运动/写参数由 DecodeAction 单独解码。
 * @param[in,out] protocol 通信状态，不含电机命令。
 * @param[in] request 原始 CAN 帧，不含 USB-CAN 的 AT 外壳。
 * @param[in] snapshot 只读状态快照。
 * @param[out] reply 最多一帧响应。
 * @retval true 有响应；false 目标不匹配或命令被拒绝，不改变电机状态。
 */
bool EasyMotorProtocol_Handle(EasyMotorProtocol *protocol, const EasyMotorFrame *request,
                             const EasyMotorSnapshot *snapshot, EasyMotorFrame *reply);
#endif
