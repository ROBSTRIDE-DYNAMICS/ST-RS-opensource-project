/** @file easymotor_can.h
 * @brief C552 FDCAN 接口；ISR 入队，中频提交命令，主循环只发送及恢复外设。
 */
#ifndef EASYMOTOR_CAN_H
#define EASYMOTOR_CAN_H
#include <stdint.h>
#include <stdbool.h>
/** @brief 最近一次命令拒绝原因；Watch只读，不能据Type2回复判断命令已执行。 */
typedef enum
{
  EASYMOTOR_REJECT_NONE = 0, EASYMOTOR_REJECT_PROTOCOL,
  EASYMOTOR_REJECT_STATE, EASYMOTOR_REJECT_FEEDBACK,
  EASYMOTOR_REJECT_PARAMETER, EASYMOTOR_REJECT_RANGE,
  EASYMOTOR_REJECT_STALE, EASYMOTOR_REJECT_READ_ONLY,
  EASYMOTOR_REJECT_UNAVAILABLE, EASYMOTOR_REJECT_FORMAT
} EasyMotorReject;
/** @brief CAN所有权结束原因；停止后必须显式Type3重新使能。 */
typedef enum
{
  EASYMOTOR_STOP_NONE = 0, EASYMOTOR_STOP_HOST, EASYMOTOR_STOP_TIMEOUT,
  EASYMOTOR_STOP_BUS_OFF, EASYMOTOR_STOP_APPLICATION, EASYMOTOR_STOP_RX_OVERFLOW
} EasyMotorStopReason;
/** @brief Watch 只读诊断；txQueued 表示交给硬件，不能当作对端已收到。 */
typedef struct
{
  uint32_t rxFrames, invalidFrames, rxDropped, fifoLost;
  uint32_t txQueued, txErrors, rejected, busOffCount, recoverRequests;
  uint32_t txErrorCounter, rxErrorCounter;
  uint32_t errorLogCount; /**< 累加HAL ECR.CEL快照；每次读取清CEL，饱和时可能少计。 */
  uint32_t errorCodeSamples[8]; /**< LEC 1～6的观察次数，不是精确逐帧错误次数。 */
  uint32_t lastProtocolErrorCycles;
  uint32_t kernelClockHz, nominalBitrate;
  uint16_t clockDivider, nominalPrescaler, nominalSeg1, nominalSeg2, nominalSjw;
  uint16_t samplePointPermille;
  uint32_t nominalSjw_ns;
  uint32_t mediumTicks, mainPolls, rxInterrupts;
  uint32_t enumRequests, enumReplies, enumTxSubmitted;
  uint32_t lastEnumRxCycles, lastEnumTxCycles;
  uint32_t lastRxId, lastTxId;
  uint8_t txPendingMask, txFifoFree;
  uint32_t txDropped, staleFrames, commandsAccepted, commandTimeouts;
  uint32_t parameterReads, parameterReadErrors, parameterWrites, parameterWriteErrors;
  uint32_t rejectionReplies; /**< 命令拒绝Type21入队尝试次数；不代表对端已收到。 */
  uint32_t lastRequestId;
  uint32_t lastRejectedRequestId; /**< 拒绝上下文保持，普通轮询不能覆盖。 */
  uint16_t lastParameter;
  uint16_t lastRejectedParameter;
  uint8_t lastRejectStatus; /**< 线协议拒绝码，EasyMotorStatus。 */
  uint8_t lastReject, stopReason, canOwned;
  uint8_t errorPassive, errorWarning, lastErrorCode;
  uint8_t lastProtocolError; /**< 最后观察到的LEC 1～6；0/7不会覆盖本字段。 */
  uint8_t initError; /**< 0无，1时钟/位时序，2启用接收中断，3启动外设，4滤波器。 */
  uint8_t ready, busOff;
  uint8_t nodeId;
  uint8_t idChangeError; /**< 0成功，1范围，2状态，3滤波器，4配置暂存/回滚失败。 */
  uint32_t idChanges, filterUpdateErrors;
} EasyMotorCanStatus;
extern volatile EasyMotorCanStatus gEasyMotorCan;
/** @brief 外设初始化完成后在 main 调用；启动 CAN，不启动 PWM；失败返回 false。 */
bool EasyMotorCan_Init(void);
/** @brief 读取运行时节点ID，默认127，上电可从Flash恢复。 */
uint8_t EasyMotorCan_GetNodeId(void);
/** @brief IDLE切换ID（0..127），与Type7共用；短临界区更新滤波器及RAM配置，失败保持原地址。
 * 要求已初始化、PWM关闭、无CAN控制权及待完成维护；不写Flash或启动电机。
 * 下个中频周期回复新ID身份，排队的旧地址RX被丢弃，UID保持不变。true表示已生效。 */
bool EasyMotorCan_SetNodeId(uint8_t nodeId);
/** @brief 主循环非阻塞处理；每轮最多发送一帧；不写电机命令，不负责命令超时。 */
void EasyMotorCan_Poll(void);
/**
 * @brief 1 kHz应用任务在UserApp之前调用；每轮最多处理2帧并整组提交命令。
 * @note CAN初始化前为空操作；超时使用DWT而非HAL tick，主循环或TX堵塞不阻止停机。
 *       仅此上下文持有协议状态及CAN运动所有权；ISR绝不修改gUserApp。
 */
void EasyMotorCan_MediumTick(void);
#endif
