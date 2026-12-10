/**
 * @file encoder_alignment.h
 * @brief MCSDK FOC 对齐覆盖接口及对齐时原始角冻结状态。
 *
 */
#ifndef ENCODER_ALIGNMENT_H
#define ENCODER_ALIGNMENT_H
#include <stdbool.h>
#include <stdint.h>
#include "encoder_calibration_math.h"

/** @brief 对齐阶段，由中频任务维护；失败及中止不发布新偏移。 */
typedef enum
{
  ENCODER_ALIGN_IDLE = 0,
  ENCODER_ALIGN_RAMP = 1,
  ENCODER_ALIGN_SETTLE = 2,
  ENCODER_ALIGN_COMPLETE = 3,
  ENCODER_ALIGN_FAILED = 4,
  ENCODER_ALIGN_ABORTED = 5,
  ENCODER_ALIGN_FIELD_VERIFY = 6,
  ENCODER_ALIGN_FIELD_SWEEP = 7,
  ENCODER_ALIGN_CAL_FWD = 8,
  ENCODER_ALIGN_CAL_BWD = 9
} encoder_alignment_stage_t;

/** @brief LUT 正反扫场电频率，Hz；同时用于时间和跟随门限。 */
#define ENCODER_CAL_SWEEP_HZ 1U

/** @brief 对齐电流线性爬升时间，ms。 */
#define ENCODER_ALIGN_RAMP_MS 500U
/** @brief 电流及角度必须连续稳定的窗口，ms。 */
#define ENCODER_ALIGN_STABLE_MS 200U
/** @brief 扫场前电流连续稳定时间及建立超时，ms。 */
#define ENCODER_ALIGN_CURRENT_STABLE_MS 100U
#define ENCODER_ALIGN_CURRENT_TIMEOUT_MS 1000U
/** @brief 对齐判稳电流每组平均样本数；16次20 kHz采样约0.8 ms，不影响FOC电流环。 */
#define ENCODER_ALIGN_CURRENT_AVERAGE_SAMPLES 16U
#if (ENCODER_ALIGN_CURRENT_AVERAGE_SAMPLES < 1U) || (ENCODER_ALIGN_CURRENT_AVERAGE_SAMPLES > 65535U)
#error Alignment current average sample count must be between 1 and 65535
#endif
/** @brief 强拉扫场的电角度方向，−1 为负向；同时用于 U600 跟随判定。 */
#define ENCODER_ALIGN_SWEEP_DIRECTION (-1)
/** @brief 强拉一电周期扫场时间，ms。 */
#define ENCODER_ALIGN_SWEEP_MS 8000U
/** @brief 扫场后的最短固定角保持时间，ms。 */
#define ENCODER_ALIGN_SETTLE_MS 1500U
/** @brief 从启动算起的最长通电对齐时间，ms。 */
#define ENCODER_ALIGN_TIMEOUT_MS 12000U
/** @brief 满电流时滤波后 Id 相对目标的最大误差，A。 */
#define ENCODER_ALIGN_ID_ERROR_A 0.50f
/** @brief 满电流时滤波后 Iq 允许幅值，A。 */
#define ENCODER_ALIGN_IQ_LIMIT_A 0.50f
/** @brief 稳定窗口内未回绕电角度最大峰峰范围，°。 */
#define ENCODER_ALIGN_ANGLE_RANGE_DEG 2.0f

/**
 * @brief FOC 对齐结束时冻结的 U600 原始角证据，由对齐流程写入；不会随停 PWM 后的转动刷新。
 */
typedef struct
{
  uint32_t completedCount;
  /** @brief 对齐结束所用原始角的 DWT 时间戳，CPU cycle。 */
  uint32_t sampleCycles;
  /** @brief 对齐结束冻结的 U600 原始机械角，count，无 FOC 偏移。 */
  uint16_t rawAngleU16; /* Frozen before PWM release; never contains FOC offset. */
  uint16_t anchorAngleU16; /**< Mechanical count used to calculate the FOC offset. */
  int8_t rotorDirection; /**< Verified sensor sign for the last successful alignment. */
  /** @brief 冻结的 U600 原始机械角，°。 */
  float rawAngle_deg;
  /** @brief 原始机械角乘极对数后模 360 的相位，°，不是校正后的 FOC 电角度。 */
  float rawElectricalPhase_deg; /* raw mechanical angle * pole pairs, modulo 360. */
  /** @brief 本次完成时冻结的强制电角度，°，用于计算候选偏移。 */
  float targetElectricalAngle_deg;
  /** @brief 当前阶段；完成证据在下次成功前保留。 */
  encoder_alignment_stage_t stage;
  /** @brief 0=无错，1=参数/反馈无效，2=总超时，3=电流建立超时，4=扫场反向，5=扫场未跟随。 */
  uint32_t error;
  /** @brief 本次总执行次数及连续稳定次数，以 hEACFrequencyHz 换算时间。 */
  uint32_t elapsedTicks;
  uint32_t stableTicks;
  /** @brief 当前稳定窗口的电角度峰峰范围，°。 */
  float angleRange_deg;
  int32_t sweepDeltaCounts;  /**< 按 U600 转子坐标记录的有符号扫场净位移，机械 count。 */
  uint32_t sweepRangeCounts; /**< 扫场期间的峰峰运动范围，机械 count。 */
  /** @brief 一电周期对应的期望机械 count，及接受的最小净位移。 */
  uint32_t sweepExpectedCounts;
  uint32_t sweepMinimumCounts;
  /** @brief 对齐判稳专用的分组平均Id/Iq，A；首组完成前为0，结束后保留，仅供观察。 */
  float filteredId_A;
  float filteredIq_A;
} encoder_alignment_status_t;

/** @brief RAM标定状态：request=1 请求下次强拉后扫描；其余字段只读。
 * 扫描每方向约一机械圈，完成后停PWM；重启后全部清零。 */
typedef struct {
  uint8_t request, active, valid, error;
  uint16_t forwardCovered, backwardCovered;
  int32_t motionCounts;
  uint32_t elapsedTicks;
} encoder_calibration_status_t;
extern volatile encoder_calibration_status_t gEncoderCalibration;
extern encoder_cal_table_t gEncoderCalibrationTable;

/** @brief 一格正反采样累计快照；角差单位为电角 count。 */
typedef struct {
  int32_t forwardSum, backwardSum;
  uint16_t forwardCount, backwardCount;
} encoder_calibration_bin_t;
/** @brief 快照已完成 LUT 的一格。仅 valid 且非活动时返回 true；不改变采样或控制。 */
bool encoder_calibration_read_bin(uint16_t index, encoder_calibration_bin_t *out);


/** @brief EAC_Exec 写入的对齐结束原始角证据，不是实时角。 */
extern volatile encoder_alignment_status_t gEncoderAlignment;
/**
 * @brief 停机时清除当前FOC对齐，要求下次闭环启动重新强拉；与CAN写0x7033=0共用。
 * 短临界区内撤销RAM偏置、禁止旧Flash/宏重新加载并置FOCAlignment.forceEncoderAlignmentReq；
 * 不启动电机、不改变关节零位、不擦写Flash。新强拉成功后可用Flash保存API持久化。
 * @retval true 请求已接受；false 状态不满足且不修改对齐。
 */
bool encoder_alignment_request_realign(void);
/** @brief 查询当前RAM中FOC对齐有效性，供MCU业务与CAN 0x7033读取共用。 */
bool encoder_alignment_is_valid(void);
/**
 * @brief 对齐时累计一组高频实测电流，供中频判稳读取完整均值。
 *
 * 仅由FOC高频任务在ALIGNMENT且PWM控制有效时调用，不写回原始反馈或给定。
 * 每组完成后发布Id/Iq均值；非活动阶段忽略输入。中频启动时在临界区清除本次历史，
 * EAC_Exec在临界区读取成对均值；尚无新组时不能累计稳定时间。
 *
 * @param[in] id_pu 实测Id，Q30标幺值，基值为电流scale.current。
 * @param[in] iq_pu 实测Iq，Q30标幺值，基值为电流scale.current。
 */
void encoder_alignment_sample_current(int32_t id_pu, int32_t iq_pu);
/* Latch the selected behavior while IDLE, before starting calibration. */
/**
 * @brief 锁存本次 FOC 对齐完成后的停机选择。
 *
 * 在 IDLE、启动对齐前调用；只保存 RAM 开关，不启动对齐，也不直接操作 PWM。
 *
 * @param[in] stopAfterAlignment true 请求对齐后停止；false 允许继续运行。
 */
void encoder_alignment_prepare(bool stopAfterAlignment);
/**
 * @brief 读取已锁存的对齐后停机选择。
 *
 * 由电机控制流程查询并执行停机；本函数只读 RAM，默认选择为 true。
 *
 * @retval true 表示请求对齐后停止；false 表示允许继续运行。
 */
bool encoder_alignment_stop_requested(void);
/** @brief 中频停机时清除对齐电流并标记未完成的尝试中止，不修改冻结证据。 */
void encoder_alignment_abort(void);
#endif
