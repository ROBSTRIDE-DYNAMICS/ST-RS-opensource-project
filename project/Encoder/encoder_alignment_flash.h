#ifndef ENCODER_ALIGNMENT_FLASH_H
#define ENCODER_ALIGNMENT_FLASH_H
#include <stdbool.h>
#include <stdint.h>
/** @brief Flash维护状态：0空闲，1排队/写入，2成功，3状态拒绝，4存储失败。 */
extern volatile uint8_t gEncoderAlignmentFlashStatus;
/** @brief 关节置零保存状态，同FOC状态编码；Type6捕获后自动排队保存。 */
extern volatile uint8_t gEncoderJointZeroFlashStatus;
/** @brief 自动或 IAR 保存且读回成功的累计次数，供 CAN 任务发布对齐状态。 */
extern volatile uint32_t gEncoderAlignmentWatchSaveCount;
/** @brief 停机时保存已捕获的关节零位，同时保留FOC记录；主循环异步写入。 */
bool encoder_joint_zero_flash_request(void);
/** @brief 配置中的运行时CAN ID，默认127；仅从Flash读取或由通信层停机暂存。 */
uint8_t encoder_configuration_node_id(void);
/** @brief 通信层停机暂存0..127节点ID；仅更新RAM，须由EasyMotorCan_SetNodeId同步滤波器。 */
bool encoder_configuration_set_node_id(uint8_t nodeId);
/** @brief Type22保存通用配置，允许仅保存ID，不要求FOC或关节零位有效。 */
bool encoder_configuration_flash_request(void);
/** @brief 保存失败环节；0无失败，1主区容量，2解锁，3擦除，4编程模式，5编程，6上锁，7缓存，8读回。 */
typedef struct {
  uint32_t errorStage;
  uint32_t halStatus; /**< 失败HAL原始返回值；容量/读回错误时为0。 */
  uint32_t mainSize;  /**< 两个bank主Flash总大小，byte，不包含扩展区。 */
  uint32_t totalSize; /**< HAL总Flash大小，byte，包含扩展区。 */
  uint32_t address;   /**< 本次写入的Flash地址。 */
} encoder_alignment_flash_diag_t;
extern volatile encoder_alignment_flash_diag_t gEncoderAlignmentFlashDiag;
/** @brief 系统初始化后读取双页记录；无有效记录时保留编译期固定组。 */
void encoder_alignment_flash_init(void);
/** @brief 停机时保存当前FOC偏置和可用的关节零位；缺失项保留旧配置。主循环异步擦写。 */
bool encoder_alignment_flash_request(void);
/** @brief 中频在新 FOC 对齐成功且 PWM 关闭后排队，状态发布到 gUserApp。 */
void encoder_alignment_flash_request_auto(void);
/** @brief 在对齐保存阶段查询本次自动保存是否已通过读回校验。 */
bool encoder_alignment_flash_auto_succeeded(void);
/** @brief 主循环在停机或对齐保存阶段擦写并校验，健康 U600 样本恢复旧记录。 */
void encoder_alignment_flash_poll(void);
/** @brief 保存期间禁止新的启动及维护操作。 */
bool encoder_alignment_flash_busy(void);
/** @brief 返回已校验Flash机械偏置（Q30，一机械圈=1）；无记录返回false。 */
bool encoder_alignment_flash_offset(uint32_t *offset);
/** @brief Restore an AS5047P offset and direction from a U600 record. */
bool encoder_alignment_flash_u600(uint32_t *offset, int8_t *direction);
#endif
