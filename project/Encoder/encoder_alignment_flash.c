#include "encoder_alignment_flash.h"
#include "encoder_alignment.h"
#include "encoder_feedback.h"
#include "encoder_output.h"
#include "encoder_config.h"
#include "mc_config.h"
#include "../plugins/user_app_threeloop.h"
#include "mx_flash.h"
#include "mx_icache.h"
#include "stm32c5xx_hal_flash_itf.h"
#include <string.h>

/** @brief 512 KiB器件末尾两个8 KiB页，链接文件必须同步保留。 */
#define ALIGN_FLASH_BASE 0x0807C000UL
#define ALIGN_FLASH_PAGE 0x2000UL
#define ALIGN_FLASH_MAGIC 0x414C474EUL
/** @brief v4 retains the 64-byte layout and identifies U600 alignment records. */
#define RECORD_FOC_VALID 1U
#define RECORD_ZERO_VALID 2U
#define RECORD_ID_VALID 4U
typedef struct {
  uint32_t magic, version, sequence, offset, poles, direction, flags, zeroRaw, ratio;
  uint32_t nodeId, reserved[5], crc;
} AlignmentRecord;
static AlignmentRecord saved;
static AlignmentRecord pendingRecord;
static uint32_t activePage;
static bool savedValid, restorePending, zeroRestorePending;
static bool pendingZeroCaptured;
static volatile uint8_t configurationNodeId = 0x7FU;
static bool pendingRequiresFoc;
static volatile bool pendingAuto;
volatile uint8_t gEncoderAlignmentFlashStatus;
volatile uint8_t gEncoderJointZeroFlashStatus;
volatile uint32_t gEncoderAlignmentWatchSaveCount;
volatile encoder_alignment_flash_diag_t gEncoderAlignmentFlashDiag;

typedef enum {
  STORAGE_FOC,
  STORAGE_JOINT_ZERO,
  STORAGE_CONFIGURATION,
  STORAGE_WATCH_FOC,
  STORAGE_AUTO_FOC
} AlignmentStorageRequest;

/** @brief 只检查主Flash；GetSizeByte包含扩展区，不能与512 KiB主区容量直接比较。 */
static bool StorageGeometry(void)
{
  hal_flash_handle_t *h = mx_flash_gethandle();
  gEncoderAlignmentFlashDiag.totalSize = HAL_FLASH_GetSizeByte(h);
  gEncoderAlignmentFlashDiag.mainSize =
    HAL_FLASH_GetUserFlashSizeByte(h, HAL_FLASH_BANK_1) +
    HAL_FLASH_GetUserFlashSizeByte(h, HAL_FLASH_BANK_2);
  return gEncoderAlignmentFlashDiag.mainSize == 0x80000UL;
}
/** @brief 保留第一个HAL失败，收尾上锁/缓存操作不覆盖原始失败位置。 */
static bool StorageResult(uint32_t stage, hal_status_t result)
{
  if (result == HAL_OK) return true;
  if (gEncoderAlignmentFlashDiag.errorStage == 0U) {
    gEncoderAlignmentFlashDiag.errorStage = stage;
    gEncoderAlignmentFlashDiag.halStatus = (uint32_t)result;
  }
  return false;
}

/** @brief 软件CRC32，按word的小端字节处理，不依赖硬件CRC外设。 */
static uint32_t BytesCrc(const void *data, uint32_t size)
{
  uint32_t crc = 0xFFFFFFFFUL;
  const uint8_t *p = (const uint8_t *)data;
  for (uint32_t i = 0; i < size; ++i) {
    crc ^= p[i];
    for (uint32_t b = 0; b < 8U; ++b)
      crc = (crc >> 1) ^ ((0U - (crc & 1U)) & 0xEDB88320UL);
  }
  return ~crc;
}
static uint32_t RecordCrc(const AlignmentRecord *r) { return BytesCrc(r, sizeof(*r) - 4U); }
/** @brief 校验版本、极对数、方向、Q30范围及完整性。 */
static bool RecordValid(const AlignmentRecord *r)
{
  bool reservedValid = true;
  for (uint32_t i = 0; i < 5U; ++i) if (r->reserved[i] != 0U) reservedValid = false;
  const bool directionValid = (r->flags & RECORD_FOC_VALID) ?
      (r->direction == 1U || r->direction == UINT32_MAX) : (r->direction == 0U);
  return r->magic == ALIGN_FLASH_MAGIC && r->version == 4U && directionValid &&
    r->offset < 0x40000000UL && r->poles == ENCODER_M1.bElToMecRatio &&
    (r->flags & RECORD_ID_VALID) != 0U && (r->flags & ~7U) == 0U &&
    r->nodeId <= 0x7FU && r->zeroRaw <= 65535U &&
    r->ratio == ENCODER_MOTOR_OUTPUT_RATIO && reservedValid && r->crc == RecordCrc(r);
}
/* Import only the node ID from a valid older configuration. */
static bool ReadRecord(uint32_t address, AlignmentRecord *out)
{
  memcpy(out, (const void *)address, sizeof(*out));
  if (out->version == 3U && out->magic == ALIGN_FLASH_MAGIC &&
      (out->flags & RECORD_ID_VALID) != 0U && out->nodeId <= 0x7FU &&
      out->crc == RecordCrc(out))
  {
    const uint32_t sequence = out->sequence;
    const uint32_t nodeId = out->nodeId;
    *out = (AlignmentRecord){ .magic = ALIGN_FLASH_MAGIC, .version = 4U,
        .sequence = sequence, .poles = ENCODER_M1.bElToMecRatio,
        .flags = RECORD_ID_VALID, .ratio = ENCODER_MOTOR_OUTPUT_RATIO, .nodeId = nodeId };
    out->crc = RecordCrc(out);
  }
  return RecordValid(out);
}

static bool StorageIdle(void)
{
  return gUserApp[0].EnableRun == 0U && gUserApp[0].state == APP_STATE_IDLE &&
    MCI_GetSTMState(&Mci[0]) == IDLE && !PWMC_IsPwmEnabled(Mci[0].pPWM);
}
/** @brief 新对齐已完成，SDK 在专用阶段保持 PWM 关闭，允许主循环立即写入。 */
static bool StorageAlignmentPaused(void)
{
  return MCI_GetSTMState(&Mci[0]) == ALIGNMENT_SAVE &&
    !PWMC_IsPwmEnabled(Mci[0].pPWM);
}
bool encoder_alignment_flash_busy(void) {
  return gEncoderAlignmentFlashStatus == 1U || gEncoderJointZeroFlashStatus == 1U ||
    gUserApp[0].FOCAlignment.saveAlignmentStatus == 1U;
}
uint8_t encoder_configuration_node_id(void) { return configurationNodeId; }
bool encoder_configuration_set_node_id(uint8_t nodeId)
{
  if (nodeId > 0x7FU || encoder_alignment_flash_busy() || !StorageIdle()) return false;
  configurationNodeId = nodeId;
  return true;
}
bool encoder_alignment_is_valid(void) { return EncAlignCtrl_M1.EncAligned; }
bool encoder_alignment_request_realign(void)
{
  const uint32_t key = __get_PRIMASK();
  __disable_irq();
  if (encoder_alignment_flash_busy() || !StorageIdle()) {
    __set_PRIMASK(key); return false;
  }
  /* 取消上电待恢复任务；否则主循环会在下一个健康样本到达后恢复旧Flash。 */
  restorePending = false;
  R00_RotorClearAlignment();
  encoder_alignment_abort();
  gEncoderAlignment.stage = ENCODER_ALIGN_IDLE;
  gEncoderAlignment.error = 0U;
  gUserApp[0].FOCAlignment.forceEncoderAlignmentReq = 1U;
  __set_PRIMASK(key);
  return true;
}
bool encoder_alignment_flash_offset(uint32_t *offset)
{
  if (!savedValid || !RecordValid(&saved) || !(saved.flags & RECORD_FOC_VALID)) return false;
  *offset = saved.offset;
  return true;
}
bool encoder_alignment_flash_u600(uint32_t *offset, int8_t *direction)
{
  if (!encoder_alignment_flash_offset(offset)) return false;
  *direction = saved.direction == 1U ? 1 : -1;
  return true;
}
void encoder_alignment_flash_init(void)
{
  AlignmentRecord a, b;
  savedValid = false; restorePending = zeroRestorePending = false;
  configurationNodeId = 0x7FU;
  gEncoderAlignmentFlashStatus = gEncoderJointZeroFlashStatus = 0U;
  gUserApp[0].FOCAlignment.saveAlignmentReq = gUserApp[0].FOCAlignment.saveAlignmentStatus = 0U;
  pendingAuto = false;
  gEncoderAlignmentWatchSaveCount = 0U;
  memset((void *)&gEncoderAlignmentFlashDiag, 0, sizeof(gEncoderAlignmentFlashDiag));
  if (!StorageGeometry()) { gEncoderAlignmentFlashDiag.errorStage = 1U; return; }
  bool av = ReadRecord(ALIGN_FLASH_BASE, &a);
  bool bv = ReadRecord(ALIGN_FLASH_BASE + ALIGN_FLASH_PAGE, &b);
  if (!av && !bv) return;
  activePage = bv && (!av || (int32_t)(b.sequence - a.sequence) > 0) ? 1U : 0U;
  saved = activePage ? b : a;
  savedValid = true;
  configurationNodeId = (uint8_t)saved.nodeId;
  restorePending = (saved.flags & RECORD_FOC_VALID) != 0U;
  zeroRestorePending = (saved.flags & RECORD_ZERO_VALID) != 0U;
}
/** @brief 在短临界区锁存停机配置，检查请求所需的FOC偏置或关节零位。 */
static bool StorageRequest(AlignmentStorageRequest kind)
{
  const bool autoSave = kind == STORAGE_AUTO_FOC;
  const bool requiresFoc = kind == STORAGE_FOC || kind == STORAGE_WATCH_FOC || autoSave;
  const uint32_t key = __get_PRIMASK();
  __disable_irq();
  encoder_motor_position_status_t position;
  uint16_t zeroRaw = 0U;
  bool zeroValid = encoder_motor_position_get(SystemCoreClock, &position) &&
      position.zeroValid && position.positionContinuous && encoder_motor_position_zero_raw(&zeroRaw);
  if (encoder_alignment_flash_busy() || !(autoSave ? StorageAlignmentPaused() : StorageIdle()) ||
      ENCODER_M1.bElToMecRatio == 0U ||
      (kind == STORAGE_JOINT_ZERO && !zeroValid) || (requiresFoc && !EncAlignCtrl_M1.EncAligned)) {
    __set_PRIMASK(key); return false;
  }
  memset(&pendingRecord, 0, sizeof(pendingRecord));
  if (savedValid) pendingRecord = saved;
  pendingRecord.magic = ALIGN_FLASH_MAGIC;
  pendingRecord.version = 4U;
  pendingRecord.nodeId = configurationNodeId;
  pendingRecord.flags |= RECORD_ID_VALID;
  pendingRecord.poles = ENCODER_M1.bElToMecRatio;
  pendingRecord.ratio = ENCODER_MOTOR_OUTPUT_RATIO;
  if (EncAlignCtrl_M1.EncAligned) {
    pendingRecord.direction = (uint32_t)(int32_t)R00_RotorDirection();
    pendingRecord.offset = R00_RotorMechanicalOffsetQ30();
    pendingRecord.flags |= RECORD_FOC_VALID;
  }
  if (zeroValid) { pendingRecord.zeroRaw = zeroRaw; pendingRecord.flags |= RECORD_ZERO_VALID; }
  pendingZeroCaptured = zeroValid;
  gEncoderAlignmentFlashDiag.errorStage = 0U;
  gEncoderAlignmentFlashDiag.halStatus = 0U;
  gEncoderAlignmentFlashDiag.address = 0U;
  pendingRequiresFoc = requiresFoc;
  pendingAuto = autoSave;
  if (kind == STORAGE_WATCH_FOC || autoSave) gUserApp[0].FOCAlignment.saveAlignmentStatus = 1U;
  else if (kind == STORAGE_JOINT_ZERO) gEncoderJointZeroFlashStatus = 1U;
  else gEncoderAlignmentFlashStatus = 1U;
  __set_PRIMASK(key);
  return true;
}
bool encoder_alignment_flash_request(void) { return StorageRequest(STORAGE_FOC); }
bool encoder_joint_zero_flash_request(void) { return StorageRequest(STORAGE_JOINT_ZERO); }
bool encoder_configuration_flash_request(void) { return StorageRequest(STORAGE_CONFIGURATION); }
void encoder_alignment_flash_request_auto(void)
{
  if (pendingAuto && gUserApp[0].FOCAlignment.saveAlignmentStatus == 1U) return;
  if (!StorageRequest(STORAGE_AUTO_FOC)) gUserApp[0].FOCAlignment.saveAlignmentStatus = 3U;
}
bool encoder_alignment_flash_auto_succeeded(void)
{
  return pendingAuto && gUserApp[0].FOCAlignment.saveAlignmentStatus == 2U;
}
void encoder_alignment_flash_poll(void)
{
  if (gUserApp[0].FOCAlignment.saveAlignmentReq != 0U) {
    const uint32_t key = __get_PRIMASK();
    __disable_irq();
    const uint8_t request = gUserApp[0].FOCAlignment.saveAlignmentReq;
    gUserApp[0].FOCAlignment.saveAlignmentReq = 0U;
    /* 自动保存已覆盖本次偏移，避免 Watch 的并发请求覆盖正在发布的结果。 */
    if (MCI_GetSTMState(&Mci[0]) != ALIGNMENT_SAVE && gUserApp[0].FOCAlignment.saveAlignmentStatus != 1U &&
        (request != 1U || !StorageRequest(STORAGE_WATCH_FOC))) {
      gUserApp[0].FOCAlignment.saveAlignmentStatus = 3U;
    }
    __set_PRIMASK(key);
  }
  if (!encoder_alignment_flash_busy()) {
    if (!restorePending && !zeroRestorePending) return;
    const uint32_t key = __get_PRIMASK();
    __disable_irq();
    if (zeroRestorePending && StorageIdle() && R00_RotorReady()) {
      encoder_motor_position_restore_zero((uint16_t)saved.zeroRaw);
      zeroRestorePending = false;
    }
    if (EncAlignCtrl_M1.EncAligned) restorePending = false;
    if (restorePending && StorageIdle() && R00_RotorReady()) {
      if (R00_RotorRestoreAlignment()) restorePending = false;
    }
    __set_PRIMASK(key);
    return;
  }
  const bool userAppSave = gUserApp[0].FOCAlignment.saveAlignmentStatus == 1U;
  volatile uint8_t *status = &gEncoderAlignmentFlashStatus;
  if (userAppSave) status = &gUserApp[0].FOCAlignment.saveAlignmentStatus;
  else if (gEncoderJointZeroFlashStatus == 1U) status = &gEncoderJointZeroFlashStatus;
  if (!(pendingAuto ? StorageAlignmentPaused() : StorageIdle()) ||
      (pendingRequiresFoc && !EncAlignCtrl_M1.EncAligned)) {
    *status = 3U; return;
  }
  if (!StorageGeometry()) {
    gEncoderAlignmentFlashDiag.errorStage = 1U;
    *status = 4U; return;
  }
  AlignmentRecord next = pendingRecord;
  next.sequence = savedValid ? saved.sequence + 1U : 1U;
  next.crc = RecordCrc(&next);
  uint32_t page = savedValid ? activePage ^ 1U : 0U;
  uint32_t address = ALIGN_FLASH_BASE + page * ALIGN_FLASH_PAGE;
  gEncoderAlignmentFlashDiag.address = address;
  hal_flash_handle_t *h = mx_flash_gethandle();
  bool ok = StorageResult(2U, HAL_FLASH_ITF_Unlock(HAL_FLASH));
  if (ok) ok = StorageResult(3U, HAL_FLASH_EraseByAddr(h, address, ALIGN_FLASH_PAGE, 1000U));
  if (ok) ok = StorageResult(4U, HAL_FLASH_SetProgrammingMode(h, HAL_FLASH_PROGRAM_QUADWORD));
  if (ok) ok = StorageResult(5U, HAL_FLASH_ProgramByAddr(h, address, (const uint32_t *)&next, sizeof(next), 1000U));
  if (!StorageResult(6U, HAL_FLASH_ITF_Lock(HAL_FLASH))) ok = false;
  if (!StorageResult(7U, HAL_ICACHE_Invalidate(mx_icache_gethandle()))) ok = false;
  AlignmentRecord verify;
  memcpy(&verify, (const void *)address, sizeof(verify));
  if (ok && (!RecordValid(&verify) || memcmp(&verify, &next, sizeof(next)) != 0)) {
    ok = false; gEncoderAlignmentFlashDiag.errorStage = 8U;
  }
  if (ok) {
    saved = next; savedValid = true; activePage = page; restorePending = false;
    if (pendingZeroCaptured) {
      zeroRestorePending = false;
      gEncoderJointZeroFlashStatus = 2U;
    }
  }
  *status = ok ? 2U : 4U;
  if (userAppSave && ok) gEncoderAlignmentWatchSaveCount++;
}
