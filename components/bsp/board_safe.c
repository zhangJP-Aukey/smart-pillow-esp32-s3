/**
 * @file board_safe.c
 * @brief 板级 安全实现。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#include "board_init.h"
#include "esp_log.h"

/* The fixed board-level veto is removed for startup-fill validation.
 * Drivers still require board/electrical qualification and valid parameters
 * before allocating real power peripherals. This is not hardware cutoff.
 * Boot ROM/reset electrical behavior requires hardware default cutoff. */
/**
 * @brief 记录固定板级功率否决已移除的提示；保留驱动资格检查，不执行真实硬件断能。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t board_safe_init(void)
{
  ESP_LOGW("board_safe", "Fixed board power veto removed; driver qualification checks remain");
  return ESP_OK;
}

/**
 * @brief 返回板级固定禁能开关状态；当前实现返回 false，实际输出仍受驱动资格检查约束。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool board_power_inhibited(void)
{
  return false;
}

/**
 * @brief 返回物理安全状态的确认结果；当前固定返回 false，不声称硬件已安全关断。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool board_physical_safe_confirmed(void)
{
  return false;
}
