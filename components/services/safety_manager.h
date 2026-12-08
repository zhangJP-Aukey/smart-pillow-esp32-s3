/**
 * @file safety_manager.h
 * @brief 安全管理 管理器接口声明。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#pragma once
#include "pillow_types.h"

/**
 * @brief 锁存安全管理未就绪故障，并返回不支持，防止把尚未完成的保护链视为可用。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t safety_manager_init(void);
/**
 * @brief 允许停止请求，校验其他动作的故障状态、参数和数据；当前对非停止动作统一拒绝。
 * @param[in] request 请求。
 * @param[in] snapshot 快照。
 * @return 返回 pillow_safety_decision_t 类型的计算或查询结果，具体取值见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
pillow_safety_decision_t safety_manager_check_request(
  const pillow_actuator_request_t *request, const pillow_sensor_snapshot_t *snapshot);
/**
 * @brief 检查活动请求的压力数据及执行期限，发现超龄或超时后生成对应安全故障记录。
 * @param[in] snapshot 快照。
 * @param[in] status 状态。
 * @param[in,out] fault 故障。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool safety_manager_periodic(const pillow_sensor_snapshot_t *snapshot,
  const pillow_actuator_status_t *status, pillow_fault_t *fault);
/**
 * @brief 在临界区内保存非零安全故障、分区和时间戳，并返回故障内容是否变化。
 * @param[in] code 代码。
 * @param[in] zone 分区。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool safety_manager_latch_fault(pillow_error_code_t code, uint8_t zone);
/**
 * @brief 读取安全故障快照，判断是否存在非正常错误码。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool safety_manager_is_faulted(void);
/**
 * @brief 在临界区内复制当前锁存的安全故障，避免读取并发更新中的记录。
 * @param[in,out] fault 故障。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void safety_manager_get_fault(pillow_fault_t *fault);
/**
 * @brief 保留安全故障清除入口；当前为未实现的占位接口，返回 ESP_ERR_NOT_SUPPORTED，不操作硬件。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t safety_manager_clear_fault(void);
/**
 * @brief 检查目标分区有效位、质量及采样和快照时间戳，确认压力数据未超龄。
 * @param[in] snapshot 快照。
 * @param[in] zone 分区。
 * @param[in] now_us 当前时间 微秒。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool safety_manager_snapshot_is_fresh(
  const pillow_sensor_snapshot_t *snapshot, uint8_t zone, int64_t now_us);
