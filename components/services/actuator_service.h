/**
 * @file actuator_service.h
 * @brief 执行器 服务接口声明。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#pragma once
#include "pillow_types.h"

/**
 * @brief 清空执行器状态并尝试初始化和停止硬件后端；当前后端未实现，保持驱动未就绪。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t actuator_service_init(void);
/* begin/poll/force_safe run only in actuator_task after startup.
 * They do not wait for action completion; I2C transactions use bounded waits. */
/* begin/poll require a fresh pressure snapshot; NULL is treated as unavailable.
 * Target crossing completes an action; runtime/deadline expiry is a failure. */
/**
 * @brief 校验动作、期限和新鲜压力，已达目标则直接完成，否则尝试启动后端并登记活动请求。
 * @param[in] request 请求。
 * @param[in] snapshot 快照。
 * @param[in,out] result 结果。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t actuator_service_begin(const pillow_actuator_request_t *request,
  const pillow_sensor_snapshot_t *snapshot, pillow_actuator_result_t *result);
/**
 * @brief 轮询活动执行器的反馈、数据新鲜度和期限，达标或异常时停止输出并生成最终结果。
 * @param[in] snapshot 快照。
 * @param[in,out] result 结果。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool actuator_service_poll(
  const pillow_sensor_snapshot_t *snapshot, pillow_actuator_result_t *result);
/**
 * @brief 尝试停止执行器后端，清除活动标志并刷新反馈，为调用方生成中止或失败结果。
 * @param[in,out] result 结果。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t actuator_service_force_safe(pillow_actuator_result_t *result);
/**
 * @brief 在临界区内复制执行器当前请求、活动标志及反馈状态。
 * @param[in,out] status 状态。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void actuator_service_get_status(pillow_actuator_status_t *status);
