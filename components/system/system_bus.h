/**
 * @file system_bus.h
 * @brief 系统 总线接口声明。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "pillow_types.h"

/* All APIs are task-context only. Initialize/bind before releasing task startup. */
/**
 * @brief 创建压力快照、控制事件、执行动作及自动结果队列，分配失败时回收已创建资源。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t system_bus_init(void);
/**
 * @brief 登记控制、执行器和算法任务句柄，供总线投递消息后定向唤醒。
 * @param[in] control 控制。
 * @param[in] actuator 执行器。
 * @param[in] algorithm 算法。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void system_bus_bind_tasks(TaskHandle_t control, TaskHandle_t actuator, TaskHandle_t algorithm);
/**
 * @brief 覆盖发布最新压力快照，并通知算法、执行器和控制任务处理新数据。
 * @param[in] snapshot 快照。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t system_bus_publish_snapshot(const pillow_sensor_snapshot_t *snapshot);
/**
 * @brief 非阻塞复制最新压力快照，保留队列中的快照以供其他任务读取。
 * @param[in,out] snapshot 快照。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool system_bus_peek_snapshot(pillow_sensor_snapshot_t *snapshot);
/**
 * @brief 将控制事件非阻塞入队，成功后通知控制任务，队列满时返回内存不足。
 * @param[in] event 事件。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t system_bus_post_event(const pillow_control_event_t *event);
/**
 * @brief 非阻塞取出一个控制事件，供控制任务消费处理。
 * @param[in,out] event 事件。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool system_bus_take_event(pillow_control_event_t *event);
/**
 * @brief 按手动来源提交动作请求，通过统一入口检查当前模式和停止状态。
 * @param[in] request 请求。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t system_bus_submit_action(const pillow_actuator_request_t *request);
/* Mode changes request STOP and invalidate queued work. Explicit STOP returns
 * to manual mode. Capture generation before inference to reject late work. */
/**
 * @brief 在停止锁保护下读取当前手动或自动控制模式。
 * @return 返回 pillow_control_mode_t 类型的计算或查询结果，具体取值见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
pillow_control_mode_t system_bus_get_control_mode(void);
/**
 * @brief 校验并切换控制模式，模式变化时递增代次、请求停止并唤醒执行器与算法任务。
 * @param[in] mode 模式。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t system_bus_set_control_mode(pillow_control_mode_t mode);
/**
 * @brief 读取当前控制代次，并判断自动模式是否处于无待处理停止请求的可提交状态。
 * @param[in,out] generation 代次。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool system_bus_get_auto_generation(uint32_t *generation);
/**
 * @brief 携带算法代次提交自动动作，通过统一入口拒绝模式不符或已失效的请求。
 * @param[in] request 请求。
 * @param[in] generation 代次。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t system_bus_submit_auto_action(
  const pillow_actuator_request_t *request, uint32_t generation);
/**
 * @brief 校验结果属于自动请求，将执行结果入队并通知算法任务。
 * @param[in] result 结果。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t system_bus_post_auto_result(const pillow_actuator_result_t *result);
/**
 * @brief 非阻塞取出自动动作执行结果，供算法任务关联处理。
 * @param[in,out] result 结果。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool system_bus_take_auto_result(pillow_actuator_result_t *result);
/**
 * @brief 从动作队列取出请求及其控制代次，供执行器所有者检查有效性后执行。
 * @param[in,out] request 请求。
 * @param[in,out] generation 代次。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool system_bus_take_action(pillow_actuator_request_t *request, uint32_t *generation);
/**
 * @brief 检查动作代次是否仍匹配当前控制代次，且不存在待处理停止请求。
 * @param[in] generation 代次。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool system_bus_action_is_current(uint32_t generation);
/**
 * @brief 递增动作代次并切回手动模式，锁存停止请求并通知执行器、控制和算法任务。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void system_bus_request_stop(void);
/**
 * @brief 原子读取并清除待处理停止标志，供执行器所有者消费停止请求。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool system_bus_take_stop(void);
