/**
 * @file control_service.h
 * @brief 控制 服务接口声明。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#pragma once
#include "pillow_types.h"

/**
 * @brief 将控制状态恢复为空闲并清空待处理请求编号，建立初始控制上下文。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t control_service_init(void);
/* Control-task owned manual state. ESP_OK accepts a command; only ACTUATE
 * commands produce a request. Automatic inference belongs to algirithm_task. */
/**
 * @brief 处理故障、执行结果及 APP 命令事件，关联请求编号并推进控制状态或生成待执行动作。
 * @param[in] event 事件。
 * @param[in] snapshot 快照。
 * @param[in,out] request 请求。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t control_service_handle_event(const pillow_control_event_t *event,
  const pillow_sensor_snapshot_t *snapshot, pillow_actuator_request_t *request);
/**
 * @brief 记录已分发的非停止动作请求编号，将控制状态切换为等待执行结果。
 * @param[in] request 请求。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void control_service_action_dispatched(const pillow_actuator_request_t *request);
/**
 * @brief 将控制状态直接切换为故障态，阻止继续按正常动作流程推进。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void control_service_set_fault(void);
/**
 * @brief 返回当前控制状态，供业务层判断空闲、等待执行结果或故障阶段。
 * @return 返回 pillow_control_state_t 类型的计算或查询结果，具体取值见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
pillow_control_state_t control_service_get_state(void);
