/**
 * @file control_service.c
 * @brief 控制 服务实现。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#include "control_service.h"

#include "esp_timer.h"
#include "safety_manager.h"
#include "system_bus.h"

static pillow_control_state_t s_state; /* s_state：状态。 */
static uint32_t s_pending_request_id;  /* s_pending_request_id：待处理 请求 标识。 */

/**
 * @brief 将控制状态恢复为空闲并清空待处理请求编号，建立初始控制上下文。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t control_service_init(void)
{
  s_state = PILLOW_CONTROL_IDLE;
  s_pending_request_id = 0;
  /* TODO: validated target tables, per-user calibration and mode persistence. */
  return ESP_OK;
}

/**
 * @brief 将控制状态直接切换为故障态，阻止继续按正常动作流程推进。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void control_service_set_fault(void)
{
  s_state = PILLOW_CONTROL_FAULT;
}

/**
 * @brief 返回当前控制状态，供业务层判断空闲、等待执行结果或故障阶段。
 * @return 返回 pillow_control_state_t 类型的计算或查询结果，具体取值见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
pillow_control_state_t control_service_get_state(void)
{
  return s_state;
}

/**
 * @brief 记录已分发的非停止动作请求编号，将控制状态切换为等待执行结果。
 * @param[in] request 请求。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void control_service_action_dispatched(const pillow_actuator_request_t *request)
{
  if (!request || request->action == PILLOW_ACTUATOR_STOP)
  {
    return;
  }
  s_pending_request_id = request->request_id;
  s_state = PILLOW_CONTROL_WAIT_RESULT;
}

/**
 * @brief 处理故障、执行结果及 APP 命令事件，关联请求编号并推进控制状态或生成待执行动作。
 * @param[in] event 事件。
 * @param[in] snapshot 快照。
 * @param[in,out] request 请求。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t control_service_handle_event(const pillow_control_event_t *event,
  const pillow_sensor_snapshot_t *snapshot, pillow_actuator_request_t *request)
{
  if (!event || !request)
  {
    return ESP_ERR_INVALID_ARG;
  }
  *request = (pillow_actuator_request_t){ 0 };
  if (event->kind == PILLOW_EVENT_FAULT)
  {
    control_service_set_fault();
    return ESP_ERR_INVALID_STATE;
  }
  if (event->kind == PILLOW_EVENT_ACTUATOR_RESULT)
  {
    const pillow_actuator_result_t *result = &event->data.actuator; /* result：结果。 */
    if (result->request.origin == PILLOW_ORIGIN_AUTO)
    {
      return ESP_ERR_NOT_FINISHED;
    }
    if (s_state != PILLOW_CONTROL_WAIT_RESULT || result->request.request_id != s_pending_request_id)
    {
      return ESP_ERR_INVALID_STATE;
    }
    if (result->kind == PILLOW_RESULT_STARTED)
    {
      return ESP_ERR_NOT_FINISHED;
    }
    if (result->kind == PILLOW_RESULT_COMPLETED)
    {
      s_state = PILLOW_CONTROL_IDLE;
    }
    else if (result->kind == PILLOW_RESULT_FAILED)
    {
      s_state = PILLOW_CONTROL_FAULT;
    }
    else
    {
      s_state = PILLOW_CONTROL_IDLE;
    }
    return ESP_ERR_NOT_FINISHED;
  }
  if (event->kind != PILLOW_EVENT_APP_COMMAND)
  {
    return ESP_ERR_INVALID_ARG;
  }
  const pillow_app_command_t *command = &event->data.command; /* command：命令。 */
  if (command->expires_at_us <= esp_timer_get_time())
  {
    return ESP_ERR_TIMEOUT;
  }
  if (command->kind == PILLOW_COMMAND_SET_MODE)
  {
    if (command->mode != PILLOW_MODE_MANUAL && command->mode != PILLOW_MODE_AUTO)
    {
      return ESP_ERR_INVALID_ARG;
    }
    pillow_control_mode_t previous_mode =
      system_bus_get_control_mode();                            /* previous_mode：上次 模式。 */
    esp_err_t err = system_bus_set_control_mode(command->mode); /* err：错误码。 */
    if (err == ESP_OK && previous_mode != command->mode && s_state != PILLOW_CONTROL_FAULT)
    {
      s_state = PILLOW_CONTROL_IDLE;
      s_pending_request_id = 0;
    }
    return err;
  }
  if (command->kind != PILLOW_COMMAND_ACTUATE)
  {
    return ESP_ERR_INVALID_ARG;
  }
  if (command->request.action == PILLOW_ACTUATOR_STOP)
  {
    *request = command->request;
    return ESP_OK;
  }
  if (system_bus_get_control_mode() != PILLOW_MODE_MANUAL || s_state != PILLOW_CONTROL_IDLE ||
    safety_manager_check_request(&command->request, snapshot) != PILLOW_SAFETY_ALLOW)
  {
    return ESP_ERR_INVALID_STATE;
  }
  *request = command->request;
  return ESP_OK;
}
