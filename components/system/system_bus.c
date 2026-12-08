/**
 * @file system_bus.c
 * @brief 系统 总线实现。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#include "system_bus.h"

#include "freertos/queue.h"

typedef struct
{
  pillow_actuator_request_t request; /* request：请求。 */
  uint32_t generation;               /* generation：代次。 */
} queued_action_t;

static QueueHandle_t s_snapshot_queue;    /* s_snapshot_queue：快照 队列。 */
static QueueHandle_t s_event_queue;       /* s_event_queue：事件 队列。 */
static QueueHandle_t s_action_queue;      /* s_action_queue：动作 队列。 */
static QueueHandle_t s_auto_result_queue; /* s_auto_result_queue：自动 结果 队列。 */
static TaskHandle_t s_control_task;       /* s_control_task：控制 任务。 */
static TaskHandle_t s_actuator_task;      /* s_actuator_task：执行器 任务。 */
static TaskHandle_t s_algorithm_task;     /* s_algorithm_task：算法 任务。 */
static portMUX_TYPE s_stop_lock = portMUX_INITIALIZER_UNLOCKED; /* s_stop_lock：停止 锁。 */
static bool s_stop_pending;                                     /* s_stop_pending：停止 待处理。 */
static uint32_t s_generation;                                   /* s_generation：代次。 */
static pillow_control_mode_t s_mode = PILLOW_MODE_MANUAL;       /* s_mode：模式。 */

/**
 * @brief 创建压力快照、控制事件、执行动作及自动结果队列，分配失败时回收已创建资源。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t system_bus_init(void)
{
  if (s_snapshot_queue != NULL)
  {
    return ESP_ERR_INVALID_STATE;
  }
  s_snapshot_queue = xQueueCreate(1, sizeof(pillow_sensor_snapshot_t));
  s_event_queue = xQueueCreate(CONFIG_PILLOW_CONTROL_QUEUE_LENGTH, sizeof(pillow_control_event_t));
  s_action_queue = xQueueCreate(CONFIG_PILLOW_ACTUATOR_QUEUE_LENGTH, sizeof(queued_action_t));
  /* One automatic request at a time: STARTED plus a terminal result. */
  s_auto_result_queue = xQueueCreate(4, sizeof(pillow_actuator_result_t));
  if (!s_snapshot_queue || !s_event_queue || !s_action_queue || !s_auto_result_queue)
  {
    if (s_snapshot_queue)
    {
      vQueueDelete(s_snapshot_queue);
    }
    if (s_event_queue)
    {
      vQueueDelete(s_event_queue);
    }
    if (s_action_queue)
    {
      vQueueDelete(s_action_queue);
    }
    if (s_auto_result_queue)
    {
      vQueueDelete(s_auto_result_queue);
    }
    s_snapshot_queue = s_event_queue = s_action_queue = NULL;
    s_auto_result_queue = NULL;
    return ESP_ERR_NO_MEM;
  }
  return ESP_OK;
}

/**
 * @brief 登记控制、执行器和算法任务句柄，供总线投递消息后定向唤醒。
 * @param[in] control 控制。
 * @param[in] actuator 执行器。
 * @param[in] algorithm 算法。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void system_bus_bind_tasks(TaskHandle_t control, TaskHandle_t actuator, TaskHandle_t algorithm)
{
  s_control_task = control;
  s_actuator_task = actuator;
  s_algorithm_task = algorithm;
}

/**
 * @brief 覆盖发布最新压力快照，并通知算法、执行器和控制任务处理新数据。
 * @param[in] snapshot 快照。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t system_bus_publish_snapshot(const pillow_sensor_snapshot_t *snapshot)
{
  if (!snapshot)
  {
    return ESP_ERR_INVALID_ARG;
  }
  if (!s_snapshot_queue)
  {
    return ESP_ERR_INVALID_STATE;
  }
  if (xQueueOverwrite(s_snapshot_queue, snapshot) != pdPASS)
  {
    return ESP_FAIL;
  }
  if (s_algorithm_task)
  {
    xTaskNotifyGive(s_algorithm_task);
  }
  if (s_actuator_task)
  {
    xTaskNotifyGive(s_actuator_task);
  }
  if (s_control_task)
  {
    xTaskNotifyGive(s_control_task);
  }
  return ESP_OK;
}

/**
 * @brief 非阻塞复制最新压力快照，保留队列中的快照以供其他任务读取。
 * @param[in,out] snapshot 快照。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool system_bus_peek_snapshot(pillow_sensor_snapshot_t *snapshot)
{
  return snapshot && s_snapshot_queue && xQueuePeek(s_snapshot_queue, snapshot, 0) == pdPASS;
}

/**
 * @brief 将控制事件非阻塞入队，成功后通知控制任务，队列满时返回内存不足。
 * @param[in] event 事件。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t system_bus_post_event(const pillow_control_event_t *event)
{
  if (!event)
  {
    return ESP_ERR_INVALID_ARG;
  }
  if (!s_event_queue)
  {
    return ESP_ERR_INVALID_STATE;
  }
  if (xQueueSend(s_event_queue, event, 0) != pdPASS)
  {
    return ESP_ERR_NO_MEM;
  }
  if (s_control_task)
  {
    xTaskNotifyGive(s_control_task);
  }
  return ESP_OK;
}

/**
 * @brief 非阻塞取出一个控制事件，供控制任务消费处理。
 * @param[in,out] event 事件。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool system_bus_take_event(pillow_control_event_t *event)
{
  return event && s_event_queue && xQueueReceive(s_event_queue, event, 0) == pdPASS;
}

/**
 * @brief 校验动作来源及自动控制代次，停止请求走独立通道，其他动作入队并通知执行器任务。
 * @param[in] request 请求。
 * @param[in] automatic automatic。
 * @param[in] generation 代次。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t submit_action(
  const pillow_actuator_request_t *request, bool automatic, uint32_t generation)
{
  if (!request)
  {
    return ESP_ERR_INVALID_ARG;
  }
  if (!s_action_queue)
  {
    return ESP_ERR_INVALID_STATE;
  }
  if (request->origin > PILLOW_ORIGIN_AUTO || (request->origin == PILLOW_ORIGIN_AUTO) != automatic)
  {
    return ESP_ERR_INVALID_ARG;
  }
  if (request->action == PILLOW_ACTUATOR_STOP)
  {
    system_bus_request_stop();
    return ESP_OK;
  }
  queued_action_t item = { .request = *request }; /* item：条目。 */
  portENTER_CRITICAL(&s_stop_lock);
  bool pending = s_stop_pending ||
    (automatic ? (s_mode != PILLOW_MODE_AUTO || generation != s_generation) :
                s_mode != PILLOW_MODE_MANUAL); /* pending：待处理。 */
  item.generation = s_generation;
  portEXIT_CRITICAL(&s_stop_lock);
  if (pending)
  {
    return ESP_ERR_INVALID_STATE;
  }
  if (xQueueSend(s_action_queue, &item, 0) != pdPASS)
  {
    return ESP_ERR_NO_MEM;
  }
  if (s_actuator_task)
  {
    xTaskNotifyGive(s_actuator_task);
  }
  return ESP_OK;
}

/**
 * @brief 按手动来源提交动作请求，通过统一入口检查当前模式和停止状态。
 * @param[in] request 请求。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t system_bus_submit_action(const pillow_actuator_request_t *request)
{
  return submit_action(request, false, 0);
}

/**
 * @brief 携带算法代次提交自动动作，通过统一入口拒绝模式不符或已失效的请求。
 * @param[in] request 请求。
 * @param[in] generation 代次。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t system_bus_submit_auto_action(
  const pillow_actuator_request_t *request, uint32_t generation)
{
  return submit_action(request, true, generation);
}

/**
 * @brief 在停止锁保护下读取当前手动或自动控制模式。
 * @return 返回 pillow_control_mode_t 类型的计算或查询结果，具体取值见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
pillow_control_mode_t system_bus_get_control_mode(void)
{
  portENTER_CRITICAL(&s_stop_lock);
  pillow_control_mode_t mode = s_mode; /* mode：模式。 */
  portEXIT_CRITICAL(&s_stop_lock);
  return mode;
}

/**
 * @brief 校验并切换控制模式，模式变化时递增代次、请求停止并唤醒执行器与算法任务。
 * @param[in] mode 模式。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t system_bus_set_control_mode(pillow_control_mode_t mode)
{
  if (mode != PILLOW_MODE_MANUAL && mode != PILLOW_MODE_AUTO)
  {
    return ESP_ERR_INVALID_ARG;
  }
  if (!s_action_queue)
  {
    return ESP_ERR_INVALID_STATE;
  }
#if !CONFIG_PILLOW_AUTO_CONTROL_ENABLED
  if (mode == PILLOW_MODE_AUTO)
  {
    return ESP_ERR_NOT_SUPPORTED;
  }
#endif
  portENTER_CRITICAL(&s_stop_lock);
  if (mode != s_mode)
  {
    s_mode = mode;
    ++s_generation;
    s_stop_pending = true;
  }
  portEXIT_CRITICAL(&s_stop_lock);
  if (s_actuator_task)
  {
    xTaskNotifyGive(s_actuator_task);
  }
  if (s_algorithm_task)
  {
    xTaskNotifyGive(s_algorithm_task);
  }
  return ESP_OK;
}

/**
 * @brief 读取当前控制代次，并判断自动模式是否处于无待处理停止请求的可提交状态。
 * @param[in,out] generation 代次。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool system_bus_get_auto_generation(uint32_t *generation)
{
  if (!generation)
  {
    return false;
  }
  portENTER_CRITICAL(&s_stop_lock);
  bool allowed = s_mode == PILLOW_MODE_AUTO && !s_stop_pending; /* allowed：允许标志。 */
  *generation = s_generation;
  portEXIT_CRITICAL(&s_stop_lock);
  return allowed;
}

/**
 * @brief 校验结果属于自动请求，将执行结果入队并通知算法任务。
 * @param[in] result 结果。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t system_bus_post_auto_result(const pillow_actuator_result_t *result)
{
  if (!result || result->request.origin != PILLOW_ORIGIN_AUTO)
  {
    return ESP_ERR_INVALID_ARG;
  }
  if (!s_auto_result_queue)
  {
    return ESP_ERR_INVALID_STATE;
  }
  if (xQueueSend(s_auto_result_queue, result, 0) != pdPASS)
  {
    return ESP_ERR_NO_MEM;
  }
  if (s_algorithm_task)
  {
    xTaskNotifyGive(s_algorithm_task);
  }
  return ESP_OK;
}

/**
 * @brief 非阻塞取出自动动作执行结果，供算法任务关联处理。
 * @param[in,out] result 结果。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool system_bus_take_auto_result(pillow_actuator_result_t *result)
{
  return result && s_auto_result_queue && xQueueReceive(s_auto_result_queue, result, 0) == pdPASS;
}

/**
 * @brief 从动作队列取出请求及其控制代次，供执行器所有者检查有效性后执行。
 * @param[in,out] request 请求。
 * @param[in,out] generation 代次。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool system_bus_take_action(pillow_actuator_request_t *request, uint32_t *generation)
{
  queued_action_t item; /* item：条目。 */
  if (!request || !generation || !s_action_queue ||
    xQueueReceive(s_action_queue, &item, 0) != pdPASS)
  {
    return false;
  }
  *request = item.request;
  *generation = item.generation;
  return true;
}

/**
 * @brief 检查动作代次是否仍匹配当前控制代次，且不存在待处理停止请求。
 * @param[in] generation 代次。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool system_bus_action_is_current(uint32_t generation)
{
  portENTER_CRITICAL(&s_stop_lock);
  bool current = !s_stop_pending && generation == s_generation; /* current：当前。 */
  portEXIT_CRITICAL(&s_stop_lock);
  return current;
}

/**
 * @brief 递增动作代次并切回手动模式，锁存停止请求并通知执行器、控制和算法任务。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void system_bus_request_stop(void)
{
  portENTER_CRITICAL(&s_stop_lock);
  ++s_generation;              /* Invalidate queued actions even if the queue is full. */
  s_mode = PILLOW_MODE_MANUAL; /* Next inference must not undo STOP. */
  s_stop_pending = true;
  portEXIT_CRITICAL(&s_stop_lock);
  if (s_actuator_task)
  {
    xTaskNotifyGive(s_actuator_task);
  }
  if (s_control_task)
  {
    xTaskNotifyGive(s_control_task);
  }
  if (s_algorithm_task)
  {
    xTaskNotifyGive(s_algorithm_task);
  }
}

/**
 * @brief 原子读取并清除待处理停止标志，供执行器所有者消费停止请求。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool system_bus_take_stop(void)
{
  portENTER_CRITICAL(&s_stop_lock);
  bool pending = s_stop_pending; /* pending：待处理。 */
  s_stop_pending = false;
  portEXIT_CRITICAL(&s_stop_lock);
  return pending;
}
