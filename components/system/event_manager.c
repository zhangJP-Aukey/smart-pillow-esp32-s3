/**
 * @file event_manager.c
 * @brief 事件 管理器实现。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#include "event_manager.h"
#include "freertos/queue.h"
static EventGroupHandle_t s_events;                        /* s_events：事件集合。 */
static QueueHandle_t s_queue;                              /* s_queue：队列。 */
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED; /* s_lock：锁。 */
static uint32_t s_dropped;                                 /* s_dropped：丢弃数量。 */

/**
 * @brief 创建系统事件队列和启动事件组，供跨任务通信及统一启动同步使用。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t event_manager_init(void)
{
  if (s_events || s_queue)
  {
    return ESP_ERR_INVALID_STATE;
  }
  s_events = xEventGroupCreate();
  s_queue = xQueueCreate(16, sizeof(pillow_system_event_t));
  if (!s_events || !s_queue)
  {
    if (s_events)
    {
      vEventGroupDelete(s_events);
    }
    if (s_queue)
    {
      vQueueDelete(s_queue);
    }
    s_events = NULL;
    s_queue = NULL;
    return ESP_ERR_NO_MEM;
  }
  return ESP_OK;
}

/**
 * @brief 阻塞等待启动屏障释放，保证任务在系统初始化完成后才进入工作循环。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void event_manager_wait_start(void)
{
  (void)xEventGroupWaitBits(s_events, PILLOW_START_READY, pdFALSE, pdTRUE, portMAX_DELAY);
}

/**
 * @brief 设置启动事件位，唤醒所有等待系统初始化完成的任务。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void event_manager_release_start(void)
{
  xEventGroupSetBits(s_events, PILLOW_START_READY);
}

/**
 * @brief 非阻塞向系统事件队列投递事件，队列满时累计丢弃计数并返回错误。
 * @param[in] event 事件。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t event_manager_post(const pillow_system_event_t *event)
{
  if (!event || !s_queue)
  {
    return ESP_ERR_INVALID_ARG;
  }
  if (xQueueSend(s_queue, event, 0) == pdPASS)
  {
    return ESP_OK;
  }
  portENTER_CRITICAL(&s_lock);
  ++s_dropped;
  portEXIT_CRITICAL(&s_lock);
  return ESP_ERR_NO_MEM;
}

/**
 * @brief 按指定等待时间从系统事件队列取出一个事件，返回是否成功收到。
 * @param[in,out] event 事件。
 * @param[in] wait 等待。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool event_manager_receive(pillow_system_event_t *event, TickType_t wait)
{
  return event && s_queue && xQueueReceive(s_queue, event, wait) == pdPASS;
}

/**
 * @brief 设置系统事件组的故障标志，向依赖该事件组的任务发布故障状态。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void event_manager_set_fault(void)
{
  if (s_events)
  {
    xEventGroupSetBits(s_events, PILLOW_FAULT_LATCHED);
  }
}

/**
 * @brief 读取事件投递失败累计值，供诊断观察系统事件队列拥塞情况。
 * @return 返回 uint32_t 类型的计算或查询结果，具体取值见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
uint32_t event_manager_dropped(void)
{
  portENTER_CRITICAL(&s_lock);
  uint32_t count = s_dropped; /* count：数量。 */
  portEXIT_CRITICAL(&s_lock);
  return count;
}
