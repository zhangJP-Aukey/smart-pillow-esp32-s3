/**
 * @file task_manager.c
 * @brief 任务 管理器实现。
 * @author zhang
 * @date 2026-12-08
 */
#include "task_manager.h"
#include "event_manager.h"
#include "sdkconfig.h"
#include "esp_log.h"
#include "freertos/semphr.h"

#if !CONFIG_IDF_TARGET_ESP32S3 || CONFIG_FREERTOS_UNICORE
#error "V0.2 requires ESP32-S3 dual-core FreeRTOS"
#endif
static const pillow_task_spec_t s_specs[PILLOW_TASK_COUNT] = {
  [PILLOW_TASK_HOST_UART] = { "host_uart", CORE_COMM, 5, 6144, 10 },
  [PILLOW_TASK_SAFETY] = { "safety_supervisor", CORE_CONTROL, 19, 4096, 10 },
  [PILLOW_TASK_ACTUATOR] = { "actuator_owner", CORE_CONTROL, 18, 4096, 5 },
  [PILLOW_TASK_ADC] = { "adc_acquire", CORE_CONTROL, 17, 4096, 10 },
  [PILLOW_TASK_PRESSURE] = { "pressure_acq", CORE_CONTROL, 16, 6144,
    CONFIG_PILLOW_SENSOR_PERIOD_MS },
  [PILLOW_TASK_CONTROL] = { "airbag_control", CORE_CONTROL, 15, 4096, 20 },
  [PILLOW_TASK_IMU] = { "imu_acquire", CORE_CONTROL, 12, 4096, 20 },
  [PILLOW_TASK_UI] = { "ui_owner", CORE_CONTROL, 6, 3072, 20 },
  [PILLOW_TASK_AI] = { "ai_inference", CORE_CONTROL, 5, 8192, 100 },
  [PILLOW_TASK_PROTOCOL] = { "protocol_worker", CORE_COMM, 8, 6144, 100 },
  [PILLOW_TASK_NETWORK] = { "pillow_mqtt", CORE_COMM, 5, 8192, 100 },
  [PILLOW_TASK_STORAGE] = { "storage_worker", CORE_COMM, 4, 4096, 1000 },
  [PILLOW_TASK_OTA_REPORT] = { "ota_report", CORE_COMM, 3, 8192, 500 },
  [PILLOW_TASK_OTA] = { "ota_worker", CORE_COMM, 3, 10240, 1000 },
  [PILLOW_TASK_DIAGNOSTICS] = { "diagnostic", CORE_COMM, 2, 4096, 10000 },
  [PILLOW_TASK_BLE] = { "pillow_ble", CORE_COMM, configMAX_PRIORITIES - 4,
    CONFIG_BT_NIMBLE_HOST_TASK_STACK_SIZE, 0 },
}; /* s_specs：规格集合。 */

typedef struct
{
  TaskFunction_t function; /* function：任务函数。 */
  void *arg;               /* arg：参数。 */
  pillow_task_info_t info; /* info：信息。 */
} task_record_t;

static task_record_t s_tasks[PILLOW_TASK_COUNT];           /* s_tasks：任务集合。 */
static SemaphoreHandle_t s_registry_mutex;                 /* s_registry_mutex：注册表 互斥锁。 */
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED; /* s_lock：锁。 */

/**
 * @brief 校验任务编号并返回静态任务规格，包括绑核、优先级、栈大小和调度周期。
 * @param[in] id 标识。
 * @return 返回 pillow_task_spec_t 类型的计算或查询结果，具体取值见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
const pillow_task_spec_t *task_manager_get_spec(pillow_task_id_t id)
{
  if ((unsigned)id < PILLOW_TASK_COUNT)
  {
    return &s_specs[id];
  }
  else
  {
    return NULL;
  }
}

/**
 * @brief 创建任务注册互斥锁，复制静态任务规格并初始化实际核心和创建结果记录。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t task_manager_init(void)
{
  if (s_registry_mutex)
  {
    return ESP_ERR_INVALID_STATE;
  }
  s_registry_mutex = xSemaphoreCreateMutex();
  if (!s_registry_mutex)
  {
    return ESP_ERR_NO_MEM;
  }
  for (int i = 0; i < PILLOW_TASK_COUNT; ++i)
  {
    s_tasks[i].info.spec = s_specs[i];
    s_tasks[i].info.observed_core = -1;
    s_tasks[i].info.creation_result = ESP_ERR_INVALID_STATE;
  }
  return ESP_OK;
}

/**
 * @brief 等待系统启动屏障，记录实际运行核心并调用任务函数；任务意外返回时挂起自身。
 * @param[in,out] arg 参数。
 * @return 无返回值。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static void entry(void *arg)
{
  task_record_t *record = arg; /* record：记录。 */
  event_manager_wait_start();
  portENTER_CRITICAL(&s_lock);
  record->info.observed_core = xPortGetCoreID();
  portEXIT_CRITICAL(&s_lock);
  ESP_LOGI("tasks", "started name=%s requested_core=%d actual_core=%d priority=%u stack_bytes=%lu",
    record->info.spec.name, record->info.spec.core, xPortGetCoreID(),
    (unsigned)record->info.spec.priority, (unsigned long)record->info.spec.stack_bytes);
  record->function(record->arg);
  /* Framework functions must be persistent; unexpected return is diagnostic. */
  ESP_LOGE("tasks", "task returned unexpectedly: %s", record->info.spec.name);
  vTaskSuspend(NULL);
}

/**
 * @brief 校验并独占任务注册项，按规格创建绑核任务，记录任务句柄和创建结果。
 * @param[in] id 标识。
 * @param[in] function 任务函数。
 * @param[in,out] arg 参数。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t task_manager_create(pillow_task_id_t id, TaskFunction_t function, void *arg)
{
  if ((unsigned)id >= PILLOW_TASK_COUNT || !function)
  {
    return ESP_ERR_INVALID_ARG;
  }
  if (!s_registry_mutex)
  {
    return ESP_ERR_INVALID_STATE;
  }
  if (xSemaphoreTake(s_registry_mutex, pdMS_TO_TICKS(100)) != pdTRUE)
  {
    return ESP_ERR_TIMEOUT;
  }
  task_record_t *record = &s_tasks[id]; /* record：记录。 */
  if (record->info.handle)
  {
    xSemaphoreGive(s_registry_mutex);
    return ESP_ERR_INVALID_STATE;
  }
  record->function = function;
  record->arg = arg;
  TaskHandle_t handle = NULL; /* handle：句柄。 */
  BaseType_t result = xTaskCreatePinnedToCore(entry, s_specs[id].name, s_specs[id].stack_bytes,
    record, s_specs[id].priority, &handle, s_specs[id].core); /* result：结果。 */
  portENTER_CRITICAL(&s_lock);
  record->info.handle = handle;
  record->info.creation_result = result == pdPASS ? ESP_OK : ESP_ERR_NO_MEM;
  portEXIT_CRITICAL(&s_lock);
  ESP_LOGI("tasks", "create name=%s core=%d priority=%u stack_bytes=%lu result=%s",
    s_specs[id].name, s_specs[id].core, (unsigned)s_specs[id].priority,
    (unsigned long)s_specs[id].stack_bytes, esp_err_to_name(record->info.creation_result));
  esp_err_t err = record->info.creation_result; /* err：错误码。 */
  xSemaphoreGive(s_registry_mutex);
  return err;
}

/**
 * @brief 释放统一启动屏障，使已创建的框架任务开始执行各自工作函数。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void task_manager_release(void)
{
  event_manager_release_start();
}

/**
 * @brief 删除任务注册表中已创建的任务并清空句柄，清理启动失败后的任务资源。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void task_manager_abort_startup(void)
{
  /* Startup-only: barrier has never been released, so all these tasks wait. */
  if (!s_registry_mutex)
  {
    return;
  }
  for (int i = 0; i < PILLOW_TASK_COUNT; ++i)
  {
    if (s_tasks[i].info.handle)
    {
      vTaskDelete(s_tasks[i].info.handle);
      s_tasks[i].info.handle = NULL;
    }
  }
}

/**
 * @brief 累计指定任务的迭代次数并记录实际运行核心，供任务存活诊断使用。
 * @param[in] id 标识。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void task_manager_heartbeat(pillow_task_id_t id)
{
  if ((unsigned)id >= PILLOW_TASK_COUNT)
  {
    return;
  }
  portENTER_CRITICAL(&s_lock);
  ++s_tasks[id].info.iterations;
  s_tasks[id].info.observed_core = xPortGetCoreID();
  portEXIT_CRITICAL(&s_lock);
}

/**
 * @brief 读取指定任务句柄，任务已创建时发送计数通知以唤醒处理。
 * @param[in] id 标识。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void task_manager_notify(pillow_task_id_t id)
{
  if ((unsigned)id >= PILLOW_TASK_COUNT)
  {
    return;
  }
  portENTER_CRITICAL(&s_lock);
  TaskHandle_t handle = s_tasks[id].info.handle; /* handle：句柄。 */
  portEXIT_CRITICAL(&s_lock);
  if (handle)
  {
    xTaskNotifyGive(handle);
  }
}

/**
 * @brief 检查任务编号及输出指针，在临界区内复制任务规格、句柄、创建及运行统计。
 * @param[in] id 标识。
 * @param[out] out 输出。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool task_manager_get_info(pillow_task_id_t id, pillow_task_info_t *out)
{
  if ((unsigned)id >= PILLOW_TASK_COUNT || !out || !s_registry_mutex)
  {
    return false;
  }
  portENTER_CRITICAL(&s_lock);
  *out = s_tasks[id].info;
  portEXIT_CRITICAL(&s_lock);
  return true;
}
