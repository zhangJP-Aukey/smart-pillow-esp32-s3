/**
 * @file safety_service.c
 * @brief 安全管理 服务实现。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#include "safety_manager.h"

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"

static portMUX_TYPE s_fault_lock = portMUX_INITIALIZER_UNLOCKED; /* s_fault_lock：故障 锁。 */
static pillow_fault_t s_fault = { .code = PILLOW_ERR_NOT_READY,
  .zone = PILLOW_ZONE_ALL }; /* s_fault：故障。 */

/**
 * @brief 锁存安全管理未就绪故障，并返回不支持，防止把尚未完成的保护链视为可用。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t safety_manager_init(void)
{
  /* TODO: load reviewed pressure/time limits, interlocks and watchdog policy.
   * No unlock path until these limits and the board safety path exist. */
  (void)safety_manager_latch_fault(PILLOW_ERR_NOT_READY, PILLOW_ZONE_ALL);
  return ESP_ERR_NOT_SUPPORTED;
}

/**
 * @brief 检查目标分区有效位、质量及采样和快照时间戳，确认压力数据未超龄。
 * @param[in] snapshot 快照。
 * @param[in] zone 分区。
 * @param[in] now_us 当前时间 微秒。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool safety_manager_snapshot_is_fresh(
  const pillow_sensor_snapshot_t *snapshot, uint8_t zone, int64_t now_us)
{
  if (!snapshot || zone >= PILLOW_ZONE_COUNT || zone >= PILLOW_MAX_ZONES)
  {
    return false;
  }
  int64_t limit = (int64_t)CONFIG_PILLOW_SNAPSHOT_MAX_AGE_MS * 1000; /* limit：限制。 */
  const pillow_pressure_reading_t *reading = &snapshot->zone[zone];  /* reading：读数。 */
  return (snapshot->valid_mask & (1UL << zone)) && reading->quality == PILLOW_QUALITY_VALID &&
    snapshot->timestamp_us > 0 && snapshot->timestamp_us <= now_us &&
    now_us - snapshot->timestamp_us <= limit && reading->timestamp_us > 0 &&
    reading->timestamp_us <= now_us && now_us - reading->timestamp_us <= limit;
}

/**
 * @brief 允许停止请求，校验其他动作的故障状态、参数和数据；当前对非停止动作统一拒绝。
 * @param[in] request 请求。
 * @param[in] snapshot 快照。
 * @return 返回 pillow_safety_decision_t 类型的计算或查询结果，具体取值见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
pillow_safety_decision_t safety_manager_check_request(
  const pillow_actuator_request_t *request, const pillow_sensor_snapshot_t *snapshot)
{
  if (!request)
  {
    return PILLOW_SAFETY_REJECT;
  }
  if (request->action == PILLOW_ACTUATOR_STOP)
  {
    return PILLOW_SAFETY_ALLOW;
  }
  if (safety_manager_is_faulted() || request->zone >= PILLOW_ZONE_COUNT ||
    request->action < PILLOW_ACTUATOR_INFLATE || request->action > PILLOW_ACTUATOR_DEFLATE ||
    request->target_pressure_pa < 0 || request->max_duration_ms == 0)
  {
    return PILLOW_SAFETY_REJECT;
  }
  int64_t now = esp_timer_get_time(); /* now：当前时间。 */
  if (!safety_manager_snapshot_is_fresh(snapshot, request->zone, now) ||
    request->deadline_us <= now)
  {
    return PILLOW_SAFETY_REJECT;
  }
  /* TODO: hard pressure/time limits, board readiness and pump/valve interlocks. */
  return PILLOW_SAFETY_REJECT;
}

/**
 * @brief 检查活动请求的压力数据及执行期限，发现超龄或超时后生成对应安全故障记录。
 * @param[in] snapshot 快照。
 * @param[in] status 状态。
 * @param[in,out] fault 故障。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool safety_manager_periodic(const pillow_sensor_snapshot_t *snapshot,
  const pillow_actuator_status_t *status, pillow_fault_t *fault)
{
  if (!status || !fault)
  {
    return false;
  }
  pillow_error_code_t code = PILLOW_ERR_OK; /* code：代码。 */
  int64_t now = esp_timer_get_time();       /* now：当前时间。 */
  if (status->active)
  {
    if (!safety_manager_snapshot_is_fresh(snapshot, status->request.zone, now))
    {
      code = PILLOW_ERR_STALE_DATA;
    }
    else if (status->request.deadline_us <= now || status->timeout_at_us <= now)
    {
      code = PILLOW_ERR_ACTION_DEADLINE;
    }
    /* TODO: continuously inspect pressure limits, feedback, sensor plausibility,
     * task progress and independent hardware cutoff. */
  }
  if (code == PILLOW_ERR_OK)
  {
    return false;
  }
  *fault = (pillow_fault_t){
    .code = code,
    .zone = status->request.zone,
    .timestamp_us = now,
  };
  return true;
}

/**
 * @brief 在临界区内保存非零安全故障、分区和时间戳，并返回故障内容是否变化。
 * @param[in] code 代码。
 * @param[in] zone 分区。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool safety_manager_latch_fault(pillow_error_code_t code, uint8_t zone)
{
  if (code == PILLOW_ERR_OK)
  {
    return false;
  }
  int64_t now = esp_timer_get_time(); /* now：当前时间。 */
  portENTER_CRITICAL(&s_fault_lock);
  bool changed = s_fault.code != code || s_fault.zone != zone; /* changed：变化标志。 */
  if (changed || s_fault.timestamp_us == 0)
  {
    s_fault = (pillow_fault_t){ .code = code, .zone = zone, .timestamp_us = now };
  }
  portEXIT_CRITICAL(&s_fault_lock);
  return changed;
}

/**
 * @brief 在临界区内复制当前锁存的安全故障，避免读取并发更新中的记录。
 * @param[in,out] fault 故障。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void safety_manager_get_fault(pillow_fault_t *fault)
{
  if (!fault)
  {
    return;
  }
  portENTER_CRITICAL(&s_fault_lock);
  *fault = s_fault;
  portEXIT_CRITICAL(&s_fault_lock);
}

/**
 * @brief 读取安全故障快照，判断是否存在非正常错误码。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool safety_manager_is_faulted(void)
{
  pillow_fault_t fault; /* fault：故障。 */
  safety_manager_get_fault(&fault);
  return fault.code != PILLOW_ERR_OK;
}

/**
 * @brief 保留安全故障清除入口；当前为未实现的占位接口，返回 ESP_ERR_NOT_SUPPORTED，不操作硬件。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t safety_manager_clear_fault(void)
{
  /* TODO: authenticated recovery and measured confirmation of safe conditions. */
  return ESP_ERR_NOT_SUPPORTED;
}

#include "pillow_services.h"

/**
 * @brief 调用安全管理初始化入口，锁存当前未就绪状态并向调用方返回初始化结果。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t pillow_safety_service_init(void)
{
  return safety_manager_init();
}
