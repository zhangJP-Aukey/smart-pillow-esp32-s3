/**
 * @file actuator_service.c
 * @brief 执行器 服务实现。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#include "actuator_service.h"

#include "esp_timer.h"
#include "safety_manager.h"

#include "freertos/FreeRTOS.h"

static portMUX_TYPE s_status_lock = portMUX_INITIALIZER_UNLOCKED; /* s_status_lock：状态 锁。 */
static pillow_actuator_status_t s_status;                         /* s_status：状态。 */
static bool s_driver_ready; /* s_driver_ready：驱动 就绪标志。 */

/**
 * @brief 保留通用执行器硬件后端初始化入口；当前为未实现的占位接口，返回
 * ESP_ERR_NOT_SUPPORTED，不操作硬件。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t actuator_backend_init(void)
{
  return ESP_ERR_NOT_SUPPORTED;
}

/**
 * @brief 保留通用执行器后端停止入口；当前为未实现的占位接口，返回
 * ESP_ERR_NOT_SUPPORTED，不操作硬件。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t board_stop(void)
{
  return ESP_ERR_NOT_SUPPORTED;
}

/**
 * @brief 保留通用执行器后端动作启动入口；当前为未实现的占位接口，返回
 * ESP_ERR_NOT_SUPPORTED，不操作硬件。
 * @param[in] request 请求。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t board_begin(const pillow_actuator_request_t *request)
{
  (void)request;
  /* TODO: nonblocking pump/valve sequencing and independent hardware cutoff. */
  return ESP_ERR_NOT_SUPPORTED;
}

/**
 * @brief 保留通用执行器后端反馈读取入口；当前为未实现的占位接口，返回
 * ESP_ERR_NOT_SUPPORTED，不操作硬件。
 * @param[in,out] status 状态。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t board_read_feedback(pillow_actuator_status_t *status)
{
  (void)status;
  /* TODO: independent current/voltage/valve feedback. GPIO is not pump feedback. */
  return ESP_ERR_NOT_SUPPORTED;
}

/**
 * @brief 在临界区内保存执行器状态，避免并发读取到部分更新的请求或反馈信息。
 * @param[in] status 状态。
 * @return 无返回值。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static void save_status(const pillow_actuator_status_t *status)
{
  portENTER_CRITICAL(&s_status_lock);
  s_status = *status;
  portEXIT_CRITICAL(&s_status_lock);
}

/**
 * @brief 在临界区内复制执行器当前请求、活动标志及反馈状态。
 * @param[in,out] status 状态。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void actuator_service_get_status(pillow_actuator_status_t *status)
{
  if (!status)
  {
    return;
  }
  portENTER_CRITICAL(&s_status_lock);
  *status = s_status;
  portEXIT_CRITICAL(&s_status_lock);
}

/**
 * @brief 清空执行器状态并尝试初始化和停止硬件后端；当前后端未实现，保持驱动未就绪。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t actuator_service_init(void)
{
  pillow_actuator_status_t status = { 0 }; /* status：状态。 */
  save_status(&status);
  s_driver_ready = false;
  esp_err_t err = actuator_backend_init(); /* err：错误码。 */
  if (err == ESP_OK)
  {
    err = board_stop();
  }
  s_driver_ready = err == ESP_OK;
  return err;
}

/**
 * @brief 根据充气或放气方向，将当前分区压力与请求目标比较，判断是否达到停止条件。
 * @param[in] request 请求。
 * @param[in] snapshot 快照。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static bool target_reached(
  const pillow_actuator_request_t *request, const pillow_sensor_snapshot_t *snapshot)
{
  int32_t pressure = snapshot->zone[request->zone].pressure_pa; /* pressure：压力。 */
  if (request->action == PILLOW_ACTUATOR_INFLATE)
  {
    return pressure >= request->target_pressure_pa;
  }
  else
  {
    return pressure <= request->target_pressure_pa;
  }
}

/**
 * @brief 校验动作、期限和新鲜压力，已达目标则直接完成，否则尝试启动后端并登记活动请求。
 * @param[in] request 请求。
 * @param[in] snapshot 快照。
 * @param[in,out] result 结果。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t actuator_service_begin(const pillow_actuator_request_t *request,
  const pillow_sensor_snapshot_t *snapshot, pillow_actuator_result_t *result)
{
  if (!request || !result)
  {
    return ESP_ERR_INVALID_ARG;
  }
  int64_t now = esp_timer_get_time(); /* now：当前时间。 */
  *result = (pillow_actuator_result_t){
    .request = *request,
    .kind = PILLOW_RESULT_REJECTED,
    .error = ESP_ERR_INVALID_ARG,
    .timestamp_us = now,
  };
  if (request->zone >= PILLOW_ZONE_COUNT || request->action <= PILLOW_ACTUATOR_STOP ||
    request->action > PILLOW_ACTUATOR_DEFLATE || request->target_pressure_pa < 0 ||
    request->max_duration_ms == 0 || request->deadline_us <= now)
  {
    return result->error;
  }
  pillow_actuator_status_t status; /* status：状态。 */
  actuator_service_get_status(&status);
  if (!s_driver_ready || status.active)
  {
    result->error = ESP_ERR_INVALID_STATE;
    return result->error;
  }
  if (!safety_manager_snapshot_is_fresh(snapshot, request->zone, now))
  {
    result->error = PILLOW_ERR_STALE_DATA;
    return result->error;
  }
  if (target_reached(request, snapshot))
  {
    result->kind = PILLOW_RESULT_COMPLETED;
    result->error = ESP_OK;
    return ESP_OK; /* Already satisfied: do not energize outputs. */
  }
  result->error = board_begin(request);
  if (result->error != ESP_OK)
  {
    result->kind = PILLOW_RESULT_FAILED;
    return result->error;
  }
  status = (pillow_actuator_status_t){
    .active = true,
    .request = *request,
    .started_at_us = now,
    .timeout_at_us = now + (int64_t)request->max_duration_ms * 1000,
    .updated_at_us = now,
  };
  save_status(&status);
  result->kind = PILLOW_RESULT_STARTED;
  return ESP_OK;
}

/**
 * @brief 尝试停止执行器后端，清除活动标志并刷新反馈，为调用方生成中止或失败结果。
 * @param[in,out] result 结果。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t actuator_service_force_safe(pillow_actuator_result_t *result)
{
  pillow_actuator_status_t status; /* status：状态。 */
  actuator_service_get_status(&status);
  esp_err_t err = board_stop(); /* err：错误码。 */
  if (result)
  {
    *result = (pillow_actuator_result_t){
      .request = status.request,
      .kind = err == ESP_OK ? PILLOW_RESULT_ABORTED : PILLOW_RESULT_FAILED,
      .error = err,
      .timestamp_us = esp_timer_get_time(),
    };
  }
  /* Cancel software scheduling; physical state remains unknown without feedback. */
  status.active = false;
  status.feedback_valid = false;
  status.updated_at_us = esp_timer_get_time();
  if (board_read_feedback(&status) != ESP_OK)
  {
    status.feedback_valid = false;
  }
  if (err != ESP_OK)
  {
    s_driver_ready = false;
  }
  save_status(&status);
  return err;
}

/**
 * @brief 轮询活动执行器的反馈、数据新鲜度和期限，达标或异常时停止输出并生成最终结果。
 * @param[in] snapshot 快照。
 * @param[in,out] result 结果。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool actuator_service_poll(
  const pillow_sensor_snapshot_t *snapshot, pillow_actuator_result_t *result)
{
  if (!result)
  {
    return false;
  }
  pillow_actuator_status_t status; /* status：状态。 */
  actuator_service_get_status(&status);
  if (!status.active)
  {
    return false;
  }
  int64_t now = esp_timer_get_time(); /* now：当前时间。 */
  if (board_read_feedback(&status) != ESP_OK)
  {
    status.feedback_valid = false;
  }
  status.updated_at_us = now;
  save_status(&status);

  /* Reject stale data and expired actions before accepting target completion. */
  esp_err_t reason = ESP_OK; /* reason：原因。 */
  if (!safety_manager_snapshot_is_fresh(snapshot, status.request.zone, now))
  {
    reason = PILLOW_ERR_STALE_DATA;
  }
  else if (now >= status.request.deadline_us || now >= status.timeout_at_us)
  {
    reason = ESP_ERR_TIMEOUT;
  }
  else if (!target_reached(&status.request, snapshot))
  {
    return false;
  }
  esp_err_t stop_error = actuator_service_force_safe(result); /* stop_error：停止 错误。 */
  result->kind =
    stop_error == ESP_OK && reason == ESP_OK ? PILLOW_RESULT_COMPLETED : PILLOW_RESULT_FAILED;
  /* A physical stop failure takes precedence over the triggering condition. */
  result->error = stop_error == ESP_OK ? reason : stop_error;
  return true;
}
