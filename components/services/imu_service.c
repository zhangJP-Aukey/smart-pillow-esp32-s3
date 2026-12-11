/**
 * @file imu_service.c
 * @brief imu 服务实现。
 * @author zhang
 * @date 2026-12-08
 */
#include "imu_service.h"
#include "fault_report.h"
#include "board_init.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED; /* s_lock：锁。 */
static qma6100_sample_t s_latest;                          /* s_latest：最新。 */
static bool s_ready;                                       /* s_ready：就绪标志。 */
static int64_t s_retry_after, s_log_after; /* s_retry_after：重试 之后；s_log_after：日志 之后。 */
static esp_err_t s_last_init_error = ESP_OK; /* s_last_init_error：上次 初始化 错误。 */

/**
 * @brief 按重试期限初始化 IMU，采集并发布最新三轴样本，遇故障安排重建并周期输出诊断。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void imu_service_poll(void)
{
  int64_t now = esp_timer_get_time(); /* now：当前时间。 */
  if (!s_ready)
  {
    if (now < s_retry_after)
    {
      return;
    }
    esp_err_t err = drv_qma6100_init(); /* err：错误码。 */
    s_retry_after = now + 1000000;
    if (err != s_last_init_error)
    {
      ESP_LOGW("imu", "initialization=%s", esp_err_to_name(err));
      s_last_init_error = err;
    }
    if (err != ESP_OK)
    {
      fault_report_set(REPORT_IMU, 0, true);
      return;
    }
    s_ready = true;
  }
  qma6100_sample_t sample;                   /* sample：样本。 */
  esp_err_t err = drv_qma6100_read(&sample); /* err：错误码。 */
  if (err != ESP_ERR_NOT_FINISHED)
  {
    portENTER_CRITICAL(&s_lock);
    s_latest = sample;
    portEXIT_CRITICAL(&s_lock);
  }
  if (err != ESP_OK && err != ESP_ERR_NOT_FINISHED)
  {
    fault_report_set(REPORT_IMU, 0, true);
    s_ready = false;
    s_retry_after = now + 1000000;
  }
  if (err == ESP_OK && sample.valid)
  {
    fault_report_set(REPORT_IMU, 0, false);
  }
  if (now >= s_log_after)
  {
    qma6100_sample_t snapshot;                            /* snapshot：快照。 */
    esp_err_t status = imu_service_get_sample(&snapshot); /* status：状态。 */
    ESP_LOGI("imu", "valid=%d raw=%d,%d,%d g=%.4f,%.4f,%.4f ODR=%lu mHz status=%s", snapshot.valid,
      snapshot.raw[0], snapshot.raw[1], snapshot.raw[2], snapshot.acceleration_g[0],
      snapshot.acceleration_g[1], snapshot.acceleration_g[2], (unsigned long)snapshot.odr_millihz,
      esp_err_to_name(status));
    s_log_after = now + 5000000;
  }
}

/**
 * @brief 调用 IMU 驱动的等待接口，按中断通知或轮询周期等待下一次采样机会。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void imu_service_wait(void)
{
  drv_qma6100_wait();
}

/**
 * @brief 复制最新 IMU 样本并检查采集时刻，未采集或已超龄时返回相应错误和无效标记。
 * @param[out] out 输出。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t imu_service_get_sample(qma6100_sample_t *out)
{
  if (!out)
  {
    return ESP_ERR_INVALID_ARG;
  }
  portENTER_CRITICAL(&s_lock);
  *out = s_latest;
  portEXIT_CRITICAL(&s_lock);
  if (!out->sequence)
  {
    out->valid = false;
    out->error = ESP_ERR_NOT_FINISHED;
    return out->error;
  }
  drv_qma6100_config_t board;                     /* board：板级。 */
  esp_err_t err = drv_qma6100_get_config(&board); /* err：错误码。 */
  if (err != ESP_OK)
  {
    out->valid = false;
    out->error = err;
    return err;
  }
  int64_t now = esp_timer_get_time(); /* now：当前时间。 */
  if (out->valid &&
    (out->acquired_us <= 0 || out->acquired_us > now ||
      now - out->acquired_us > (int64_t)board.stale_ms * 1000))
  {
    out->valid = false;
    out->error = ESP_ERR_TIMEOUT;
  }
  return out->error;
}
