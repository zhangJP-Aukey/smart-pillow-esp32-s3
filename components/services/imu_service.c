/**
 * @file imu_service.c
 * @brief imu 服务实现。
 * @author zhang
 * @date 2026-12-08
 */
#include "imu_service.h"
#include "fault_report.h"
#include <math.h>
#include <string.h>
#include "board_init.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

typedef struct
{
  int64_t time_us; /* 驱动采集时间。 */
  float xyz[3];    /* 三轴加速度，单位 g。 */
} imu_entry_t;

static imu_entry_t s_history[IMU_HISTORY_CAPACITY]; /* 最新有效样本环形缓存。 */
static unsigned s_head;                             /* 下一次写入的位置。 */
static unsigned s_used;                             /* 缓存内有效数量。 */
static int64_t s_lost_us;                           /* 最近一次被覆盖或采集失败的时间。 */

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
    if (err == ESP_OK && sample.valid && isfinite(sample.acceleration_g[0]) &&
      isfinite(sample.acceleration_g[1]) && isfinite(sample.acceleration_g[2]))
    {
      if (s_used == IMU_HISTORY_CAPACITY)
      {
        s_lost_us = s_history[s_head].time_us;
      }
      else
      {
        ++s_used;
      }
      s_history[s_head].time_us = sample.acquired_us;
      memcpy(s_history[s_head].xyz, sample.acceleration_g, sizeof(s_history[s_head].xyz));
      s_head = (s_head + 1U) % IMU_HISTORY_CAPACITY;
    }
    else
    {
      s_lost_us = esp_timer_get_time();
      s_used = 0;
    }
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
    s_log_after = now + 10000000;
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

/**
 * @brief 按时间升序复制扫描窗口内的有效三轴样本。
 * @param[in] start_us 本轮起点，包含该时刻。
 * @param[out] batch 独立的三轴样本数组。
 * @param[in] capacity 数组容量。
 * @param[out] count 实际复制数量。
 * @param[out] latest_us 最后一笔采集时间。
 * @return 无数据、采集断档或窗口溢出时返回错误码。
 */
// clang-format off
esp_err_t imu_service_get_batch(int64_t start_us, float batch[][3], uint16_t capacity, uint16_t *count, int64_t *latest_us)
// clang-format on
{
  if (!batch || !capacity || !count || !latest_us || start_us <= 0)
  {
    return ESP_ERR_INVALID_ARG;
  }
  *count = 0;
  *latest_us = 0;
  esp_err_t result = ESP_OK; /* 在同一临界区内固定窗口边界并复制数据。 */
  portENTER_CRITICAL(&s_lock);
  if (s_lost_us >= start_us)
  {
    result = ESP_ERR_INVALID_SIZE;
  }
  else
  {
    const unsigned first =
      (s_head + IMU_HISTORY_CAPACITY - s_used) % IMU_HISTORY_CAPACITY; /* 最早记录。 */
    for (unsigned n = 0; n < s_used; ++n)
    {
      const imu_entry_t *entry = &s_history[(first + n) % IMU_HISTORY_CAPACITY]; /* 当前记录。 */
      if (entry->time_us < start_us)
      {
        continue;
      }
      if (*count >= capacity || entry->time_us <= *latest_us)
      {
        result = ESP_ERR_INVALID_SIZE;
        break;
      }
      memcpy(batch[*count], entry->xyz, sizeof(entry->xyz));
      ++(*count);
      *latest_us = entry->time_us;
    }
  }
  portEXIT_CRITICAL(&s_lock);
  if (result == ESP_OK && !*count)
  {
    return ESP_ERR_NOT_FOUND;
  }
  return result;
}
