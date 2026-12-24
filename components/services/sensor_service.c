/**
 * @file sensor_service.c
 * @brief 传感器 服务实现。
 * @author zhang
 * @date 2026-12-08
 */
#include "pillow_services.h"
#include "sensor_service.h"
#include "fault_report.h"
#include "imu_service.h"
#include "boot_fill.h"
#include "board_pressure.h"
#ifdef BOARD_USE_XS142
#include "drv_xs142_sensor.h"
#define drv_pressure_init drv_xs142_init
#define drv_pressure_read_all drv_xs142_read_all
#define drv_pressure_zero_request drv_xs142_zero_request
#define drv_pressure_zero_status drv_xs142_zero_status
#else
#include "drv_gzp5859_sensor.h"
#endif
#include "device_state.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <string.h>
static SemaphoreHandle_t s_mutex; /* s_mutex：互斥锁。 */
static bool s_driver_ready;       /* s_driver_ready：驱动 就绪标志。 */
static portMUX_TYPE s_cache_lock = portMUX_INITIALIZER_UNLOCKED; /* 仅保护已发布帧。 */
static pillow_pressure_frame_t s_frame;                          /* s_frame：帧。 */
static uint8_t s_last_valid = 0xff;                              /* s_last_valid：上次 有效标志。 */
static esp_err_t s_last_init_error = ESP_OK; /* s_last_init_error：上次 初始化 错误。 */
static int64_t s_retry_after_us;             /* s_retry_after_us：重试 之后 微秒。 */

/**
 * @brief 创建压力服务互斥锁，初始化压力驱动并记录就绪、错误及下次重试时刻。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t sensor_service_init(void)
{
  if (!s_mutex)
  {
    s_mutex = xSemaphoreCreateMutex(); /* Startup, before tasks. */
  }
  if (!s_mutex)
  {
    return ESP_ERR_NO_MEM;
  }
  if (s_driver_ready)
  {
    return ESP_OK;
  }
  esp_err_t err = drv_pressure_init(); /* err：错误码。 */
  s_driver_ready = err == ESP_OK;
  fault_report_set(REPORT_PRESSURE_SENSOR, 0, !s_driver_ready);
  s_last_init_error = err;
  s_retry_after_us = esp_timer_get_time() + 1000000;
  return err;
}

/**
 * @brief 调用压力采集服务初始化入口，准备互斥资源并建立驱动就绪状态。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t pillow_sensor_service_init(void)
{
  return sensor_service_init();
}

/**
 * @brief 非阻塞取得采集锁，按期限重试驱动初始化，读取八路压力并发布缓存和设备状态。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void sensor_service_poll(void)
{
  if (!s_mutex || xSemaphoreTake(s_mutex, 0) != pdTRUE)
  {
    return;
  }
  if (!s_driver_ready && esp_timer_get_time() >= s_retry_after_us)
  {
    esp_err_t err = drv_pressure_init(); /* err：错误码。 */
    if (err != s_last_init_error)
    {
      ESP_LOGW("pressure", "initialization=%s", esp_err_to_name(err));
    }
    s_last_init_error = err;
    s_driver_ready = err == ESP_OK;
    fault_report_set(REPORT_PRESSURE_SENSOR, 0, !s_driver_ready);
    s_retry_after_us = esp_timer_get_time() + 1000000;
  }
  pillow_pressure_frame_t frame;       /* frame：帧。 */
  (void)drv_pressure_read_all(&frame); /* Partial success is carried per channel. */
  portENTER_CRITICAL(&s_cache_lock);
  s_frame = frame;
  portEXIT_CRITICAL(&s_cache_lock);
  xSemaphoreGive(s_mutex);
  device_state_publish_pressure(&frame);
#ifdef BOARD_USE_XS142
  static int64_t next_log_us; /* 首次有效和恢复时立即打印，持续有效时每秒一次。 */
  if (frame.channel[0].valid && (!(s_last_valid & 1U) || frame.published_us >= next_log_us))
  {
#ifdef BOARD_SHARED_BOOT_TEST
    //ESP_LOGI("pressure", "main line=%ldPa", (long)frame.channel[0].pressure_pa);
#else
    ESP_LOGI("pressure", "G1 pressure=%ldPa", (long)frame.channel[0].pressure_pa);
#endif
    next_log_us = frame.published_us + 1000000;
  }
#endif
  if (frame.valid_mask != s_last_valid)
  {
    ESP_LOGI("pressure", "channel validity changed: 0x%02x", frame.valid_mask);
    s_last_valid = frame.valid_mask;
  }
}

/**
 * @brief 在互斥保护下复制最新压力帧，重新检查逐路采样龄期并清除过期通道有效位。
 * @param[out] out 输出。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t sensor_service_get_pressure_frame(pillow_pressure_frame_t *out)
{
  if (!out)
  {
    return ESP_ERR_INVALID_ARG;
  }
  portENTER_CRITICAL(&s_cache_lock);
  *out = s_frame;
  portEXIT_CRITICAL(&s_cache_lock);
  int64_t now = esp_timer_get_time(); /* now：当前时间。 */
  for (unsigned i = 0; i < PILLOW_PRESSURE_COUNT; ++i)
  {
    if (out->channel[i].valid &&
      (out->channel[i].acquired_us <= 0      /*没有有效的采样时间戳*/
        || out->channel[i].acquired_us > now /*采样时间在“未来”，时间戳不合理*/
        || now - out->channel[i].acquired_us >
          (int64_t)CONFIG_PILLOW_SNAPSHOT_MAX_AGE_MS * 1000)) /*距离采样已超过 1 秒，数据过期*/
    {
      out->channel[i].valid = false;
      out->channel[i].error = PRESSURE_STALE;
      out->valid_mask &= (uint8_t)~(1U << i);
    }
  }
  if (out->sequence)
  {
    return ESP_OK;
  }
  else
  {
    return ESP_ERR_NOT_FINISHED;
  }
}

/**
 * @brief 将驱动压力帧转换为业务快照，映射逐路压力、时间戳和质量，报告是否八路全部有效。
 * @param[in,out] snapshot 快照。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t sensor_service_read(pillow_sensor_snapshot_t *snapshot)
{
  if (!snapshot)
  {
    return ESP_ERR_INVALID_ARG;
  }
  memset(snapshot, 0, sizeof(*snapshot));
  pillow_pressure_frame_t frame;                             /* frame：帧。 */
  esp_err_t err = sensor_service_get_pressure_frame(&frame); /* err：错误码。 */
  if (err != ESP_OK)
  {
    return err;
  }
  snapshot->snapshot_id = frame.sequence;
  snapshot->timestamp_us = frame.published_us;
  snapshot->valid_mask = frame.valid_mask;
  for (unsigned i = 0; i < PILLOW_PRESSURE_COUNT; ++i) // 8
  {
    snapshot->zone[i].pressure_pa = frame.channel[i].pressure_pa;
    snapshot->zone[i].timestamp_us = frame.channel[i].acquired_us;
    snapshot->zone[i].quality =
      frame.channel[i].valid ? PILLOW_QUALITY_VALID : PILLOW_QUALITY_INVALID;
    snapshot->zone[i].error_code =
      frame.channel[i].valid ? PILLOW_ERR_OK : PILLOW_ERR_SENSOR_MISSING;
  }
  if (frame.valid_mask == BOARD_ZONE_MASK)
  {
    return ESP_OK;
  }
  else
  {
    return ESP_ERR_INVALID_STATE;
  }
}

/**
 * @brief 保留六轴 IMU 兼容读取入口；当前为未实现的占位接口，返回
 * ESP_ERR_NOT_SUPPORTED，不操作硬件。
 * @param[in,out] ax ax。
 * @param[in,out] ay ay。
 * @param[in,out] az az。
 * @param[in,out] gx gx。
 * @param[in,out] gy gy。
 * @param[in,out] gz gz。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t sensor_service_read_imu(float *ax, float *ay, float *az, float *gx, float *gy, float *gz)
{
  (void)ax;
  (void)ay;
  (void)az;
  (void)gx;
  (void)gy;
  (void)gz;
  return ESP_ERR_NOT_SUPPORTED;
}

/**
 * @brief 读取 IMU 服务的有效样本，将三轴加速度以 g 为单位复制到输出参数。
 * @param[in,out] ax ax。
 * @param[in,out] ay ay。
 * @param[in,out] az az。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t sensor_service_read_acceleration(float *ax, float *ay, float *az)
{
  if (!ax || !ay || !az)
  {
    return ESP_ERR_INVALID_ARG;
  }
  qma6100_sample_t sample;                         /* sample：样本。 */
  esp_err_t err = imu_service_get_sample(&sample); /* err：错误码。 */
  if (err != ESP_OK)
  {
    return err;
  }
  *ax = sample.acceleration_g[0];
  *ay = sample.acceleration_g[1];
  *az = sample.acceleration_g[2];
  return ESP_OK;
}

/**
 * @brief 在压力服务锁内检查启动充气阶段，允许时向驱动提交指定通道的零点校准请求。
 * @param[in] mask 位掩码。
 * @param[in] samples samples。
 * @param[in] ambient_confirmed ambient 确认标志。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t sensor_service_zero_calibrate(uint8_t mask, uint16_t samples, bool ambient_confirmed)
{
  if (!s_mutex || xSemaphoreTake(s_mutex, pdMS_TO_TICKS(5)) != pdTRUE)
  {
    return ESP_ERR_TIMEOUT;
  }
  /* Check under the acquisition mutex: startup fill must not have its
   * pressure reference changed while routing or inflating a channel. */
  if (!boot_fill_allows_zero_calibration())
  {
    xSemaphoreGive(s_mutex);
    return ESP_ERR_INVALID_STATE;
  }
  esp_err_t err = drv_pressure_zero_request(mask, samples, ambient_confirmed); /* err：错误码。 */
  xSemaphoreGive(s_mutex);
  return err;
}

/**
 * @brief 在压力服务互斥保护下复制零点校准进度，超时或输出指针无效时返回错误。
 * @param[out] out 输出。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t sensor_service_zero_status(pillow_zero_status_t *out)
{
  if (!out)
  {
    return ESP_ERR_INVALID_ARG;
  }
  if (!s_mutex || xSemaphoreTake(s_mutex, pdMS_TO_TICKS(5)) != pdTRUE)
  {
    return ESP_ERR_TIMEOUT;
  }
  drv_pressure_zero_status(out);
  xSemaphoreGive(s_mutex);
  return ESP_OK;
}
