/**
 * @file algrithm.c
 * @brief 算法实现。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#include "algrithm.h"

#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

_Static_assert(
  PILLOW_MAX_ZONES >= ALGRITHM_CHANNEL_COUNT, "Algorithm requires eight pressure channels");

static const char *TAG = "algrithm";                     /* TAG：日志标签。 */
static algrithm_model_ops_t s_model;                     /* s_model：模型。 */
static bool s_model_ready;                               /* s_model_ready：模型 就绪标志。 */
static esp_err_t s_model_status = ESP_ERR_NOT_SUPPORTED; /* s_model_status：模型 状态。 */
static QueueHandle_t s_result_queue;                     /* s_result_queue：结果 队列。 */
static uint8_t s_next_channel;                           /* s_next_channel：下次 通道。 */
static uint32_t s_request_sequence;                      /* s_request_sequence：请求 序号。 */

/**
 * @brief 检查指定压力通道的有效位、质量及样本和快照时间戳，判断数据是否新鲜。
 * @param[in] snapshot 快照。
 * @param[in] channel 通道。
 * @param[in] now 当前时间。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static bool channel_fresh(const pillow_sensor_snapshot_t *snapshot, uint8_t channel, int64_t now)
{
  const pillow_pressure_reading_t *reading = &snapshot->zone[channel]; /* reading：读数。 */
  const int64_t max_age =
    (int64_t)CONFIG_PILLOW_SNAPSHOT_MAX_AGE_MS * 1000; /* max_age：最大 龄期。 */
  return channel < PILLOW_ZONE_COUNT && (snapshot->valid_mask & (1U << channel)) &&
    reading->quality == PILLOW_QUALITY_VALID && snapshot->timestamp_us > 0 &&
    snapshot->timestamp_us <= now && now - snapshot->timestamp_us <= max_age &&
    reading->timestamp_us > 0 && reading->timestamp_us <= now &&
    now - reading->timestamp_us <= max_age;
}

/**
 * @brief 逐一检查八路压力输入，只有全部通道有效且未超龄时才允许模型推理。
 * @param[in] snapshot 快照。
 * @param[in] now 当前时间。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static bool input_fresh(const pillow_sensor_snapshot_t *snapshot, int64_t now)
{
  for (uint8_t channel = 0; channel < ALGRITHM_CHANNEL_COUNT; ++channel)
  {
    if (!channel_fresh(snapshot, channel, now))
    {
      return false;
    }
  }
  return true;
}

/**
 * @brief 校验并保存模型回调表，拒绝缺少推理回调或服务启动后的注册。
 * @param[in] ops 操作表。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t algrithm_service_register_model(const algrithm_model_ops_t *ops)
{
  if (!ops || !ops->infer)
  {
    return ESP_ERR_INVALID_ARG;
  }
  if (s_result_queue)
  {
    return ESP_ERR_INVALID_STATE;
  }
  s_model = *ops;
  return ESP_OK;
}

/**
 * @brief 创建单槽算法结果队列，并在已注册模型时执行模型初始化、记录就绪状态。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t algrithm_service_init(void)
{
  if (s_result_queue)
  {
    return ESP_ERR_INVALID_STATE;
  }
  s_result_queue = xQueueCreate(1, sizeof(algrithm_result_t));
  if (!s_result_queue)
  {
    return ESP_ERR_NO_MEM;
  }
  if (!s_model.infer)
  {
    ESP_LOGW(TAG, "No AI model registered; automatic recommendations unavailable");
    return ESP_OK;
  }
  s_model_status = s_model.init ? s_model.init() : ESP_OK;
  s_model_ready = s_model_status == ESP_OK;
  return s_model_status;
}

/**
 * @brief 将新鲜压力快照转换为模型输入，执行推理并校验结果，发布带状态和时间戳的算法结果。
 * @param[in] snapshot 快照。
 * @param[out] output 输出。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t algrithm_service_process(
  const pillow_sensor_snapshot_t *snapshot, algrithm_output_t *output)
{
  if (!output)
  {
    return ESP_ERR_INVALID_ARG;
  }
  memset(output, 0, sizeof(*output));
  if (!snapshot)
  {
    return ESP_ERR_INVALID_ARG;
  }
  if (!s_result_queue)
  {
    return ESP_ERR_INVALID_STATE;
  }
  algrithm_result_t result = {
    .snapshot_id = snapshot->snapshot_id,
    .status = s_model_ready ? ESP_OK : s_model_status,
  }; /* result：结果。 */
  if (result.status == ESP_OK && !input_fresh(snapshot, esp_timer_get_time()))
  {
    result.status = PILLOW_ERR_STALE_DATA;
  }
  if (result.status == ESP_OK)
  {
    algrithm_input_t input = {
      .snapshot_id = snapshot->snapshot_id,
      .timestamp_us = snapshot->timestamp_us,
    }; /* input：输入。 */
    for (uint8_t channel = 0; channel < ALGRITHM_CHANNEL_COUNT; ++channel)
    {
      input.pressure_pa[channel] = snapshot->zone[channel].pressure_pa;
      input.sample_timestamp_us[channel] = snapshot->zone[channel].timestamp_us;
    }
    result.status = s_model.infer(&input, &result.output);
    if (result.status == ESP_OK && (result.output.valid_mask & ~ALGRITHM_CHANNEL_MASK))
    {
      result.status = ESP_ERR_INVALID_RESPONSE;
    }
    if (result.status == ESP_OK && !input_fresh(snapshot, esp_timer_get_time()))
    {
      result.status = PILLOW_ERR_STALE_DATA;
    }
  }
  if (result.status != ESP_OK)
  {
    memset(&result.output, 0, sizeof(result.output));
  }
  result.timestamp_us = esp_timer_get_time();
  if (xQueueOverwrite(s_result_queue, &result) != pdPASS)
  {
    return ESP_FAIL;
  }
  *output = result.output;
  return result.status;
}

/**
 * @brief 非阻塞复制最新算法结果，保留队列中的结果供其他调用方读取。
 * @param[in,out] result 结果。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool algrithm_service_peek_result(algrithm_result_t *result)
{
  return result && s_result_queue && xQueuePeek(s_result_queue, result, 0) == pdPASS;
}

/**
 * @brief 轮询有效模型建议，将档位映射为压力目标，根据压力差生成带期限的充放气请求。
 * @param[in] snapshot 快照。
 * @param[in,out] request 请求。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t algrithm_service_build_request(
  const pillow_sensor_snapshot_t *snapshot, pillow_actuator_request_t *request)
{
  if (!snapshot || !request)
  {
    return ESP_ERR_INVALID_ARG;
  }
  memset(request, 0, sizeof(*request));
  algrithm_result_t result; /* result：结果。 */
  if (!algrithm_service_peek_result(&result) || result.status != ESP_OK ||
    result.snapshot_id != snapshot->snapshot_id)
  {
    return ESP_ERR_INVALID_STATE;
  }
  if (!s_model.map_level)
  {
    return ESP_ERR_NOT_SUPPORTED;
  }
  if (!input_fresh(snapshot, esp_timer_get_time()))
  {
    return PILLOW_ERR_STALE_DATA;
  }

  for (uint8_t offset = 0; offset < ALGRITHM_CHANNEL_COUNT; ++offset)
  {
    uint8_t channel = (s_next_channel + offset) % ALGRITHM_CHANNEL_COUNT; /* channel：通道。 */
    if (!(result.output.valid_mask & (1U << channel)))
    {
      continue;
    }
    algrithm_target_t target = { 0 }; /* target：目标。 */
    esp_err_t err =
      s_model.map_level(channel, result.output.level[channel], &target); /* err：错误码。 */
    if (err != ESP_OK)
    {
      return err;
    }
    if (target.target_pressure_pa < 0 || target.deadband_pa < 0 || target.max_duration_ms == 0)
    {
      return ESP_ERR_INVALID_RESPONSE;
    }
    int64_t delta =
      (int64_t)target.target_pressure_pa - snapshot->zone[channel].pressure_pa; /* delta：delta。 */
    if (delta >= -(int64_t)target.deadband_pa && delta <= target.deadband_pa)
    {
      continue;
    }
    if (!input_fresh(snapshot, esp_timer_get_time()))
    {
      return PILLOW_ERR_STALE_DATA;
    }
    if (++s_request_sequence == 0)
    {
      ++s_request_sequence;
    }
    *request = (pillow_actuator_request_t){
      .request_id = s_request_sequence,
      .zone = channel,
      .action = delta > 0 ? PILLOW_ACTUATOR_INFLATE : PILLOW_ACTUATOR_DEFLATE,
      .target_pressure_pa = target.target_pressure_pa,
      .max_duration_ms = target.max_duration_ms,
      .deadline_us = esp_timer_get_time() + (int64_t)target.max_duration_ms * 1000,
      .origin = PILLOW_ORIGIN_AUTO,
    };
    s_next_channel = (channel + 1) % ALGRITHM_CHANNEL_COUNT;
    return ESP_OK;
  }
  return ESP_ERR_NOT_FINISHED;
}
