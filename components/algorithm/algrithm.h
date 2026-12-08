/**
 * @file algrithm.h
 * @brief 算法接口声明。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#pragma once

#include "pillow_types.h"

#ifdef __cplusplus
extern "C"
{
#endif

#define ALGRITHM_CHANNEL_COUNT 8
#define ALGRITHM_CHANNEL_MASK ((1U << ALGRITHM_CHANNEL_COUNT) - 1U)

  /* Model adapter input, copied from a single pressure snapshot. Units are Pa.
   * The service calls infer only when all eight inputs are valid and fresh. */
  typedef struct
  {
    uint32_t snapshot_id;                        /* snapshot_id：快照 标识。 */
    int64_t timestamp_us;                        /* timestamp_us：时间戳 微秒。 */
    int32_t pressure_pa[ALGRITHM_CHANNEL_COUNT]; /* pressure_pa：压力 帕。 */
    int64_t
      sample_timestamp_us[ALGRITHM_CHANNEL_COUNT]; /* sample_timestamp_us：样本 时间戳 微秒。 */
  } algrithm_input_t;

  /* Bit n means level[n] is a recommendation for channel n. Level meanings and
   * limits belong to the model's calibrated map_level callback; 0 is not OFF. */
  typedef struct
  {
    uint32_t valid_mask;                    /* valid_mask：有效标志 位掩码。 */
    uint16_t level[ALGRITHM_CHANNEL_COUNT]; /* level：电平。 */
  } algrithm_output_t;

  typedef struct
  {
    int32_t target_pressure_pa; /* target_pressure_pa：目标 压力 帕。 */
    int32_t deadband_pa;        /* deadband_pa：死区带 帕。 */
    uint32_t max_duration_ms;   /* max_duration_ms：最大 持续时间 毫秒。 */
  } algrithm_target_t;

  typedef struct
  {
    uint32_t snapshot_id;     /* snapshot_id：快照 标识。 */
    int64_t timestamp_us;     /* timestamp_us：时间戳 微秒。 */
    esp_err_t status;         /* status：状态。 */
    algrithm_output_t output; /* output：输出。 */
  } algrithm_result_t;

  /* Synchronous C or C++ adapter. Allocate persistent model state/tensor buffers
   * in init or in static storage; do not retain input/output pointers. init is
   * optional. infer is required. map_level is required for automatic requests,
   * and must validate the channel/level and return calibrated pressure/time limits.
   * Callbacks run only in algirithm_task (init runs at startup), never drive GPIOs
   * or change the I2C route, and must finish in bounded time. */
  typedef struct
  {
    esp_err_t (*init)(void); /* init：初始化。 */
    esp_err_t (*infer)(
      const algrithm_input_t *input, algrithm_output_t *output); /* infer：infer。 */
    esp_err_t (*map_level)(
      uint8_t channel, uint16_t level, algrithm_target_t *target); /* map_level：映射 电平。 */
  } algrithm_model_ops_t;

  /* Register compiled model callbacks before init/tasks start. The table is copied.
   * No registered model is allowed: the interface initializes, but process reports
   * ESP_ERR_NOT_SUPPORTED and cannot produce automatic requests. */
  /**
   * @brief 校验并保存模型回调表，拒绝缺少推理回调或服务启动后的注册。
   * @param[in] ops 操作表。
   * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
   * @note 调用前提及错误处理以当前实现和调用方约束为准。
   */
  esp_err_t algrithm_service_register_model(const algrithm_model_ops_t *ops);
  /**
   * @brief 创建单槽算法结果队列，并在已注册模型时执行模型初始化、记录就绪状态。
   * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
   * @note 调用前提及错误处理以当前实现和调用方约束为准。
   */
  esp_err_t algrithm_service_init(void);

  /* Algorithm black box; called serially by algirithm_task.
   * Input: snapshot channels 0..7 pressure_pa (Pa), validity/quality/timestamps.
   * Output: level[0..7] contains TARGET levels, valid only for bits in valid_mask
   * and only when ESP_OK is returned. Levels are not valve levels or durations.
   * Both pointers are required; input is read-only. On failure, non-NULL output
   * is cleared. valid_mask=0 means no recommendation, NOT command all levels=0.
   * The return value is a status code, not a level. An unregistered model returns
   * ESP_ERR_NOT_SUPPORTED without fake levels. Once initialized, the service
   * also publishes a copy for peek_result and automatic scheduling.
   * Model implementation is private and may change without changing this API. */
  /**
   * @brief 将新鲜压力快照转换为模型输入，执行推理并校验结果，发布带状态和时间戳的算法结果。
   * @param[in] snapshot 快照。
   * @param[out] output 输出。
   * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
   * @note 调用前提及错误处理以当前实现和调用方约束为准。
   */
  esp_err_t algrithm_service_process(
    const pillow_sensor_snapshot_t *snapshot, algrithm_output_t *output);
  /* Any task may peek a copied latest result. This does not consume the result. */
  /**
   * @brief 非阻塞复制最新算法结果，保留队列中的结果供其他调用方读取。
   * @param[in,out] result 结果。
   * @return true 表示条件成立或操作成功；false 表示不成立或失败。
   * @note 调用前提及错误处理以当前实现和调用方约束为准。
   */
  bool algrithm_service_peek_result(algrithm_result_t *result);

  /* algirithm_task only, while no previous automatic request is outstanding.
   * Uses the current inference result and snapshot, selects at most one channel
   * round-robin, and translates its calibrated target into inflate/deflate.
   * ESP_ERR_NOT_FINISHED means no channel needs adjustment. This function does
   * not submit the request; caller must check mode, STOP generation and safety. */
  /**
   * @brief 轮询有效模型建议，将档位映射为压力目标，根据压力差生成带期限的充放气请求。
   * @param[in] snapshot 快照。
   * @param[in,out] request 请求。
   * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
   * @note 调用前提及错误处理以当前实现和调用方约束为准。
   */
  esp_err_t algrithm_service_build_request(
    const pillow_sensor_snapshot_t *snapshot, pillow_actuator_request_t *request);

#ifdef __cplusplus
}
#endif
