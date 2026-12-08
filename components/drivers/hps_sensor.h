/**
 * @file hps_sensor.h
 * @brief hps 传感器接口声明。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "driver/i2c_master.h"

#ifdef __cplusplus
extern "C"
{
#endif

#define HPS_SENSOR_I2C_ADDRESS 0x6D

  typedef enum
  {
    HPS_SENSOR_010GSF,
    HPS_SENSOR_040GSF,
    HPS_SENSOR_100GSF,
    HPS_SENSOR_200GSF,
    HPS_SENSOR_100GSU,
    HPS_SENSOR_200GSU,
    HPS_SENSOR_MODEL_COUNT,
  } hps_sensor_model_t;

  typedef struct hps_sensor *hps_sensor_handle_t;

  typedef struct
  {
    int32_t pressure_pa;        /* pressure_pa：压力 帕。 */
    int32_t temperature_millic; /* temperature_millic：温度 millic。 */
    int64_t timestamp_us;       /* timestamp_us：时间戳 微秒。 */
    bool pressure_in_range;     /* pressure_in_range：压力 输入 量程。 */
  } hps_sensor_sample_t;

  /* Uses an existing bus at 100 kHz. Configure both OSRs to 1024X and
   * enable compensated output according to datasheet Rev1.23, pp. 6-7.
   * Call create/delete only while no reads are in progress. */
  /**
   * @brief 分配 HPS 实例和互斥锁，挂载 I2C 设备并配置压力、温度过采样及输出模式。
   * @param[in] bus 总线。
   * @param[in] model 模型。
   * @param[in,out] out_sensor 输出 传感器。
   * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
   * @note 调用前提及错误处理以当前实现和调用方约束为准。
   */
  esp_err_t hps_sensor_create(
    i2c_master_bus_handle_t bus, hps_sensor_model_t model, hps_sensor_handle_t *out_sensor);
  /**
   * @brief 移除 HPS 的 I2C 设备，删除互斥锁并释放传感器实例。
   * @param[in] sensor 传感器。
   * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
   * @note 调用前提及错误处理以当前实现和调用方约束为准。
   */
  esp_err_t hps_sensor_delete(hps_sensor_handle_t sensor);
  /* Serialized, blocking single temperature + pressure conversion.
   * Output is updated only on success; conversion timeout is 100 ms. */
  /**
   * @brief 在同一次互斥操作中启动并等待 HPS 联合转换，返回压力与温度样本。
   * @param[in] sensor 传感器。
   * @param[in,out] sample 样本。
   * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
   * @note 调用前提及错误处理以当前实现和调用方约束为准。
   */
  esp_err_t hps_sensor_read(hps_sensor_handle_t sensor, hps_sensor_sample_t *sample);

  /* Split conversion API for muxed sensors. Select this sensor's route before
   * EACH call. A single owner must serialize route selection and the entire scan;
   * the handle mutex protects calls, not the interval between them.
   * start starts/restarts a conversion without waiting, replacing any unread one.
   * read_result waits only for the remainder of the 100 ms BUSY budget measured
   * from start. A ready result can still be collected later (e.g. after another
   * channel timed out). read_result consumes pending state even on failure.
   * On success, timestamp_us is the trigger time (conservative sample age), not
   * collection time. Output is updated only on success.
   * Do not mix with hps_sensor_read mid-scan. */
  /**
   * @brief 获取实例互斥锁后启动一次 HPS 联合转换，记录供后续读取使用的转换状态。
   * @param[in] sensor 传感器。
   * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
   * @note 调用前提及错误处理以当前实现和调用方约束为准。
   */
  esp_err_t hps_sensor_start_conversion(hps_sensor_handle_t sensor);
  /**
   * @brief 在互斥保护下收取已启动的 HPS 转换结果，允许转换完成后的延迟取样。
   * @param[in] sensor 传感器。
   * @param[in,out] sample 样本。
   * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
   * @note 调用前提及错误处理以当前实现和调用方约束为准。
   */
  esp_err_t hps_sensor_read_result(hps_sensor_handle_t sensor, hps_sensor_sample_t *sample);

#ifdef __cplusplus
}
#endif
