/**
 * @file posture_service.c
 * @brief 姿态 服务实现。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#include "posture_service.h"

/**
 * @brief 保留姿态估计服务初始化入口；当前为未实现的占位接口，返回
 * ESP_ERR_NOT_SUPPORTED，不操作硬件。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t posture_service_init(void)
{
  /* TODO: load validated calibration and initialize posture filters. */
  return ESP_ERR_NOT_SUPPORTED;
}

/**
 * @brief 校验输入并将姿态结果置为未知、置信度清零；当前未实现姿态估计，返回不支持。
 * @param[in] snapshot 快照。
 * @param[in,out] estimate estimate。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t posture_service_update(
  const pillow_sensor_snapshot_t *snapshot, pillow_posture_estimate_t *estimate)
{
  if (snapshot == NULL || estimate == NULL)
  {
    return ESP_ERR_INVALID_ARG;
  }
  estimate->kind = PILLOW_POSTURE_UNKNOWN;
  estimate->confidence_percent = 0;
  estimate->stable = false;
  estimate->timestamp_us = snapshot->timestamp_us;
  /* TODO: IMU-based classification; optionally fuse pressure distribution. */
  return ESP_ERR_NOT_SUPPORTED;
}
