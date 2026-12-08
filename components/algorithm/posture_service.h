/**
 * @file posture_service.h
 * @brief 姿态 服务接口声明。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#pragma once
#include "pillow_types.h"

/**
 * @brief 保留姿态估计服务初始化入口；当前为未实现的占位接口，返回
 * ESP_ERR_NOT_SUPPORTED，不操作硬件。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t posture_service_init(void);
/**
 * @brief 校验输入并将姿态结果置为未知、置信度清零；当前未实现姿态估计，返回不支持。
 * @param[in] snapshot 快照。
 * @param[in,out] estimate estimate。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t posture_service_update(
  const pillow_sensor_snapshot_t *snapshot, pillow_posture_estimate_t *estimate);
