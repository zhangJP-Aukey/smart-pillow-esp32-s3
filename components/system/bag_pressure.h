/**
 * @file bag_pressure.h
 * @brief 算法可用的八气囊分时压力快照接口。
 * @author zhang
 * @date 2026-12-21
 */
#pragma once
#include "pressure_data.h"

/**
 * @brief 供算法读取八气囊分时压力、逐路时间戳和有效位。
 * @param[out] out 输出压力帧。
 * @param[in] max_age_ms 算法允许的最大龄期，必须大于零。
 * @return ESP_OK 八路均有效，ESP_ERR_NOT_FINISHED 不完整或过期，其他为错误码。
 * @note 仅复制缓存，不切阀；各路非同时测量，首次完整扫描前不能按完整帧使用。
 */
esp_err_t pillow_bag_pressures_get(pillow_pressure_frame_t *out, uint32_t max_age_ms);
