/**
 * @file adc_service.h
 * @brief Core1四路ADC周期采集服务。
 * @author zhang
 * @date 2026-12-09
 */
#pragma once

#include "esp_err.h"

/**
 * @brief 统一初始化ADC资源，成功后不再重复初始化。
 * @return ESP_OK表示就绪，其他值表示初始化失败。
 * @note 启动时先于并发任务调用；启动失败后仅由Core1 ADC任务串行重试。
 */
esp_err_t adc_service_init(void);
/**
 * @brief 周期采集四路ADC并节流输出诊断，硬件失败按期限重试。
 * @return 无返回值。
 * @note 只由Core1 adc_acquire任务调用，不控制泵阀。
 */
void adc_service_poll(void);
