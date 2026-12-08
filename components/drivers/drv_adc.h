/**
 * @file drv_adc.h
 * @brief ADC接口声明。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#pragma once

/* Matrix Airbag Pillow V0.0.4 schematic. Edit physical pins here. */
#define DRV_ADC_PUMP_CURRENT_GPIO 3
#define DRV_ADC_PUMP_TEMP_GPIO 6
#define DRV_ADC_SOL_CURRENT_GPIO 7
#define DRV_ADC_SOL_TEMP_GPIO 5

#include "esp_err.h"

/**
 * @brief 保留通用 ADC 驱动初始化入口；当前为未实现的占位接口，返回
 * ESP_ERR_NOT_SUPPORTED，不操作硬件。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_adc_init(void);
