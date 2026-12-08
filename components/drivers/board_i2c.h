/**
 * @file board_i2c.h
 * @brief 板级 I2C接口声明。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#pragma once

/* Legacy compatibility API: no raw handle is exported. Use drv_i2c_execute instead. */

#include "driver/i2c_master.h"

/* Always returns NOT_SUPPORTED to prevent legacy drivers bypassing mux ownership. */
/**
 * @brief 拒绝向上层暴露 S3 原始 I2C 总线句柄，清空输出并返回不支持。
 * @param[in,out] out_bus 输出 总线。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t board_i2c_get_bus(i2c_master_bus_handle_t *out_bus);
