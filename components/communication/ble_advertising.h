/**
 * @file ble_advertising.h
 * @brief BLE 广播接口声明。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#pragma once

#include "esp_err.h"

/* Startup only. Connectable advertising with the name PILLOW-<BLE MAC suffix>.
 * Pressure commands remain on UART until the application GATT protocol is added. */
/**
 * @brief 初始化 NVS、NimBLE、安全及 GATT 服务，注册主机回调并创建 BLE 主机任务。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t ble_advertising_init(void);
