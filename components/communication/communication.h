/**
 * @file communication.h
 * @brief communication接口声明。
 * @author zhang
 * @date 2026-12-08
 */
#pragma once
#include "esp_err.h"
/**
 * @brief 调用 BLE 广播初始化入口，建立 NimBLE 主机、GATT 和广播服务。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t pillow_ble_service_init(void);
#include "ota_service.h"
