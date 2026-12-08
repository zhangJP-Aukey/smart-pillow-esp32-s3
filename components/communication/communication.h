/**
 * @file communication.h
 * @brief communication接口声明。
 * @author Pillow 项目维护者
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
/**
 * @brief 保留独立 Wi-Fi 服务初始化入口；当前为未实现的占位接口，返回
 * ESP_ERR_NOT_SUPPORTED，不操作硬件。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t pillow_wifi_service_init(void);
/**
 * @brief 保留 OTA 升级服务初始化入口；当前为未实现的占位接口，返回
 * ESP_ERR_NOT_SUPPORTED，不操作硬件。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t pillow_ota_service_init(void);
