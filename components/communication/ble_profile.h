/**
 * @file ble_profile.h
 * @brief BLE profile接口声明。
 * @author zhang
 * @date 2026-12-08
 */
#pragma once

#include "esp_err.h"

/* Shared by firmware and APP. All pillows use the same profile UUIDs.
 * ble_gatt.c registers the profile; advertising does not include the UUID. */
#define PILLOW_BLE_SERVICE_UUID_STR "EDFD9872-C7A1-4394-A979-A570F4A5FA23"
#define PILLOW_BLE_NOTIFY_UUID_STR "EDFD9873-C7A1-4394-A979-A570F4A5FA23"
#define PILLOW_BLE_WRITE_UUID_STR "EDFD9874-C7A1-4394-A979-A570F4A5FA23"

/* NimBLE BLE_UUID128_INIT takes bytes least-significant first.
 * Include host/ble_uuid.h before using these initializers. */
#define PILLOW_BLE_SERVICE_UUID_INIT \
  BLE_UUID128_INIT(0x23, 0xfa, 0xa5, 0xf4, 0x70, 0xa5, 0x79, 0xa9, 0x94, 0x43, 0xa1, 0xc7, 0x72, \
    0x98, 0xfd, 0xed)
#define PILLOW_BLE_NOTIFY_UUID_INIT \
  BLE_UUID128_INIT(0x23, 0xfa, 0xa5, 0xf4, 0x70, 0xa5, 0x79, 0xa9, 0x94, 0x43, 0xa1, 0xc7, 0x73, \
    0x98, 0xfd, 0xed)
#define PILLOW_BLE_WRITE_UUID_INIT \
  BLE_UUID128_INIT(0x23, 0xfa, 0xa5, 0xf4, 0x70, 0xa5, 0x79, 0xa9, 0x94, 0x43, 0xa1, 0xc7, 0x74, \
    0x98, 0xfd, 0xed)

/**
 * @brief 初始化 NVS、NimBLE、安全及 GATT 服务，注册主机回调并创建 BLE 主机任务。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t pillow_ble_service_init(void);
