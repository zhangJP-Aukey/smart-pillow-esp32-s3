/**
 * @file ble_gatt.h
 * @brief BLE gatt接口声明。
 * @author zhang
 * @date 2026-12-08
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "pressure_data.h"

/* Register the custom profile before starting the NimBLE host task. */
/**
 * @brief 根据设备 MAC 准备特征数据，注册自定义 GATT 服务并保存通知特征句柄。
 * @param[in] factory_mac factory mac。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t pillow_ble_gatt_init(const uint8_t factory_mac[6]);

/* Clear per-connection protocol state when the link ends or the host resets. */
/**
 * @brief 取消 BLE 通信优先状态，清空接收缓存并撤销通知连接句柄。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void pillow_ble_gatt_reset_link(void);

/* Track notification subscription changes from GAP. */
/**
 * @brief 记录通知特征的订阅连接，并根据链路安全和授权状态更新 BLE 通信优先标志。
 * @param[in] conn_handle 连接 句柄。
 * @param[in] attr_handle attr 句柄。
 * @param[in] notify 通知。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void pillow_ble_gatt_on_subscribe(uint16_t conn_handle, uint16_t attr_handle, bool notify);
