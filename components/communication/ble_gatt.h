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

/* Decoded HEX requests. Values are host endian; zero pressure means skip.
 * Credentials are length-checked UTF-8, with an extra C string terminator. */
#include "protocol_parser.h"

/* Reserved business admission hook (currently bypassed in diagnostic-only mode).
 * Registering a hook does not execute commands in the current build.
 * When business dispatch is enabled, copy the command
 * into a bounded business queue before returning; never block or drive I2C here.
 * ESP_OK causes an 80 CMD receipt ACK, other results suppress the ACK.
 * Currently the module only parses/logs and ACKs valid reception;
 * it does not save settings, set the clock, configure Wi-Fi or actuate valves. */
typedef esp_err_t (*pillow_ble_command_handler_t)(
  uint16_t conn_handle, const pillow_ble_command_t *command);
/* Register before the host starts, or from its task. */
/**
 * @brief 保存业务命令处理回调，供 GATT 模块持有调用方注册的处理入口。
 * @param[in] handler 处理器。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void pillow_ble_gatt_set_command_handler(pillow_ble_command_handler_t handler);

/* Host-task-only uplink sender: 80=1B, 81/82=17B, 83=3B payload.
 * Also supports 84 fault-query results and 85=4B fault events.
 * Caller supplies protocol data bytes (multi-byte values big endian).
 * Adds header/length/version/CRC and fragments by ATT MTU. Returns NimBLE rc.
 * Business code must provide real state and schedule 82 at 1 Hz when ready;
 * no placeholder measurements or automatic reports are generated here.
 * On a failed fragmented send, the APP must timeout/reset its partial frame. */
/**
 * @brief 校验响应长度和链路状态，构造带 CRC 的协议帧，按协商 MTU 分片发送 BLE 通知。
 * @param[in] conn_handle 连接 句柄。
 * @param[in] cmd 命令。
 * @param[in] data 数据。
 * @param[in] length 长度。
 * @return 返回 int 类型的计算或查询结果，具体取值见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
int pillow_ble_gatt_send(uint16_t conn_handle, uint8_t cmd, const uint8_t *data, size_t length);
