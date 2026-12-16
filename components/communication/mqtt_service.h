/**
 * @file mqtt_service.h
 * @brief MQTT 服务接口声明。
 * @author zhang
 * @date 2026-12-08
 */
#pragma once
#include "esp_err.h"
#include "sdkconfig.h"
#include "protocol_parser.h"

/* MQTT transport switch: 1 = enabled, 0 = disabled. */
#define PILLOW_MQTT_ENABLED 1

/* Deployment region; CN allows 2.4 GHz channels 1..13. */
#define PILLOW_WIFI_COUNTRY_CODE "CN"

/**
 * @brief 创建网络事件、任务队列及配置互斥资源，初始化 Wi-Fi 并启动 MQTT 工作任务。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t pillow_mqtt_init(void);
/**
 * @brief 从网络任务返回异步配网结果。
 * @param[in] token 原请求编号。
 * @param[in] result 协议结果码。
 */
typedef void (*pillow_mqtt_config_done_t)(uint32_t token, uint8_t result);

/**
 * @brief 校验网络配置命令，独占配置槽并将候选配置提交给网络工作任务。
 * @param[in] command 命令。
 * @param[in] token 用于识别配网结果的编号。
 * @param[in] done 在网络任务中调用的完成回调。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t pillow_mqtt_configure(
  const pillow_ble_command_t *command, uint32_t token, pillow_mqtt_config_done_t done);

/**
 * @brief 读取 Wi-Fi 和 MQTT 的协议状态值。
 * @param[out] status 依次写入 Wi-Fi 和 MQTT 状态。
 */
void pillow_mqtt_get_network_status(uint8_t status[2]);
/* Called on the NimBLE host task after authorization/subscription changes. */
/**
 * @brief 设置或清除 BLE 优先事件位，供 MQTT 下行命令仲裁使用。
 * @param[in] ready 就绪标志。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void pillow_mqtt_set_ble_priority(bool ready);

/* Pure parser shared by both transports; no NimBLE/task state. */
/**
 * @brief 按命令码校验载荷长度和字段范围，将二进制载荷解析为结构化业务命令。
 * @param[in] cmd 命令。
 * @param[in] data 数据。
 * @param[in] length 长度。
 * @param[out] out 输出。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool pillow_protocol_decode(
  uint8_t cmd, const uint8_t *data, size_t length, pillow_ble_command_t *out);
/**
 * @brief 按协议规定的 CRC16 算法逐字节累计校验值，供通信帧生成和验证使用。
 * @param[in] data 数据。
 * @param[in] length 长度。
 * @return 返回 uint16_t 类型的计算或查询结果，具体取值见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
uint16_t pillow_protocol_crc16(const uint8_t *data, size_t length);
