/**
 * @file mqtt_service.h
 * @brief MQTT 服务接口声明。
 * @author zhang
 * @date 2026-12-08
 */
#pragma once
#include "esp_err.h"
#include "sdkconfig.h"

/** @brief 请求网络任务在 OTA 重启前主动断开连接，超时后继续重启。 */
void pillow_mqtt_prepare_ota_restart(void);
#include "protocol_parser.h"

/* MQTT transport switch: 1 = enabled, 0 = disabled. */
#define PILLOW_MQTT_ENABLED 1

/* MQTT 实时压力查询及周期上报开关，0 禁用，1 开启。调压和故障事件独立。 */
#define PILLOW_MQTT_PRESSURE_REPORT_ENABLE 0
#if PILLOW_MQTT_PRESSURE_REPORT_ENABLE != 0 && PILLOW_MQTT_PRESSURE_REPORT_ENABLE != 1
#error "PILLOW_MQTT_PRESSURE_REPORT_ENABLE must be 0 or 1"
#endif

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

/**
 * @brief 判断周期压力上报是否由 MQTT 接管。
 * @return Broker 已连接且下行订阅成功时返回 true。
 * @note 仅用于周期上报选路，不改变指令优先级。
 */
bool pillow_mqtt_report_ready(void);
