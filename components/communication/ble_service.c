/**
 * @file ble_service.c
 * @brief BLE 服务实现。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#include "communication.h"
#include "ble_advertising.h"

/**
 * @brief 调用 BLE 广播初始化入口，建立 NimBLE 主机、GATT 和广播服务。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t pillow_ble_service_init(void)
{
  return ble_advertising_init();
}
