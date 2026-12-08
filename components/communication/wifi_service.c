/**
 * @file wifi_service.c
 * @brief WiFi 服务实现。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#include "communication.h"

/* Wi-Fi lifecycle remains owned by mqtt_service's network worker. */
/**
 * @brief 保留独立 Wi-Fi 服务初始化入口；当前为未实现的占位接口，返回
 * ESP_ERR_NOT_SUPPORTED，不操作硬件。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t pillow_wifi_service_init(void)
{
  return ESP_ERR_NOT_SUPPORTED;
}
