/**
 * @file protocol_response.c
 * @brief 协议 响应实现。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#include "esp_err.h"

/* BLE/MQTT retain their existing transport response encoders. */
/**
 * @brief 保留业务协议响应模块初始化入口；当前为未实现的占位接口，返回
 * ESP_ERR_NOT_SUPPORTED，不操作硬件。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t pillow_protocol_response_init(void)
{
  return ESP_ERR_NOT_SUPPORTED;
}
