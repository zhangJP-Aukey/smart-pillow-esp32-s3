/**
 * @file airbag_service.c
 * @brief 气囊 服务实现。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#include "pillow_services.h"

/* Deliberately unavailable; task scheduling does not imply a hardware service. */
/**
 * @brief 保留气囊业务服务初始化入口；当前为未实现的占位接口，返回
 * ESP_ERR_NOT_SUPPORTED，不操作硬件。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t pillow_airbag_service_init(void)
{
  return ESP_ERR_NOT_SUPPORTED;
}
