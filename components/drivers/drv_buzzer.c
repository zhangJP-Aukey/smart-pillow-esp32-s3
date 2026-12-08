/**
 * @file drv_buzzer.c
 * @brief 蜂鸣器实现。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#include "drv_buzzer.h"

/* No GPIO, bus or power peripheral is touched by this V0.2 placeholder. */
/**
 * @brief 保留蜂鸣器驱动初始化入口；当前为未实现的占位接口，返回 ESP_ERR_NOT_SUPPORTED，不操作硬件。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_buzzer_init(void)
{
  return ESP_ERR_NOT_SUPPORTED;
}
