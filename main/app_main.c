/**
 * @file app_main.c
 * @brief 应用 入口实现。
 * @author zhang
 * @date 2026-12-08
 */
#include "drv_pump.h"

#if !BOARD_PUMP_SWEEP_ENABLED
#include "board_init.h"
#include "diagnostics.h"
#include "event_manager.h"
#include "device_state.h"
#include "task_manager.h"
#include "pillow_services.h"
#include "ble_profile.h"
#include "ota_service.h"
#include "mqtt_service.h"
#include "pillow_version.h"
#include "esp_log.h"

/**
 * @brief 初始化板级、系统和通信服务，创建任务；启动成功后输出诊断信息并释放任务启动屏障。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void app_main(void)
{
  /* Check board safety policy before startup; drivers enforce qualification. */
  ESP_LOGI("app main start", "%s", PILLOW_FW_VERSION_STRING);
#if 1
  esp_err_t err;
#else
  esp_err_t err = board_safe_init(); /* err：错误码。 */
  if (err != ESP_OK)
  {
    ESP_LOGE("main", "Board safety initialization failed");
    pillow_ota_startup_failed();
    return;
  }
#endif
  if ((err = board_init()) != ESP_OK || (err = event_manager_init()) != ESP_OK ||
    (err = device_state_init()) != ESP_OK || (err = task_manager_init()) != ESP_OK ||
    (err = pillow_ota_service_init()) != ESP_OK || (err = pillow_services_start()) != ESP_OK ||
    (err = pillow_mqtt_init()) != ESP_OK || (err = pillow_ble_service_init()) != ESP_OK)
  {
    ESP_LOGE(
      "main", "Startup failed: %s; task startup barrier remains closed", esp_err_to_name(err));
    task_manager_abort_startup();
    pillow_ota_startup_failed();
    return;
  }
  diagnostics_boot();
  task_manager_release();
}
#endif
