/**
 * @file diagnostics.c
 * @brief 诊断实现。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#include "diagnostics.h"
#include "task_manager.h"
#include "device_state.h"
#include "event_manager.h"
#include "board_init.h"
#include "fault_manager.h"
#include "esp_chip_info.h"
#include "esp_flash.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_psram.h"
#include "sdkconfig.h"

/**
 * @brief 读取芯片核心数、Flash 和 PSRAM 容量，输出分区与板级安全状态并调用运行诊断。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void diagnostics_boot(void)
{
  esp_chip_info_t chip; /* chip：芯片。 */
  esp_chip_info(&chip);
  uint32_t flash_size = 0;                               /* flash_size：flash 大小。 */
  esp_err_t err = esp_flash_get_size(NULL, &flash_size); /* err：错误码。 */
  ESP_LOGI("diag", "target=%s cores=%u CPU_config=%dMHz SMP=%d current_core=%d", CONFIG_IDF_TARGET,
    chip.cores, CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ, portNUM_PROCESSORS, xPortGetCoreID());
  ESP_LOGI("diag",
    "Flash QIO80 configured=16MiB detected=%lu result=%s; PSRAM OCT80 detected=%u initialized=%d",
    (unsigned long)flash_size, esp_err_to_name(err), (unsigned)esp_psram_get_size(),
    esp_psram_is_initialized());
  if (chip.cores != 2 || err != ESP_OK || flash_size != 16 * 1024 * 1024 ||
    esp_psram_get_size() != 8 * 1024 * 1024)
  {
    ESP_LOGE("diag", "Module capacity/core mismatch; power remains inhibited");
  }
  const esp_partition_t *app = esp_ota_get_running_partition(); /* app：应用。 */
  const esp_partition_t *data = esp_partition_find_first(
    ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, "app_data"); /* data：数据。 */
  if (app)
  {
    ESP_LOGI("diag", "running_partition=%s address=0x%lx size=0x%lx", app->label,
      (unsigned long)app->address, (unsigned long)app->size);
  }
  ESP_LOGI("diag", "app_data=%s PCB_confirmed=%d physical_safe_confirmed=%d power_inhibited=%d",
    data ? "present" : "MISSING", board_get_config()->pcb_identity_confirmed,
    board_physical_safe_confirmed(), board_power_inhibited());
  diagnostics_report();
}

/**
 * @brief 保留任务与压力运行诊断输出逻辑；当前诊断主体位于停用分支，不在运行时执行。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void diagnostics_report(void)
{
#if 0
  pillow_device_snapshot_t snapshot; /* snapshot：快照。 */
  if (device_state_snapshot(&snapshot))
  {
    ESP_LOGI("diag",
      "framework seq=%lu control_core=%d comm_core=%d ticks=%lu pings=%lu pressure_valid=0x%02x faults=0x%lx dropped=%lu internal_free=%u psram_free=%u",
      (unsigned long)snapshot.sequence, snapshot.last_control_core, snapshot.last_comm_core,
      (unsigned long)snapshot.control_ticks, (unsigned long)snapshot.comm_pings,
      snapshot.pressure_valid_mask, (unsigned long)fault_manager_get(),
      (unsigned long)event_manager_dropped(),
      (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
      (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));

    for (unsigned i = 0; i < 8; ++i)
    {
      ESP_LOGI("pressure",
        "P%u mux=%u valid=%d raw=0x%06lx signed=%ld Pa=%ld unfiltered=%ld zero=%ld err=%d io=%s acquired_us=%lld unchanged_warning=%d",
        i + 1, snapshot.pressure[i].mux_channel, snapshot.pressure[i].valid,
        (unsigned long)snapshot.pressure[i].raw_u24, (long)snapshot.pressure[i].raw_s24,
        (long)snapshot.pressure[i].pressure_pa, (long)snapshot.pressure[i].unfiltered_pa,
        (long)snapshot.pressure[i].zero_offset_pa, snapshot.pressure[i].error,
        esp_err_to_name(snapshot.pressure[i].io_error), (long long)snapshot.pressure[i].acquired_us,
        snapshot.pressure[i].unchanged_warning);
    }
  }
  for (int i = 0; i < PILLOW_TASK_COUNT; ++i)
  {
    pillow_task_info_t info; /* info：信息。 */
    if (task_manager_get_info(i, &info))
    {
      ESP_LOGI("diag",
        "task=%s core=%d observed=%d priority=%u stack_bytes=%lu created=%s iterations=%lu",
        info.spec.name, info.spec.core, info.observed_core, (unsigned)info.spec.priority,
        (unsigned long)info.spec.stack_bytes, esp_err_to_name(info.creation_result),
        (unsigned long)info.iterations);
    }
  }
#endif
}
