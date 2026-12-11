/**
 * @file fault_mapping.c
 * @brief 映射已实现的压力、泵阀故障，预留项不伪造触发条件。
 * @author zhang
 * @date 2026-12-10
 */
#include "fault_mapping.h"
#include "fault_report.h"
#include "sensor_service.h"
#include "drv_pump.h"
#include "drv_valve.h"
#include "boot_fill.h"
#include "imu_service.h"
#include "esp_timer.h"

/**
 * @brief 汇聚现有只读诊断，区分采集异常与数据超龄。
 * @return 无返回值。
 * @note 仅Core1执行器任务调用；未实现的安全上限和阀过流不触发。
 */
void fault_mapping_poll(void)
{
  pillow_pressure_frame_t frame; /* 已按当前时间检查龄期的压力副本。 */
  if (sensor_service_get_pressure_frame(&frame) == ESP_OK)
  {
    for (unsigned i = 0; i < PILLOW_PRESSURE_COUNT; ++i)
    {
      const pillow_pressure_sample_t *sample = &frame.channel[i]; /* 单路诊断。 */
      int64_t now = esp_timer_get_time();                         /* 检查快照整体发布时间。 */
      bool stale = sample->error == PRESSURE_STALE ||
        (sample->valid &&
          (frame.published_us <= 0 || frame.published_us > now ||
            now - frame.published_us > (int64_t)CONFIG_PILLOW_SNAPSHOT_MAX_AGE_MS * 1000));
      /* 超龄或时间戳无效。 */
      bool sensor_error = !sample->valid && !stale; /* 采集异常独立于超龄。 */
      if (sensor_error || (sample->valid && !stale))
      {
        fault_report_set(REPORT_PRESSURE_SENSOR, i + 1, sensor_error);
      }
      if (stale || sample->valid)
      {
        /* 只有新鲜有效数据可确认先前过期条件消失。 */
        fault_report_set(REPORT_PRESSURE_STALE, i + 1, stale);
      }
    }
  }
  qma6100_sample_t imu; /* 仅对已有样本的超龄补充IMU故障。 */
  if (imu_service_get_sample(&imu) == ESP_ERR_TIMEOUT && imu.sequence != 0)
  {
    fault_report_set(REPORT_IMU, 0, true);
  }
  drv_pump_status_t pump;   /* 驱动锁存及禁能状态。 */
  drv_valve_status_t valve; /* 公共阀软件状态。 */
  if (drv_pump_get_status(&pump) != ESP_OK || drv_valve_get_status(&valve) != ESP_OK)
  {
    return;
  }
  fault_report_set(REPORT_PUMP, 0,
    (pump.faults & (DRV_PUMP_FAULT_BACKEND | DRV_PUMP_FAULT_EXTERNAL)) != 0 ||
      (pump.state == DRV_PUMP_UNINITIALIZED && pump.last_error != ESP_OK));
  fault_report_set(REPORT_VALVE, 0,
    valve.faulted || (!valve.initialized && !valve.inhibited && valve.last_error != ESP_OK));
  boot_fill_status_t boot; /* 无法定位通道的上电流程超时仍需保留。 */
  bool boot_timeout = boot_fill_get_status(&boot) == ESP_OK && boot.state == BOOT_FILL_FAULT &&
    boot.error == ESP_ERR_TIMEOUT &&
    boot.channel >= PILLOW_PRESSURE_COUNT; /* 与泵运行超时共享设备级键。 */
  fault_report_set(
    REPORT_ACTION_TIMEOUT, 0, boot_timeout || (pump.faults & DRV_PUMP_FAULT_RUN_TIMEOUT) != 0);
  fault_report_set(REPORT_PUMP_OVERCURRENT, 0, (pump.faults & DRV_PUMP_FAULT_OVERCURRENT) != 0);
  fault_report_set(REPORT_PUMP_FEEDBACK, 0,
    (pump.faults & (DRV_PUMP_FAULT_FEEDBACK | DRV_PUMP_FAULT_FEEDBACK_TIMEOUT)) != 0);
  fault_report_set(REPORT_NOT_READY, 0,
    pump.state == DRV_PUMP_INHIBITED || valve.inhibited ||
      (pump.faults & DRV_PUMP_FAULT_INHIBITED) != 0);
}
