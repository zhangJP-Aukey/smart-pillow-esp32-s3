/**
 * @file framework_tasks.c
 * @brief 框架 任务集合实现。
 * @author zhang
 * @date 2026-12-08
 */
#include "pillow_services.h"
#include "drv_rgb.h"
#include "drv_buzzer.h"
#include "pillow_features.h"
#ifdef PILLOW_ENABLE_ALGORITHM
#include "posture_service.h"
#endif
#include "task_manager.h"
#include "event_manager.h"
#include "device_state.h"
#include "diagnostics.h"
#include "sensor_service.h"
#include "imu_service.h"
#include "boot_fill.h"
#include "pressure_target.h"
#include "uart_acquisition.h"
#include "adc_service.h"
#include "fault_mapping.h"
#include "esp_log.h"
#include "esp_timer.h"

/**
 * @brief 按任务编号执行控制心跳、跨核通信、压力采集、IMU 或启动充气轮询，并维护周期调度。
 * @param[in,out] arg 参数。
 * @return 无返回值。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static void framework_task(void *arg)
{
  pillow_task_id_t id = (pillow_task_id_t)(uintptr_t)arg;     /* id：标识。 */
  const pillow_task_spec_t *spec = task_manager_get_spec(id); /* spec：规格。 */
  TickType_t period = pdMS_TO_TICKS(spec->period_ms);         /* period：周期。 */
  if (!period)
  {
    period = 1;
  }
  uint32_t sequence = 0;                          /* sequence：序号。 */
  TickType_t pressure_wake = xTaskGetTickCount(); /* pressure_wake：压力 唤醒标志。 */
  int64_t buzzer_stop_us = 0;                     /* 上电提示音关闭时间，零表示无需关闭。 */
  if (id == PILLOW_TASK_ACTUATOR)
  {
    /* Startup fill and host targets share this Core1 pump/valve owner.
     * Drivers enforce qualification or the explicitly authorized bring-up mode. */
    esp_err_t err = boot_fill_init(); /* err：错误码。 */
    ESP_LOGI("framework", "startup fill owner init=%s", esp_err_to_name(err));
  }
  if (id == PILLOW_TASK_UI)
  {
    /* Core1 UI任务登记蜂鸣器唯一所有者，并播放一次上电提示音。 */
    esp_err_t err = drv_buzzer_init(); /* 蜂鸣器资源初始化结果。 */
    if (err == ESP_OK)
    {
      err = drv_buzzer_start();
      if (err == ESP_OK)
      {
        buzzer_stop_us = esp_timer_get_time() + 500000;
      }
      else
      {
        ESP_LOGE("framework", "startup buzzer start failed: %s", esp_err_to_name(err));
      }
    }
    else
    {
      ESP_LOGE("framework", "buzzer owner init failed: %s", esp_err_to_name(err));
    }
  }

  for (;;)
  {
    task_manager_heartbeat(id);
    if (id == PILLOW_TASK_CONTROL)
    {
      device_state_control_tick(xPortGetCoreID());
      /* Exercise Core1 -> Queue -> Core0 -> Task Notification -> Core1.
       * This contains no sensor reading or physical control command. */
      if (++sequence % 50 == 0)
      {
        pillow_system_event_t event = { PILLOW_EVENT_FRAMEWORK_PING, sequence,
          xPortGetCoreID() }; /* event：事件。 */
        if (event_manager_post(&event) != ESP_OK)
        {
          ESP_LOGW("framework", "ping queue full");
        }
      }
    }
    else if (id == PILLOW_TASK_PROTOCOL)
    {
      pillow_system_event_t event; /* event：事件。 */
      /* Bounded drain, never starve lower-priority tasks. */
      for (unsigned n = 0; n < 16 && event_manager_receive(&event, 0); ++n)
      {
        if (event.kind == PILLOW_EVENT_FRAMEWORK_PING)
        {
          device_state_ack_ping(xPortGetCoreID());
          task_manager_notify(PILLOW_TASK_CONTROL);
        }
      }
    }
    else if (id == PILLOW_TASK_ACTUATOR)
    {
      boot_fill_poll();
      fault_mapping_poll();
    }
    /*else if (id == PILLOW_TASK_DIAGNOSTICS)
    {
      diagnostics_report();
    }*/
    else if (id == PILLOW_TASK_PRESSURE)
    {
      sensor_service_poll();
      pillow_sensor_snapshot_t snapshot; /* 刚发布的压力业务快照。 */
      if (sensor_service_read(&snapshot) == ESP_OK)
      {
        uart_acquisition_publish(&snapshot, boot_fill_sampling_state());
      }
    }
    else if (id == PILLOW_TASK_UI)
    {
      /* 周期检查500 ms截止时间，关闭失败时保留截止时间以便重试。 */
      if (buzzer_stop_us != 0 && esp_timer_get_time() >= buzzer_stop_us)
      {
        esp_err_t err = drv_buzzer_stop(); /* 上电提示音关闭结果。 */
        if (err == ESP_OK)
        {
          buzzer_stop_us = 0;
        }
        else
        {
          ESP_LOGE("framework", "startup buzzer stop failed: %s", esp_err_to_name(err));
        }
      }
      drv_rgb_poll();
    }
#ifdef PILLOW_ENABLE_ALGORITHM
    else if (id == PILLOW_TASK_AI)
    {
      posture_service_poll();
    }
#endif
    else if (id == PILLOW_TASK_ADC)
    {
      adc_service_poll();
    }
    else if (id == PILLOW_TASK_IMU)
    {
      imu_service_poll();
    }
    /* Notification wakes promptly; timeout keeps every placeholder bounded.
     * Pressure is real acquisition; no synthetic report, PWM or persistence is generated. */
    if (id == PILLOW_TASK_PRESSURE)
    {
      if (xTaskDelayUntil(&pressure_wake, period) == pdFALSE)
      {
        pressure_wake = xTaskGetTickCount();
      }
    }
    else if (id == PILLOW_TASK_IMU)
    {
      imu_service_wait();
    }
    else
    {
      ulTaskNotifyTake(pdTRUE, period);
    }
  }
}

/**
 * @brief 初始化服务并记录可用状态，创建除网络和 BLE 外的框架任务，等待统一启动屏障释放。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t pillow_services_start(void)
{
  /* 在并发任务启动前创建ADC锁和唯一ADC1，采集任务在Core1运行。 */
  esp_err_t adc_status = adc_service_init(); /* 资源失败仍允许通信启动并由ADC任务重试。 */
  ESP_LOGI("adc", "ADC1 init=%s; calibration status is per-channel", esp_err_to_name(adc_status));
  esp_err_t uart_status = pressure_target_init(); /* 先建立跨核目标队列。 */
  if (uart_status == ESP_OK)
  {
    uart_status = uart_acquisition_init();
  }
  if (uart_status != ESP_OK)
  {
    return uart_status;
  }
  /* Sensor initialization has a defined order, never C argument-evaluation order. */
  esp_err_t sensor_status = pillow_sensor_service_init(); /* sensor_status：传感器 状态。 */
  ESP_LOGI("framework", "sensor=%s valve=%s pump=%s safety=%s storage=%s",
    esp_err_to_name(sensor_status), esp_err_to_name(pillow_valve_service_init()),
    esp_err_to_name(pillow_pump_service_init()), esp_err_to_name(pillow_safety_service_init()),
    esp_err_to_name(pillow_storage_service_init()));
#ifdef PILLOW_ENABLE_ALGORITHM
  ESP_LOGI("framework", "algorithm=%s", esp_err_to_name(posture_service_init()));
#else
  ESP_LOGI("framework", "algorithm=disabled");
#endif
  ESP_LOGI("framework",
    "I2C/pressure init=%s; QMA6100P starts on Core1; pump/valve controlled by actuator_owner; host UART on Core0",
    esp_err_to_name(sensor_status));
  for (int i = 0; i < PILLOW_TASK_COUNT; ++i)
  {
#ifndef PILLOW_ENABLE_ALGORITHM
    /* 保留任务编号，关闭时不创建推理任务及其栈。 */
    if (i == PILLOW_TASK_AI)
    {
      continue;
    }
#endif
    /* 周期诊断主体已停用，不分配空任务；启动诊断仍由 app_main 执行。 */
    if (i == PILLOW_TASK_NETWORK || i == PILLOW_TASK_BLE || i == PILLOW_TASK_HOST_UART ||
      i == PILLOW_TASK_DIAGNOSTICS || i == PILLOW_TASK_OTA || i == PILLOW_TASK_OTA_REPORT)
    {
      continue;
    }
    esp_err_t err =
      task_manager_create(i, framework_task, (void *)(uintptr_t)i); /* err：错误码。 */
    if (err != ESP_OK)
    {
      return err;
    }
  }
  return ESP_OK;
}
