/**
 * @file pump_sweep.c
 * @brief 独立压电泵扫频入口，每轮按稳态平均电流选峰
 * @author zhang
 * @date 2026-12-30
 */
#include "drv_pump.h"

#if BOARD_PUMP_SWEEP_ENABLED
#include "drv_adc.h"
#include "adc_service.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define TAG "pump_sweep"

_Static_assert(
  BOARD_PUMP_RESOLUTION_HZ == 10000000U && BOARD_PUMP_DEADTIME_NS == 2000U, "检查扫频分辨率和死区");

/**
 * @brief 等待升压后计时，采集单档电流并关断。
 * @param[out] mean 本档平均电流，单位毫安。
 * @param[out] actual 量化输出频率，单位赫兹。
 * @return 成功返回 ESP_OK，采样或驱动异常返回错误码。
 * @note 出错由所有者统一关断。
 */
static esp_err_t measure_point(float *mean, float *actual)
{
  int64_t start = 0;                                   /* 首次确认运行的时间，单位微秒。 */
  int64_t next_log = 0;                                /* 下次日志时间，单位微秒。 */
  float sum = 0;                                       /* 有效电流累加值。 */
  unsigned count = 0;                                  /* 有效采样次数。 */
  drv_pump_status_t status;                            /* 泵状态快照。 */
  drv_adc_sample_t sample;                             /* 滤波后的电流采样。 */
  const int64_t dwell = BOARD_SWEEP_DWELL_MS * 1000LL; /* 单档运行时间。 */
  const int64_t margin =
    (BOARD_PUMP_POWER_SETTLE_MS + BOARD_PUMP_POLL_TIMEOUT_MS) * 1000LL; /* 启动余量。 */
  /* 独立测试没有后台采集任务，由扫频所有者同步推进公共采集。 */
  adc_service_poll();
  while (!adc_service_temperature_allowed())
  {
    vTaskDelay(pdMS_TO_TICKS(BOARD_SWEEP_SAMPLE_MS));
    adc_service_poll();
  }
  esp_err_t err = drv_pump_run_until(esp_timer_get_time() + dwell + margin); /* 驱动返回值。 */
  while (err == ESP_OK)
  {
    vTaskDelay(pdMS_TO_TICKS(BOARD_SWEEP_SAMPLE_MS));
    adc_service_poll();
    if (!adc_service_temperature_allowed())
    {
      err = drv_pump_stop();
      if (err != ESP_OK)
      {
        return err;
      }
      return ESP_ERR_NOT_FINISHED;
    }
    err = drv_pump_poll();
    if (err != ESP_OK)
    {
      return err;
    }
    drv_pump_get_status(&status);
    if (status.state == DRV_PUMP_STARTING)
    {
      continue;
    }
    if (status.state != DRV_PUMP_RUNNING)
    {
      return ESP_ERR_INVALID_STATE;
    }
    int64_t now = esp_timer_get_time(); /* 当前时间，单位微秒。 */
    if (!start)
    {
      start = now;
      *actual = status.frequency_millihz / 1000.0f;
      continue;
    }
    if (now - start >= dwell && count)
    {
      *mean = sum / count;
      return drv_pump_stop();
    }
    drv_adc_snapshot_t snapshot; /* 本轮公共采样快照。 */
    err = drv_adc_get_snapshot(&snapshot);
    if (err != ESP_OK)
    {
      return err;
    }
    sample = snapshot.channel[DRV_ADC_PUMP_CURRENT];
    if (err != ESP_OK || !sample.value_valid)
    {
      ESP_LOGE(TAG, "ADC raw=%d faults=0x%x", sample.raw, (unsigned)sample.faults);
      if (err == ESP_OK)
      {
        return ESP_FAIL;
      }
      return err;
    }
    sum += sample.current_ma;
    ++count;
    if (now >= next_log)
    {
      ESP_LOGI(TAG, "PWM=%.2f Hz I=%.3f mA ADC=%d mV raw=%d", *actual, sample.current_ma, sample.mv,
        sample.raw);
      next_log = now + BOARD_SWEEP_LOG_MS * 1000LL;
    }
  }
  return err;
}

/**
 * @brief 循环扫描全部目标频率并输出每轮峰值。
 * @param[in] arg 未使用。
 * @return 无返回值。
 * @note Core 1 独占泵，故障后不自动重启。
 */
static void sweep_task(void *arg)
{
  (void)arg;
  esp_err_t err = drv_pump_init(); /* 初始化及扫频结果。 */
  if (err == ESP_OK)
  {
    err = adc_service_init();
  }
  while (err == ESP_OK)
  {
    float peak = -1;     /* 本轮最大平均电流。 */
    float best = 0;      /* 峰值对应的量化频率。 */
    unsigned target = 0; /* 峰值对应的设定频率。 */
    for (unsigned hz = BOARD_SWEEP_MIN_HZ; hz <= BOARD_SWEEP_MAX_HZ; hz += BOARD_SWEEP_STEP_HZ)
    {
      float mean = 0;   /* 本档平均电流。 */
      float actual = 0; /* 本档量化频率。 */
      ESP_LOGI(TAG, "target=%u Hz", hz);
      err = drv_pump_set_test_frequency(hz);
      if (err == ESP_OK)
      {
        err = measure_point(&mean, &actual);
      }
      if (err != ESP_OK)
      {
        break;
      }
      ESP_LOGI(TAG, "POINT target=%u Hz PWM=%.2f Hz avg=%.3f mA", hz, actual, mean);
      if (mean > peak)
      {
        peak = mean;
        best = actual;
        target = hz;
      }
    }
    if (err == ESP_ERR_NOT_FINISHED)
    {
      ESP_LOGW(TAG, "temperature interlock: discard sweep and wait for recovery");
      err = ESP_OK;
      continue;
    }
    if (err == ESP_OK)
    {
      ESP_LOGI(TAG, "PEAK target=%u Hz PWM=%.2f Hz avg=%.3f mA", target, best, peak);
    }
  }
  esp_err_t stop = drv_pump_stop(); /* 关断结果。 */
  ESP_LOGE(TAG, "sweep=%s stop=%s", esp_err_to_name(err), esp_err_to_name(stop));
  vTaskDelete(NULL);
}

/**
 * @brief 上电仅启动台架测试。
 * @return 无返回值。
 * @note 原应用入口不参与本次构建。
 */
void app_main(void)
{
  if (xTaskCreatePinnedToCore(sweep_task, TAG, 6144, NULL, 5, NULL, 1) != pdPASS)
  {
    ESP_LOGE(TAG, "task creation failed");
  }
}
#endif
