/**
 * @file adc_service.c
 * @brief 周期采集与诊断展示，保留现有泵保护联调策略。
 * @author zhang
 * @date 2026-12-09
 */
#include "adc_service.h"
#include "drv_adc.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "fault_report.h"

static int64_t s_retry_us, s_log_us; /* 初始化重试及日志输出期限。 */
static bool s_ready;                 /* ADC资源配置就绪，校准有效性按每通道判断。 */
static const char *s_names[DRV_ADC_COUNT] = { "Pump_ADC", "Temp_P_ADC", "SOL_ADC", "Temp_SOL_ADC" }; /* 对应原理图信号名。 */

/**
 * @brief 将本轮ADC诊断映射为协议故障，失败样本不清除既有电气症状。
 * @param[in] channel 逻辑通道。
 * @param[in] sample 本轮平均及诊断结果。
 * @return 无返回值。
 * @note 有效温度才能发生或恢复过温；不改变泵阀控制策略。
 */
static void report_adc(unsigned channel, const drv_adc_sample_t *sample)
{
  static const fault_report_code_t invalid_codes[DRV_ADC_COUNT] = { REPORT_PUMP_CURRENT_INVALID,
    REPORT_PUMP_TEMP_INVALID, REPORT_VALVE_CURRENT_INVALID,
    REPORT_VALVE_TEMP_INVALID }; /* 四路采集不可用的协议码。 */
  bool ntc = channel == DRV_ADC_PUMP_TEMP || channel == DRV_ADC_SOL_TEMP; /* 温度输入。 */
  bool failed = !sample->raw_valid || !sample->calibration_ready ||
    (sample->faults &
      (DRV_ADC_FAULT_READ | DRV_ADC_FAULT_CALIBRATION |
        DRV_ADC_FAULT_CONVERSION)); /* 无可信采样/换算依据。 */
  if (!ntc)
  {
    fault_report_set(invalid_codes[channel], 0, failed || !sample->value_valid);
    return;
  }
  fault_report_set(invalid_codes[channel], 0, failed);
  if (failed)
  {
    return;
  }
  bool pump = channel == DRV_ADC_PUMP_TEMP;                 /* 选择泵或公共阀温度点。 */
  fault_report_code_t open_code = REPORT_VALVE_NTC_OPEN;    /* 开路症状码。 */
  fault_report_code_t short_code = REPORT_VALVE_NTC_SHORT;  /* 短路症状码。 */
  fault_report_code_t range_code = REPORT_VALVE_TEMP_RANGE; /* 阻温范围码。 */
  fault_report_code_t hot_code = REPORT_VALVE_HOT;          /* 有效温度过温码。 */
  if (pump)
  {
    open_code = REPORT_PUMP_NTC_OPEN;
    short_code = REPORT_PUMP_NTC_SHORT;
    range_code = REPORT_PUMP_TEMP_RANGE;
    hot_code = REPORT_PUMP_HOT;
  }
  bool open = (sample->faults & DRV_ADC_FAULT_NTC_OPEN) != 0;     /* 开路样诊断。 */
  bool shorted = (sample->faults & DRV_ADC_FAULT_NTC_SHORT) != 0; /* 短路样诊断。 */
  fault_report_set(open_code, 0, open);
  fault_report_set(short_code, 0, shorted);
  fault_report_set(
    range_code, 0, !open && !shorted && ((sample->faults & DRV_ADC_FAULT_RANGE) != 0));
  if (sample->value_valid)
  {
    fault_report_set(hot_code, 0, (sample->faults & DRV_ADC_FAULT_OVERTEMP) != 0);
  }
}

/**
 * @brief 统一建立ADC资源，并设置失败重试期限。
 * @return ESP_OK表示就绪，其他值表示资源初始化失败。
 * @note 启动阶段先调用；之后仅由ADC采集任务重试，不与其他调用者并发。
 */
esp_err_t adc_service_init(void)
{
  if (s_ready)
  {
    return ESP_OK;
  }
  esp_err_t err = drv_adc_init(); /* 唯一生产初始化调用点。 */
  s_retry_us = esp_timer_get_time() + 1000000;
  s_ready = err == ESP_OK;
  if (!s_ready)
  {
    fault_report_set(REPORT_PUMP_CURRENT_INVALID, 0, true);
    fault_report_set(REPORT_VALVE_CURRENT_INVALID, 0, true);
    fault_report_set(REPORT_PUMP_TEMP_INVALID, 0, true);
    fault_report_set(REPORT_VALVE_TEMP_INVALID, 0, true);
  }
  return err;
}

/**
 * @brief 初始化并采集四路结果，每10秒输出本轮平均值及故障位。
 * @return 无返回值。
 * @note 未校准/故障值通过有效位及错误明确标识，不触发功率控制。
 */
void adc_service_poll(void)
{
  int64_t now = esp_timer_get_time(); /* 当前调度时间。 */
  if (!s_ready)
  {
    if (now < s_retry_us)
    {
      return;
    }
    esp_err_t err = adc_service_init(); /* 仅通过统一入口重试。 */
    if (err != ESP_OK)
    {
      ESP_LOGW("adc", "ADC1 init=%s", esp_err_to_name(err));
      return;
    }
  }
  drv_adc_snapshot_t snapshot; /* 本轮四通道快照。 */
  (void)drv_adc_read_all(&snapshot);
  for (unsigned i = 0; i < DRV_ADC_COUNT; ++i)
  {
    report_adc(i, &snapshot.channel[i]);
  }
  if (now < s_log_us)
  {
    return;
  }
  s_log_us = now + (int64_t)BOARD_ADC_LOG_PERIOD_MS * 1000;
  
#if 0
  for (unsigned i = 0; i < DRV_ADC_COUNT; ++i)
  {
    const drv_adc_sample_t *sample = &snapshot.channel[i]; /* 当前通道独立结果。 */
    if (i == DRV_ADC_PUMP_TEMP || i == DRV_ADC_SOL_TEMP)
    {
      ESP_LOGI("adc", "channel=%s,avg_adc=%d,avg_mv=%d, temp_C=%.2f faults=0x%lx", s_names[i],
        sample->raw, sample->mv, sample->temperature_c, (unsigned long)sample->faults);
    }
    else
    {
      ESP_LOGI("adc", "channel=%s, avg_adc=%d, avg_mv=%d, avg_mA=%.2f, faults=0x%lx", s_names[i],
        sample->raw, sample->mv, sample->current_ma, (unsigned long)sample->faults);
    }
  }
#endif
}
