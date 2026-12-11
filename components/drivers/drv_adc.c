/**
 * @file drv_adc.c
 * @brief 唯一ADC1驱动、多次采样校准及电流/NTC诊断。
 * @author zhang
 * @date 2026-12-09
 */
#include "drv_adc.h"
#include "board_ntc_table.h"
#include <math.h>
#include <limits.h>
#include <stdatomic.h>
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_log.h"

_Static_assert(BOARD_ADC_BITWIDTH_BITS == 12 && BOARD_ADC_ATTENUATION_DB == 12,
  "ADC configuration must match the explicit SDK enums");
_Static_assert(BOARD_ADC_FILTER_SAMPLES >= 3 && BOARD_ADC_FILTER_SAMPLES <= BOARD_ADC_MAX_SAMPLES,
  "Invalid trimmed mean sample count");

static SemaphoreHandle_t s_mutex;             /* ADC1及校准句柄互斥，启动阶段创建。 */
static atomic_bool s_ready;                   /* 跨核发布资源就绪状态。 */
static esp_err_t s_cali_error[DRV_ADC_COUNT]; /* 各通道校准创建结果。 */
static drv_adc_snapshot_t s_latest;           /* 最近一轮完整采样。 */
static portMUX_TYPE s_snapshot_lock = portMUX_INITIALIZER_UNLOCKED; /* 快照复制临界区。 */
static adc_oneshot_unit_handle_t s_unit;        /* 唯一ADC1实例，泵反馈也经此驱动读取。 */
static adc_cali_handle_t s_cali[DRV_ADC_COUNT]; /* 每路独立Curve Fitting句柄。 */
static const adc_channel_t s_channels[DRV_ADC_COUNT] = { BOARD_ADC_PUMP_CURRENT_CHANNEL,
  BOARD_ADC_PUMP_TEMP_CHANNEL, BOARD_ADC_SOL_CURRENT_CHANNEL,
  BOARD_ADC_SOL_TEMP_CHANNEL }; /* BSP逻辑通道映射。 */

/**
 * @brief 在任务上下文获取ADC访问锁。
 * @return true成功，false未初始化或锁等待超时。
 * @note 使用有界等待，不允许ISR调用。
 */
static bool lock(void)
{
  return s_mutex && xSemaphoreTake(s_mutex, pdMS_TO_TICKS(BOARD_ADC_LOCK_TIMEOUT_MS) + 1) == pdTRUE;
}

/**
 * @brief 判断通道是否为NTC温度输入。
 * @param[in] channel 逻辑通道。
 * @return true温度输入，false电流输入。
 * @note 调用方先校验通道编号。
 */
static bool is_ntc(drv_adc_channel_t channel)
{
  return channel == DRV_ADC_PUMP_TEMP || channel == DRV_ADC_SOL_TEMP;
}

/**
 * @brief 初始化无效结果，避免错误路径保留旧工程值。
 * @param[out] out 结果。
 * @return 无返回值。
 * @note 失败时raw/mV为-1，工程值为NAN。
 */
static void empty_sample(drv_adc_sample_t *out)
{
  *out = (drv_adc_sample_t){ .raw = -1,
    .raw_min = -1,
    .raw_max = -1,
    .mv = -1,
    .current_ma = NAN,
    .temperature_c = NAN,
    .error = ESP_ERR_INVALID_STATE,
    .calibration_error = ESP_ERR_INVALID_STATE,
    .parameters_verified = BOARD_ADC_PARAMETERS_VERIFIED };
}

/**
 * @brief 使用原理图参数换算工程值，报告开短路、量程及临时过温告警。
 * @param[in] channel 逻辑通道。
 * @param[in,out] out 已滤波校准电压结果。
 * @return 无返回值。
 * @note NTC位于分压上侧，阈值只诊断，不改变执行器策略。
 */
static void convert(drv_adc_channel_t channel, drv_adc_sample_t *out)
{
  if (is_ntc(channel))
  {
    if (out->mv <= BOARD_ADC_NTC_OPEN_MV)
    {
      out->faults |= DRV_ADC_FAULT_NTC_OPEN;
    }
    if (out->mv >= BOARD_ADC_NTC_SHORT_MV)
    {
      out->faults |= DRV_ADC_FAULT_NTC_SHORT;
    }
    if (out->faults)
    {
      return;
    }
    float resistance = BOARD_ADC_NTC_PULLDOWN_OHM * (BOARD_ADC_NTC_SUPPLY_MV - out->mv) /
      out->mv; /* 上侧NTC阻值。 */
    if (!isfinite(resistance) || resistance <= 0.0f)
    {
      out->faults |= DRV_ADC_FAULT_CONVERSION;
      return;
    }
    if (resistance > BOARD_ADC_NTC_RESISTANCE_OHM[0] ||
      resistance < BOARD_ADC_NTC_RESISTANCE_OHM[BOARD_ADC_NTC_TABLE_COUNT - 1])
    {
      out->faults |= DRV_ADC_FAULT_RANGE;
      return;
    }
    /* 按规格书中心值线性插值，不外推、不将超范围温度钳位为端点。 */
    out->temperature_c = BOARD_ADC_NTC_MAX_C;
    for (unsigned i = 0; i + 1 < BOARD_ADC_NTC_TABLE_COUNT; ++i)
    {
      float upper = BOARD_ADC_NTC_RESISTANCE_OHM[i];     /* 低温端阻值Ω。 */
      float lower = BOARD_ADC_NTC_RESISTANCE_OHM[i + 1]; /* 高温端阻值Ω。 */
      if (resistance >= lower)
      {
        out->temperature_c =
          BOARD_ADC_NTC_MIN_C + (float)i + (upper - resistance) / (upper - lower);
        break;
      }
    }
    if (!isfinite(out->temperature_c) || out->temperature_c < BOARD_ADC_NTC_MIN_C ||
      out->temperature_c > BOARD_ADC_NTC_MAX_C)
    {
      out->faults |= DRV_ADC_FAULT_RANGE;
      return;
    }
    out->value_valid = true;
    float limit = BOARD_ADC_PUMP_TEMP_LIMIT_C; /* 当前通道候选温度阈值。 */
    if (channel == DRV_ADC_SOL_TEMP)
    {
      limit = BOARD_ADC_SOL_TEMP_LIMIT_C;
    }
    if (out->temperature_c >= limit)
    {
      out->faults |= DRV_ADC_FAULT_OVERTEMP;
    }
  }
  else
  {
    float gain = BOARD_ADC_PUMP_GAIN;        /* 电流放大倍数。 */
    float shunt = BOARD_ADC_PUMP_SHUNT_MOHM; /* 采样电阻mΩ。 */
    float zero = BOARD_ADC_PUMP_ZERO_MV;     /* 板级零点补偿mV。 */
    if (channel == DRV_ADC_SOL_CURRENT)
    {
      gain = BOARD_ADC_SOL_GAIN;
      shunt = BOARD_ADC_SOL_SHUNT_MOHM;
      zero = BOARD_ADC_SOL_ZERO_MV;
    }
    float corrected = out->mv - zero; /* 零点修正后的输入mV。 */
    if (corrected < 0.0f)
    {
      corrected = 0.0f;
    }
    out->current_ma = corrected * 1000.0f / (gain * shunt);
    if (!isfinite(out->current_ma) ||
      (channel == DRV_ADC_SOL_CURRENT && out->current_ma > BOARD_ADC_SOL_MAX_MA))
    {
      out->faults |= DRV_ADC_FAULT_RANGE;
    }
    out->value_valid = out->faults == 0;
  }
}

/**
 * @brief 从真实ADC后端取得一次原始值并独立执行校准。
 * @param[in] channel 逻辑通道。
 * @param[out] raw 原始码。
 * @param[out] mv 校准mV。
 * @param[out] cal 校准错误码。
 * @return 原始读取结果，不将校准失败混为采样失败。
 * @note 调用方已持有ADC锁。
 */
static esp_err_t read_one(drv_adc_channel_t channel, int *raw, int *mv, esp_err_t *cal)
{
  esp_err_t err = adc_oneshot_read(s_unit, s_channels[channel], raw); /* SDK读取结果。 */
  if (err != ESP_OK)
  {
    return err;
  }
  *cal = s_cali_error[channel];
  if (*cal == ESP_OK)
  {
    *cal = adc_cali_raw_to_voltage(s_cali[channel], *raw, mv);
  }
  return ESP_OK;
}

/**
 * @brief 多次读取并分别对raw和校准mV去一个最大最小值后平均。
 * @param[in] channel 逻辑通道。
 * @param[in] samples 子样本数。
 * @param[out] out 结果。
 * @return 采样、校准或诊断结果。
 * @note 任一子样本量程异常均保留，避免滤波隐藏故障。
 */
static esp_err_t sample_locked(drv_adc_channel_t channel, uint16_t samples, drv_adc_sample_t *out)
{
  int64_t raw_sum = 0, mv_sum = 0;          /* 两种量分别求和，不使用raw比例估算电压。 */
  int raw_min = INT_MAX, raw_max = INT_MIN; /* 原始子样本极值。 */
  int mv_min = INT_MAX, mv_max = INT_MIN;   /* 电压子样本极值。 */
  bool calibrated = true;                   /* 全部子样本校准是否成功。 */
  out->acquired_us = esp_timer_get_time();
  out->calibration_error = s_cali_error[channel];
  out->calibration_ready = out->calibration_error == ESP_OK;
  for (unsigned i = 0; i < samples; ++i)
  {
    int raw = -1, mv = -1;                              /* 单次原始值及校准电压。 */
    esp_err_t cal = ESP_OK;                             /* 本次校准结果。 */
    esp_err_t err = read_one(channel, &raw, &mv, &cal); /* 本次采样结果。 */
    if (err != ESP_OK)
    {
      out->faults |= DRV_ADC_FAULT_READ;
      out->error = err;
      return err;
    }
    if (raw < 0 || raw > BOARD_ADC_RAW_MAX)
    {
      out->faults |= DRV_ADC_FAULT_RANGE;
      out->error = ESP_FAIL;
      return out->error;
    }
    ++out->samples;
    raw_sum += raw;
    if (raw < raw_min)
    {
      raw_min = raw;
    }
    if (raw > raw_max)
    {
      raw_max = raw;
    }
    if (raw >= BOARD_ADC_SATURATION_RAW)
    {
      out->faults |= DRV_ADC_FAULT_RANGE;
      if (is_ntc(channel))
      {
        out->faults |= DRV_ADC_FAULT_NTC_SHORT;
      }
    }
    if (is_ntc(channel) && raw <= BOARD_ADC_NTC_OPEN_RAW)
    {
      out->faults |= DRV_ADC_FAULT_NTC_OPEN;
    }
    if (cal != ESP_OK)
    {
      calibrated = false;
      out->calibration_error = cal;
      out->faults |= DRV_ADC_FAULT_CALIBRATION;
      continue;
    }
    if (mv < 0 || mv > BOARD_ADC_MAX_MV)
    {
      out->faults |= DRV_ADC_FAULT_RANGE;
    }
    mv_sum += mv;
    if (mv < mv_min)
    {
      mv_min = mv;
    }
    if (mv > mv_max)
    {
      mv_max = mv;
    }
  }
  out->raw = (int)((raw_sum - raw_min - raw_max + (samples - 2) / 2) / (samples - 2));
  out->raw_min = raw_min;
  out->raw_max = raw_max;
  out->raw_valid = true;
  if (!calibrated)
  {
    out->error = out->calibration_error;
    return out->error;
  }
  out->mv = (int)((mv_sum - mv_min - mv_max + (samples - 2) / 2) / (samples - 2));
  out->voltage_valid = !(out->faults & DRV_ADC_FAULT_RANGE);
  convert(channel, out);
  out->error = ESP_OK;
  if (out->faults)
  {
    out->error = ESP_FAIL;
  }
  return out->error;
}

/**
 * @brief 建立ADC1和四路Curve Fitting校准，校准失败仍保留raw采集。
 * @return ESP_OK为ADC配置成功，其他值表示资源/硬件配置失败。
 * @note 启动阶段先于任务调用；部分校准失败由read输出错误和有效标志。
 */
esp_err_t drv_adc_init(void)
{
  if (!s_mutex)
  {
    s_mutex = xSemaphoreCreateMutex();
    if (!s_mutex)
    {
      return ESP_ERR_NO_MEM;
    }
  }
  if (!lock())
  {
    return ESP_ERR_TIMEOUT;
  }
  if (s_ready)
  {
    xSemaphoreGive(s_mutex);
    return ESP_OK;
  }
  esp_err_t err = ESP_ERR_NOT_SUPPORTED; /* 真实后端初始化结果。 */
  if (s_unit)
  {
    /* 上次配置失败后的清理失败时，不覆盖仍被占用的句柄。 */
    xSemaphoreGive(s_mutex);
    return ESP_ERR_INVALID_STATE;
  }
  adc_oneshot_unit_init_cfg_t unit = { .unit_id = ADC_UNIT_1 }; /* 唯一ADC1单元配置。 */
  err = adc_oneshot_new_unit(&unit, &s_unit);
  if (err == ESP_OK)
  {
    adc_oneshot_chan_cfg_t config = { .bitwidth = ADC_BITWIDTH_12,
      .atten = ADC_ATTEN_DB_12 }; /* 用户要求的12位及12dB。 */
    for (unsigned i = 0; i < DRV_ADC_COUNT; ++i)
    {
      err = adc_oneshot_config_channel(s_unit, s_channels[i], &config);
      if (err != ESP_OK)
      {
        break;
      }
    }
  }
  if (err != ESP_OK && s_unit)
  {
    esp_err_t cleanup = adc_oneshot_del_unit(s_unit); /* 配置失败后的清理结果。 */
    if (cleanup == ESP_OK)
    {
      s_unit = NULL;
    }
    else
    {
      ESP_LOGE("adc", "ADC1 cleanup failed: %s", esp_err_to_name(cleanup));
    }
  }
  if (err == ESP_OK)
  {
    for (unsigned i = 0; i < DRV_ADC_COUNT; ++i)
    {
      s_cali_error[i] = ESP_ERR_NOT_SUPPORTED;
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
      adc_cali_curve_fitting_config_t cal = { .unit_id = ADC_UNIT_1,
        .chan = s_channels[i],
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12 }; /* 单通道Curve Fitting参数。 */
      s_cali_error[i] = adc_cali_create_scheme_curve_fitting(&cal, &s_cali[i]);
#endif
      ESP_LOGI("adc", "ADC1 channel=%d curve_fitting=%s; raw remains available on failure",
        (int)s_channels[i], esp_err_to_name(s_cali_error[i]));
    }
  }
  s_ready = err == ESP_OK;
  xSemaphoreGive(s_mutex);
  return err;
}

/**
 * @brief 查询ADC资源是否已初始化，不创建或访问硬件资源。
 * @return true表示资源就绪，false表示尚未成功初始化。
 * @note 支持跨核查询；就绪不代表校准成功或硬件参数已验证。
 */
bool drv_adc_is_ready(void)
{
  return atomic_load(&s_ready);
}

/**
 * @brief 获取有界ADC锁并读取一路完整结果。
 * @param[in] channel 逻辑通道。
 * @param[in] samples 子样本数。
 * @param[out] out 完整结果。
 * @return ESP_OK或采样/校准/诊断错误。
 * @note 不隐式创建ADC；需先在启动阶段初始化。
 */
esp_err_t drv_adc_read(drv_adc_channel_t channel, uint16_t samples, drv_adc_sample_t *out)
{
  if (!out)
  {
    return ESP_ERR_INVALID_ARG;
  }
  empty_sample(out);
  if ((unsigned)channel >= DRV_ADC_COUNT || samples < 3 || samples > BOARD_ADC_MAX_SAMPLES)
  {
    out->error = ESP_ERR_INVALID_ARG;
    return out->error;
  }
  if (!s_ready)
  {
    return out->error;
  }
  if (!lock())
  {
    out->error = ESP_ERR_TIMEOUT;
    out->faults = DRV_ADC_FAULT_READ;
    return out->error;
  }
  esp_err_t err = sample_locked(channel, samples, out); /* 全部子样本采集和换算结果。 */
  xSemaphoreGive(s_mutex);
  return err;
}

/**
 * @brief 采集四路独立结果并发布快照，单路失败不影响其余路读取。
 * @param[out] out 本轮结果。
 * @return 首个失败码或ESP_OK。
 * @note 仅Core1采集任务调用，单路即时读取不改变此快照。
 */
esp_err_t drv_adc_read_all(drv_adc_snapshot_t *out)
{
  if (!out)
  {
    return ESP_ERR_INVALID_ARG;
  }
  *out = (drv_adc_snapshot_t){ 0 };
  esp_err_t first = ESP_OK; /* 本轮首个错误。 */
  for (unsigned i = 0; i < DRV_ADC_COUNT; ++i)
  {
    esp_err_t err = drv_adc_read(i, BOARD_ADC_FILTER_SAMPLES, &out->channel[i]); /* 本路结果。 */
    if (first == ESP_OK && err != ESP_OK)
    {
      first = err;
    }
  }
  out->published_us = esp_timer_get_time();
  portENTER_CRITICAL(&s_snapshot_lock);
  out->sequence = s_latest.sequence + 1;
  s_latest = *out;
  portEXIT_CRITICAL(&s_snapshot_lock);
  return first;
}

/**
 * @brief 复制最近一轮结果，未完成过采样时返回状态错误。
 * @param[out] out 快照。
 * @return ESP_OK成功，参数或状态错误返回对应错误码。
 * @note 不刷新时间戳，使用者需按自己的期限检查新鲜度。
 */
esp_err_t drv_adc_get_snapshot(drv_adc_snapshot_t *out)
{
  if (!out)
  {
    return ESP_ERR_INVALID_ARG;
  }
  portENTER_CRITICAL(&s_snapshot_lock);
  *out = s_latest;
  portEXIT_CRITICAL(&s_snapshot_lock);
  if (!out->sequence)
  {
    return ESP_ERR_INVALID_STATE;
  }
  return ESP_OK;
}
