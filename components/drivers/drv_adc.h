/**
 * @file drv_adc.h
 * @brief ADC接口声明。
 * @author zhang
 * @date 2026-12-08
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
/* 保持既有引脚引用兼容，数值统一在本驱动头文件定义。 */
#define DRV_ADC_PUMP_CURRENT_GPIO BOARD_ADC_PUMP_CURRENT_GPIO
#define DRV_ADC_PUMP_TEMP_GPIO BOARD_ADC_PUMP_TEMP_GPIO
#define DRV_ADC_SOL_CURRENT_GPIO BOARD_ADC_SOL_CURRENT_GPIO
#define DRV_ADC_SOL_TEMP_GPIO BOARD_ADC_SOL_TEMP_GPIO


/* 本驱动统一维护的硬件映射与参数；保留原有参数名及验证状态。 */
/* 用户确认的GPIO和ADC1通道。 */
#define BOARD_ADC_PUMP_CURRENT_GPIO 3
#define BOARD_ADC_PUMP_TEMP_GPIO 6
#define BOARD_ADC_SOL_CURRENT_GPIO 7
#define BOARD_ADC_SOL_TEMP_GPIO 5
#define BOARD_ADC_PUMP_CURRENT_CHANNEL 2
#define BOARD_ADC_PUMP_TEMP_CHANNEL 5
#define BOARD_ADC_SOL_CURRENT_CHANNEL 6
#define BOARD_ADC_SOL_TEMP_CHANNEL 4
/* 用户指定12位/12dB；衰减与位宽枚举在驱动中显式对应。 */
#define BOARD_ADC_BITWIDTH_BITS 12
#define BOARD_ADC_ATTENUATION_DB 12
#define BOARD_ADC_RAW_MAX 4095
/* 候选近满量程诊断，S3在12dB的标称上限约3100mV，需板级验证。 */
#define BOARD_ADC_SATURATION_RAW 4079
#define BOARD_ADC_MAX_MV 3100
/* 软件滤波及互斥时限，不是硬件保护阈值。 */
/* 每通道采10次，去掉最大、最小值后使用剩余8次求平均。 */
#define BOARD_ADC_FILTER_SAMPLES 10
#define BOARD_ADC_MAX_SAMPLES 64
#define BOARD_ADC_LOCK_TIMEOUT_MS 20
#define BOARD_ADC_LOG_PERIOD_MS 10000
/* 第7页Rs1=2.2Ω，U11增益1+100k/10k=11。 */
#define BOARD_ADC_PUMP_SHUNT_MOHM 2200.0f
#define BOARD_ADC_PUMP_GAIN 11.0f
/* 第5页Rs2=0.1Ω，U9增益1+15k/1k=16，图纸注明2A以内。 */
#define BOARD_ADC_SOL_SHUNT_MOHM 100.0f
#define BOARD_ADC_SOL_GAIN 16.0f
#define BOARD_ADC_SOL_MAX_MA 2000.0f
/* 零点未经实测，暂不补偿运放失调。 */
#define BOARD_ADC_PUMP_ZERO_MV 0.0f
#define BOARD_ADC_SOL_ZERO_MV 0.0f
/* MF52B规格书阻温表见board_ntc_table.h；实装待确认。 */
#define BOARD_ADC_NTC_R25_OHM 10000.0f
#define BOARD_ADC_NTC_BETA_K 3950.0f
#define BOARD_ADC_NTC_PULLDOWN_OHM 10000.0f
/* NTC上侧3.3V、下侧10k；需按实际电源电压修正。 */
#define BOARD_ADC_NTC_SUPPLY_MV 3300.0f
/* 用户授权暂定阈值：低为NTC开路，高为短路，后续按实测调整。 */
#define BOARD_ADC_NTC_OPEN_MV 50
#define BOARD_ADC_NTC_OPEN_RAW 16
#define BOARD_ADC_NTC_SHORT_MV 3000
/* 临时温度诊断范围及报警阈值，不据此改变泵阀关断策略。 */
#define BOARD_ADC_NTC_MIN_C 0.0f
#define BOARD_ADC_NTC_MAX_C 80.0f
#define BOARD_ADC_PUMP_TEMP_LIMIT_C 60.0f
#define BOARD_ADC_SOL_TEMP_LIMIT_C 60.0f
/* 只说明ADC换算及阈值尚未实机验证，不改变板卡资格。 */
#define BOARD_ADC_PARAMETERS_VERIFIED false


typedef enum
{
  DRV_ADC_PUMP_CURRENT,
  DRV_ADC_PUMP_TEMP,
  DRV_ADC_SOL_CURRENT,
  DRV_ADC_SOL_TEMP,
  DRV_ADC_COUNT
} drv_adc_channel_t;

typedef enum
{
  DRV_ADC_FAULT_READ = 1U << 0,
  DRV_ADC_FAULT_CALIBRATION = 1U << 1,
  DRV_ADC_FAULT_RANGE = 1U << 2,
  DRV_ADC_FAULT_NTC_OPEN = 1U << 3,
  DRV_ADC_FAULT_NTC_SHORT = 1U << 4,
  DRV_ADC_FAULT_OVERTEMP = 1U << 5,
  DRV_ADC_FAULT_CONVERSION = 1U << 6
} drv_adc_fault_t;

typedef struct
{
  int raw, raw_min, raw_max;       /* 去极值平均原始码及全部子样本极值。 */
  int mv;                          /* 子样本校准后去极值平均mV，失败为-1。 */
  float current_ma, temperature_c; /* 工程值，无效或不适用时为NAN。 */
  uint16_t samples;                /* 成功采样次数，不足指定数量时不发布有效结果。 */
  bool raw_valid, voltage_valid, value_valid, calibration_ready; /* 各层独立有效标志。 */
  bool parameters_verified;                                      /* BSP换算参数及阈值是否已验证。 */
  uint32_t faults;                                               /* 可同时存在的异常位集合。 */
  esp_err_t error, calibration_error;                            /* 操作及校准创建/换算结果。 */
  int64_t acquired_us;                                           /* 采样开始时间，微秒。 */
} drv_adc_sample_t;

typedef struct
{
  drv_adc_sample_t channel[DRV_ADC_COUNT]; /* 四通道独立结果，允许部分失败。 */
  uint32_t sequence;                       /* 完整采样轮次编号。 */
  int64_t published_us;                    /* 采样轮次完成时间。 */
} drv_adc_snapshot_t;

/**
 * @brief 建立唯一ADC1 Oneshot及四路Curve Fitting校准。
 * @return 硬件通道可读返回ESP_OK，资源配置失败返回SDK错误码。
 * @note 生产代码仅由adc_service_init统一调用；校准失败仍保留raw，由read明确报告。
 */
esp_err_t drv_adc_init(void);
/**
 * @brief 查询ADC资源初始化状态，不触发初始化。
 * @return true表示资源就绪，false表示尚未成功初始化。
 * @note 支持跨核查询，不代表各通道校准或板级参数验证通过。
 */
bool drv_adc_is_ready(void);
/**
 * @brief 采集一路多次raw和校准mV，滤波并换算电流或NTC温度。
 * @param[in] channel 逻辑通道。
 * @param[in] samples 子样本数，3..BOARD_ADC_MAX_SAMPLES。
 * @param[out] out 结果，失败也清除有效标志。
 * @return ESP_OK为正常结果，非零为采样/校准/诊断错误。
 * @note 任务上下文有界互斥，不控制泵阀。
 */
esp_err_t drv_adc_read(drv_adc_channel_t channel, uint16_t samples, drv_adc_sample_t *out);
/**
 * @brief 依次采集并发布四路独立结果，一路失败不阻止其余采集。
 * @param[out] out 四路快照。
 * @return 首个失败码，全部成功为ESP_OK。
 * @note 只由Core1采集任务调用，非同时采样。
 */
esp_err_t drv_adc_read_all(drv_adc_snapshot_t *out);
/**
 * @brief 复制最近一次完整采集轮次的快照。
 * @param[out] out 快照。
 * @return ESP_OK成功，无快照返回ESP_ERR_INVALID_STATE。
 * @note 不更新原始时间戳，不访问ADC硬件。
 */
esp_err_t drv_adc_get_snapshot(drv_adc_snapshot_t *out);
