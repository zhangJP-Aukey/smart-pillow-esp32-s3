/**
 * @file drv_pump.h
 * @brief 泵接口声明。
 * @author zhang
 * @date 2026-12-08
 */
#pragma once

#include "board_init.h"

/* 1：上电仅扫频，0：恢复原应用。 */
#define BOARD_PUMP_SWEEP_ENABLED 0

#define BOARD_SWEEP_MIN_HZ 19500U
#define BOARD_SWEEP_MAX_HZ 21500U
#define BOARD_SWEEP_STEP_HZ 80U
#define BOARD_SWEEP_DWELL_MS 5000U
#define BOARD_SWEEP_SAMPLE_MS 20U
#define BOARD_SWEEP_LOG_MS 500U

/* 本驱动统一维护的硬件映射与参数；保留原有参数名及验证状态。 */
/* 用户指定的波形测试目标；不表示压电泵工作点已经过实机验证。
   扫描气泵电流最大时的工作频率为 20,242.91 Hz（约 20.24 kHz）
   两轮测试的电流峰值均出现在 20.24 kHz，两轮峰值平均电流为 54.952 mA。
   建议将气泵工作频率设为：20240
   对应 MCPWM 参数：
  - 分辨率：10 MHz        ---自动计算
  - PWM 周期：494 ticks   ---自动计算
  - 半周期：247 ticks     ---自动计算
  - 死区：20 ticks（2 µs）

*/
#define BOARD_PUMP_FREQUENCY_HZ 20240 //20000U
/* 沿用 10 MHz 计时分辨率；20 kHz 对应 500 tick，每半周期 250 tick。 */
#define BOARD_PUMP_RESOLUTION_HZ 10000000U
/* 驱动明确使用 ADC_BITWIDTH_12，原始码范围为 0..4095。 */
#define BOARD_PUMP_ADC_MAX_RAW 4095
/* V0.0.4 第 7 页：NTC 接 3.3 V，R101 下拉，温度升高时采样电压升高。 */
#define BOARD_PUMP_TEMPERATURE_HOT_ABOVE true
/* 用户指定此次仅测上电自动充气，跳过电流及温度 ADC。 */
#define BOARD_PUMP_SKIP_ADC_MONITORING true
/* 用户明确授权：临时放行候选泵阀，不修改 BOARD_CANDIDATE 或各验证标志。 */
#define BOARD_POWER_BRINGUP_ENABLED true
/* 用户指定 2 us 硬件死区；尚未经本板门极波形验证。 */
#define BOARD_PUMP_DEADTIME_NS 2000U
/* 联调候选：升压使能后等待 100 ms；不代表已测得母线稳定。 */
#define BOARD_PUMP_POWER_SETTLE_MS 100U
/* 联调软件轮询期限：超过 100 ms 未推进时进入故障关断。 */
#define BOARD_PUMP_POLL_TIMEOUT_MS 100U
/* Boost_EN 同时驱动辅助泵；本次放行包含该共用输出。 */
#define BOARD_PUMP_AUXILIARY_ALLOWED true

/* Matrix Airbag Pillow V0.0.4 schematic. Edit physical pins here. */
#define DRV_PUMP_L_PWM_GPIO 39
#define DRV_PUMP_L_PWM_N_GPIO 48
#define DRV_PUMP_R_PWM_GPIO 38
#define DRV_PUMP_R_PWM_N_GPIO 47
#define DRV_PUMP_BOOST_EN_GPIO 45
#define DRV_PUMP_VRM_PWM_GPIO 11

/* Pump electrical parameters are provided by this driver. Zero means not characterized,
 * never a request to select an assumed safe value. ADC limits are measured
 * raw codes at the specified attenuation, NOT mA or degrees Celsius. */
typedef struct
{
  board_validation_t validation; /* validation：校验。 */
  uint32_t frequency_hz, resolution_hz,
    deadtime_ns; /* frequency_hz：频率 赫兹；resolution_hz：分辨率 赫兹；deadtime_ns：死区 纳秒。 */
  int mcpwm_group; /* mcpwm_group：mcpwm group。 */
  int high_gpio[2], low_gpio[2],
    boost_gpio; /* high_gpio：高侧 GPIO；low_gpio：低侧 GPIO；boost_gpio：升压 GPIO。 */
  int adc_unit, current_channel, temperature_channel,
    adc_attenuation; /* adc_unit：ADC unit；current_channel：当前 通道；temperature_channel：温度
                        通道；adc_attenuation：ADC attenuation。 */
  int adc_max_raw,
    current_trip_raw; /* adc_max_raw：ADC 最大 原始值；current_trip_raw：当前 触发 原始值。 */
  int temperature_valid_min_raw, temperature_valid_max_raw,
    temperature_trip_raw;       /* temperature_valid_min_raw：温度 有效标志 最小
                                   原始值；temperature_valid_max_raw：温度 有效标志 最大
                                   原始值；temperature_trip_raw：温度 触发 原始值。 */
  bool temperature_hot_above;   /* temperature_hot_above：温度 hot above。 */
  bool skip_adc_monitoring;     /* 仅供明确授权的联调：不初始化、采集或判断电流温度 ADC。 */
  bool allow_unverified_test;   /* 临时联调许可，允许候选硬件但不代表硬件已验证。 */
  uint32_t power_settle_ms;     /* 供电稳定时间，单位毫秒。 */
  uint32_t feedback_timeout_ms; /* 反馈轮询期限，单位毫秒。 */
  bool timing_verified, adc_limits_verified,
    power_sequence_verified; /* timing_verified：时序 已验证；adc_limits_verified：ADC 限制集合
                                已验证；power_sequence_verified：功率 序号 已验证。 */
  bool auxiliary_pump_shared,
    auxiliary_pump_allowed; /* auxiliary_pump_shared：辅助 泵 shared；auxiliary_pump_allowed：辅助
                               泵 允许标志。 */
} drv_pump_config_t;

typedef enum
{
  DRV_PUMP_UNINITIALIZED,
  DRV_PUMP_INHIBITED,
  DRV_PUMP_STOPPED,
  DRV_PUMP_STARTING,
  DRV_PUMP_RUNNING,
  DRV_PUMP_FAULT
} drv_pump_state_t;

typedef enum
{
  DRV_PUMP_FAULT_NONE = 0,
  DRV_PUMP_FAULT_OVERCURRENT = 1U << 0,
  DRV_PUMP_FAULT_OVERTEMPERATURE = 1U << 1,
  DRV_PUMP_FAULT_FEEDBACK = 1U << 2,
  DRV_PUMP_FAULT_FEEDBACK_TIMEOUT = 1U << 3,
  /* 位 4 保留，单路超时由调压所有者报告。 */
  DRV_PUMP_FAULT_BACKEND = 1U << 5,
  DRV_PUMP_FAULT_EXTERNAL = 1U << 6,
  DRV_PUMP_FAULT_INHIBITED = 1U << 7
} drv_pump_fault_t;

typedef struct
{
  int current_raw, temperature_raw; /* current_raw：当前 原始值；temperature_raw：温度 原始值。 */
  int64_t timestamp_us;             /* timestamp_us：时间戳 微秒。 */
} drv_pump_feedback_t;

typedef struct
{
  drv_pump_state_t state;     /* state：状态。 */
  uint32_t faults;            /* faults：故障集合。 */
  bool outputs_commanded_off; /* outputs_commanded_off：输出集合 命令状态 关闭。 */
  uint32_t frequency_millihz, period_ticks,
    deadtime_ticks; /* frequency_millihz：频率 毫赫兹；period_ticks：周期 计数；deadtime_ticks：死区
                       计数。 */
  drv_pump_feedback_t feedback;         /* feedback：反馈。 */
  esp_err_t last_error, shutdown_error; /* last_error：上次 错误；shutdown_error：关断 错误。 */
} drv_pump_status_t;

/* Task-context only. One caller task owns init/run/stop/poll/clear/deinit.
 * Real backend additionally requires Core1. Other tasks may only get_status.
 * run() accepts a bounded run and returns in STARTING, not physical pump proof.
 * Owner MUST poll faster than configured feedback_timeout_ms, including while starting.
 * This task-level average-current protection is NOT a hardware short-circuit trip. */
/**
 * @brief 读取默认泵配置，执行真实硬件资格检查并初始化泵驱动，资格不足时保持禁能状态。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_pump_init(void);
/**
 * @brief 校验所有者、期限及反馈，先关断旧输出再开启升压，记录运行期限并进入供电等待状态。
 * @param[in] deadline_us 本路选通后确定的绝对截止时间，单位微秒。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_pump_run_until(int64_t deadline_us);
/**
 * @brief 由资源所有者关闭泵后端输出，记录关断结果；未处于故障态时恢复停止状态。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_pump_stop(void);
/**
 * @brief 检查运行期限、轮询间隔和电流温度反馈，供电稳定后启动 PWM，异常时锁存故障并关断。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_pump_poll(void);
/**
 * @brief 由资源所有者锁存外部故障，立即进入统一故障关断流程。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_pump_trip(void);
/**
 * @brief 检查所有者、硬件资格及反馈，确认可恢复后清除泵故障并返回停止状态。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_pump_clear_fault(void);
/**
 * @brief 由资源所有者关闭并释放泵硬件资源，清除所有者和驱动状态。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_pump_deinit(void);
/**
 * @brief 在临界区内复制已发布的泵状态，包括运行状态、反馈、故障和关断结果。
 * @param[out] out 输出。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_pump_get_status(drv_pump_status_t *out);

/**
 * @brief 提供候选 PWM、桥臂及 ADC 映射配置；死区和保护参数保留待验证状态。
 * @param[out] out 输出。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_pump_get_config(drv_pump_config_t *out);

/**
 * @brief 停泵状态下设置台架扫频目标，沿用硬件互补和死区。
 * @param[in] hz 目标频率，单位赫兹。
 * @return 成功返回 ESP_OK，状态或硬件异常返回错误码。
 * @note 仅泵所有者可调用。
 */
esp_err_t drv_pump_set_test_frequency(uint32_t hz);
