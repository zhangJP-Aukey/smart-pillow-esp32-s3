/**
 * @file drv_pump.h
 * @brief 泵接口声明。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#pragma once

/* Matrix Airbag Pillow V0.0.4 schematic. Edit physical pins here. */
#define DRV_PUMP_L_PWM_GPIO 39
#define DRV_PUMP_L_PWM_N_GPIO 48
#define DRV_PUMP_R_PWM_GPIO 38
#define DRV_PUMP_R_PWM_N_GPIO 47
#define DRV_PUMP_BOOST_EN_GPIO 45
#define DRV_PUMP_VRM_PWM_GPIO 11

#include "board_init.h"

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
    temperature_trip_raw;     /* temperature_valid_min_raw：温度 有效标志 最小
                                 原始值；temperature_valid_max_raw：温度 有效标志 最大
                                 原始值；temperature_trip_raw：温度 触发 原始值。 */
  bool temperature_hot_above; /* temperature_hot_above：温度 hot above。 */
  bool skip_adc_monitoring;   /* 仅供明确授权的联调：不初始化、采集或判断电流温度 ADC。 */
  bool allow_unverified_test; /* 临时联调许可，允许候选硬件但不代表硬件已验证。 */
  uint32_t power_settle_ms, feedback_timeout_ms,
    max_run_ms; /* power_settle_ms：功率 稳定等待 毫秒；feedback_timeout_ms：反馈 超时
                   毫秒；max_run_ms：最大 运行 毫秒。 */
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
  DRV_PUMP_FAULT_RUN_TIMEOUT = 1U << 4,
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
  drv_pump_state_t state; /* state：状态。 */
  uint32_t faults;        /* faults：故障集合。 */
  bool mock,
    outputs_commanded_off; /* mock：模拟；outputs_commanded_off：输出集合 命令状态 关闭。 */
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
 * @param[in] duration_ms 持续时间 毫秒。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_pump_run(uint32_t duration_ms);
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
 * @brief 由资源所有者关闭并释放泵硬件或模拟后端，清除所有者和驱动状态。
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

/* Explicit simulation, never allocates GPIO/ADC/MCPWM. Parameters are a driver-shaped
 * synthetic test fixture, never an override for the real hardware configuration.
 * Caller refreshes timestamp_us to simulate acquisition freshness. */
/**
 * @brief 使用调用方提供的模拟参数初始化泵状态机，不创建真实 MCPWM 或 ADC 外设。
 * @param[in] simulation simulation。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_pump_init_mock(const drv_pump_config_t *simulation);
/**
 * @brief 在模拟模式下注入电流温度样本和读取错误，供状态机保护测试使用。
 * @param[in] sample 样本。
 * @param[in] read_error 读取 错误。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_pump_mock_feedback(const drv_pump_feedback_t *sample, esp_err_t read_error);
/**
 * @brief 在模拟模式下注入启动操作及关断错误，供后端异常路径测试使用。
 * @param[in] operation_error 操作 错误。
 * @param[in] shutdown_error 关断 错误。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_pump_mock_backend_error(esp_err_t operation_error, esp_err_t shutdown_error);

/**
 * @brief 提供候选 PWM、桥臂及 ADC 映射配置；死区和保护参数保留待验证状态。
 * @param[out] out 输出。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_pump_get_config(drv_pump_config_t *out);
