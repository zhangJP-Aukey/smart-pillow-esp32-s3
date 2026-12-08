/**
 * @file drv_i2c.h
 * @brief I2C接口声明。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#pragma once

/* Matrix Airbag Pillow V0.0.4 schematic. Edit physical pins here. */
#define DRV_I2C_SCL_GPIO 42
#define DRV_I2C_SDA_GPIO 41

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
typedef esp_err_t (*drv_i2c_operation_t)(void *context);
typedef esp_err_t (*drv_i2c_reset_hook_t)(void);

typedef struct
{
  uint32_t transfers, failures, nacks, timeouts,
    lock_timeouts; /* transfers：transfers；failures：failures；nacks：nacks；timeouts：timeouts；lock_timeouts：锁
                      timeouts。 */
  uint32_t recoveries, recovery_failures,
    generation;         /* recoveries：recoveries；recovery_failures：recovery
                           failures；generation：代次。 */
  esp_err_t last_error; /* last_error：上次 错误。 */
} drv_i2c_stats_t;

/* Initialize once during startup. No raw IDF bus handle is exported. */
/**
 * @brief 加载并校验总线配置，创建互斥锁和 ESP-IDF I2C 主总线，不启用内部上拉。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_i2c_init(void);
/**
 * @brief 获取总线互斥锁后执行回调，发生传输超时时尝试恢复总线，最后释放锁。
 * @param[in] operation 操作。
 * @param[in,out] context 上下文。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_i2c_execute(drv_i2c_operation_t operation, void *context);
/**
 * @brief 通过统一事务入口获取总线锁并执行总线复位恢复。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_i2c_recover(void);
/**
 * @brief 在临界区内复制 I2C 传输与恢复统计，避免读取并发更新中的状态。
 * @param[out] out 输出。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void drv_i2c_get_stats(drv_i2c_stats_t *out);
/* *_locked requires the execute callback's bus mutex. No nested execute or async I2C. */
/**
 * @brief 校验写入参数和复用器单通道掩码，执行 I2C 发送并记录传输结果。
 * @param[in] address 地址。
 * @param[in] data 数据。
 * @param[in] size 大小。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_i2c_write_locked(uint8_t address, const uint8_t *data, size_t size);
/**
 * @brief 取得指定地址的设备句柄，执行 I2C 接收并更新传输统计。
 * @param[in] address 地址。
 * @param[in,out] data 数据。
 * @param[in] size 大小。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_i2c_read_locked(uint8_t address, uint8_t *data, size_t size);
/**
 * @brief 校验收发缓冲区，执行一次 I2C 写后读组合事务并记录结果。
 * @param[in] address 地址。
 * @param[in] tx 发送。
 * @param[in] tx_size 发送 大小。
 * @param[in,out] rx 接收。
 * @param[in] rx_size 接收 大小。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_i2c_write_read_locked(
  uint8_t address, const uint8_t *tx, size_t tx_size, uint8_t *rx, size_t rx_size);
/**
 * @brief 在持有总线锁时探测合法 7 位地址，将应答设备记录到地址位图。
 * @param[out] bitmap 位图。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_i2c_scan_locked(uint8_t bitmap[16]);
/**
 * @brief 调用外设复位钩子并复位 I2C 总线，检查线电平并更新恢复代次与故障统计。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_i2c_reset_locked(void);
/**
 * @brief 在总线锁保护下注册外设复位钩子，供总线故障恢复时调用。
 * @param[in] hook 钩子。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_i2c_set_reset_hook_locked(drv_i2c_reset_hook_t hook);
/**
 * @brief 在持有总线锁时返回恢复代次，未持锁时返回无效代次值。
 * @return 返回 uint32_t 类型的计算或查询结果，具体取值见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
uint32_t drv_i2c_generation_locked(void);

typedef struct
{
  int port, scl_pin, sda_pin,
    reset_pin; /* port：端口；scl_pin：scl 引脚；sda_pin：sda 引脚；reset_pin：复位 引脚。 */
  uint32_t speed_hz, timeout_ms, lock_timeout_ms; /* speed_hz：speed 赫兹；timeout_ms：超时
                                                     毫秒；lock_timeout_ms：锁 超时 毫秒。 */
  uint8_t mux_address, pressure_address,
    pressure_channel[8]; /* mux_address：mux 地址；pressure_address：压力
                            地址；pressure_channel：压力 通道。 */
  int32_t pressure_min_pa,
    pressure_max_pa; /* pressure_min_pa：压力 最小 帕；pressure_max_pa：压力 最大 帕。 */
} drv_i2c_config_t;

/**
 * @brief 返回 I2C 引脚、频率、超时、复用器地址及八路压力通道映射等驱动配置。
 * @param[out] out 输出。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_i2c_get_config(drv_i2c_config_t *out);
