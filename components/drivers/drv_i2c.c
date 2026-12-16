/**
 * @file drv_i2c.c
 * @brief I2C实现。
 * @author zhang
 * @date 2026-12-08
 */
#include "sdkconfig.h"
#include "drv_tca9548a.h"
#include "drv_i2c.h"
#include "board_pressure.h"
#include "board_i2c.h"
#include "board_init.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include <string.h>
static i2c_master_bus_handle_t s_bus;                            /* s_bus：总线。 */
static i2c_master_dev_handle_t s_devices[128];                   /* s_devices：devices。 */
static SemaphoreHandle_t s_mutex;                                /* s_mutex：互斥锁。 */
static drv_i2c_config_t s_config;                                /* s_config：配置。 */
static drv_i2c_reset_hook_t s_reset_hook;                        /* s_reset_hook：复位 钩子。 */
static portMUX_TYPE s_stats_lock = portMUX_INITIALIZER_UNLOCKED; /* s_stats_lock：统计 锁。 */
static drv_i2c_stats_t s_stats;                                  /* s_stats：统计。 */

/**
 * @brief 判断当前任务是否持有 I2C 总线互斥锁，供已加锁事务检查访问权限。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static bool owns_bus(void)
{
  return s_mutex && xSemaphoreGetMutexHolder(s_mutex) == xTaskGetCurrentTaskHandle();
}

/**
 * @brief 更新 I2C 传输、失败、超时及 NACK 统计，正常地址探测未发现不计为传输故障。
 * @param[in] err 错误码。
 * @param[in] probe probe。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t record(esp_err_t err, bool probe)
{
  portENTER_CRITICAL(&s_stats_lock);
  ++s_stats.transfers;
  if (err != ESP_OK && !(probe && err == ESP_ERR_NOT_FOUND))
  {
    ++s_stats.failures;
    s_stats.last_error = err;
    if (err == ESP_ERR_TIMEOUT)
    {
      ++s_stats.timeouts;
    }
    if (err == ESP_ERR_INVALID_RESPONSE)
    {
      ++s_stats.nacks;
    }
  }
  portEXIT_CRITICAL(&s_stats_lock);
  return err;
}

/**
 * @brief 加载并校验总线配置，创建互斥锁和 ESP-IDF I2C 主总线，不启用内部上拉。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_i2c_init(void)
{
  if (s_bus)
  {
    return ESP_OK;
  }
  esp_err_t err = drv_i2c_get_config(&s_config); /* err：错误码。 */
  if (err != ESP_OK)
  {
    return err;
  }
  if (!GPIO_IS_VALID_OUTPUT_GPIO(s_config.sda_pin) ||
    !GPIO_IS_VALID_OUTPUT_GPIO(s_config.scl_pin) || s_config.sda_pin == s_config.scl_pin ||
    (s_config.speed_hz != 100000 && s_config.speed_hz != 400000))
  {
    return ESP_ERR_INVALID_ARG;
  }
  if (!s_mutex)
  {
    s_mutex = xSemaphoreCreateMutex();
  }
  if (!s_mutex)
  {
    return ESP_ERR_NO_MEM;
  }
  const i2c_master_bus_config_t config = { .i2c_port = s_config.port,
    .sda_io_num = s_config.sda_pin,
    .scl_io_num = s_config.scl_pin,
    .clk_source = I2C_CLK_SRC_DEFAULT,
    .glitch_ignore_cnt = 7,
    .flags.enable_internal_pullup = false }; /* config：配置。 */
  err = i2c_new_master_bus(&config, &s_bus);
  if (err == ESP_OK)
  {
    ESP_LOGI("i2c", "SCL=%d SDA=%d speed=%luHz; external pullups required", s_config.scl_pin,
      s_config.sda_pin, (unsigned long)s_config.speed_hz);
  }
  return err;
}

/**
 * @brief 在总线锁保护下校验设备地址，按需创建并缓存 I2C 设备句柄。
 * @param[in] address 地址。
 * @param[out] out 输出。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t device(uint8_t address, i2c_master_dev_handle_t *out)
{
  if (!owns_bus() || !s_bus)
  {
    return ESP_ERR_INVALID_STATE;
  }
  if (address < 0x08 || address > 0x77)
  {
    return ESP_ERR_INVALID_ARG;
  }
  if (!s_devices[address])
  {
    const i2c_device_config_t config = { .dev_addr_length = I2C_ADDR_BIT_LEN_7,
      .device_address = address,
      .scl_speed_hz = s_config.speed_hz }; /* config：配置。 */
    esp_err_t err =
      i2c_master_bus_add_device(s_bus, &config, &s_devices[address]); /* err：错误码。 */
    if (err != ESP_OK)
    {
      return err;
    }
  }
  *out = s_devices[address];
  return ESP_OK;
}

/**
 * @brief 校验写入参数和复用器单通道掩码，执行 I2C 发送并记录传输结果。
 * @param[in] address 地址。
 * @param[in] data 数据。
 * @param[in] size 大小。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_i2c_write_locked(uint8_t address, const uint8_t *data, size_t size)
{
  if (!data || !size)
  {
    return ESP_ERR_INVALID_ARG;
  }
  if (address == s_config.mux_address && (size != 1 || (data[0] && (data[0] & (data[0] - 1)))))
  {
    return ESP_ERR_INVALID_ARG;
  }
  i2c_master_dev_handle_t dev;           /* dev：设备。 */
  esp_err_t err = device(address, &dev); /* err：错误码。 */
  if (err == ESP_OK)
  {
    return record(i2c_master_transmit(dev, data, size, s_config.timeout_ms), false);
  }
  else
  {
    return err;
  }
}

/**
 * @brief 取得指定地址的设备句柄，执行 I2C 接收并更新传输统计。
 * @param[in] address 地址。
 * @param[in,out] data 数据。
 * @param[in] size 大小。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_i2c_read_locked(uint8_t address, uint8_t *data, size_t size)
{
  if (!data || !size)
  {
    return ESP_ERR_INVALID_ARG;
  }
  i2c_master_dev_handle_t dev;           /* dev：设备。 */
  esp_err_t err = device(address, &dev); /* err：错误码。 */
  if (err == ESP_OK)
  {
    return record(i2c_master_receive(dev, data, size, s_config.timeout_ms), false);
  }
  else
  {
    return err;
  }
}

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
  uint8_t address, const uint8_t *tx, size_t tx_size, uint8_t *rx, size_t rx_size)
{
  if (!tx || !tx_size || !rx || !rx_size)
  {
    return ESP_ERR_INVALID_ARG;
  }
  if (address == s_config.mux_address && (tx_size != 1 || (tx[0] && (tx[0] & (tx[0] - 1)))))
  {
    return ESP_ERR_INVALID_ARG;
  }
  i2c_master_dev_handle_t dev;           /* dev：设备。 */
  esp_err_t err = device(address, &dev); /* err：错误码。 */
  if (err == ESP_OK)
  {
    return record(
      i2c_master_transmit_receive(dev, tx, tx_size, rx, rx_size, s_config.timeout_ms), false);
  }
  else
  {
    return err;
  }
}

/**
 * @brief 在持有总线锁时探测合法 7 位地址，将应答设备记录到地址位图。
 * @param[out] bitmap 位图。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_i2c_scan_locked(uint8_t bitmap[16])
{
  if (!bitmap)
  {
    return ESP_ERR_INVALID_ARG;
  }
  if (!owns_bus())
  {
    return ESP_ERR_INVALID_STATE;
  }
  memset(bitmap, 0, 16);
  for (uint16_t address = 0x08; address <= 0x77; ++address)
  {
    esp_err_t err =
      record(i2c_master_probe(s_bus, address, s_config.timeout_ms), true); /* err：错误码。 */
    if (err == ESP_OK)
    {
      bitmap[address / 8] |= (uint8_t)(1U << (address % 8));
    }
    else if (err != ESP_ERR_NOT_FOUND)
    {
      return err;
    }
  }
  return ESP_OK;
}

/**
 * @brief 在总线锁保护下注册外设复位钩子，供总线故障恢复时调用。
 * @param[in] hook 钩子。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_i2c_set_reset_hook_locked(drv_i2c_reset_hook_t hook)
{
  if (!owns_bus())
  {
    return ESP_ERR_INVALID_STATE;
  }
  s_reset_hook = hook;
  return ESP_OK;
}

/**
 * @brief 在持有总线锁时返回恢复代次，未持锁时返回无效代次值。
 * @return 返回 uint32_t 类型的计算或查询结果，具体取值见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
uint32_t drv_i2c_generation_locked(void)
{
  if (owns_bus())
  {
    return s_stats.generation;
  }
  else
  {
    return UINT32_MAX;
  }
}

/**
 * @brief 调用外设复位钩子并复位 I2C 总线，检查线电平并更新恢复代次与故障统计。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_i2c_reset_locked(void)
{
  if (!owns_bus())
  {
    return ESP_ERR_INVALID_STATE;
  }
  /* Disconnect stuck downstream devices before resetting the IDF bus/FSM. */
  esp_err_t hook = s_reset_hook ? s_reset_hook() : ESP_OK; /* hook：钩子。 */
  esp_err_t err = i2c_master_bus_reset(s_bus);             /* err：错误码。 */
  if (err == ESP_OK && hook != ESP_OK)
  {
    err = hook;
  }
  if (err == ESP_OK && (!gpio_get_level(s_config.sda_pin) || !gpio_get_level(s_config.scl_pin)))
  {
    err = ESP_ERR_TIMEOUT;
  }
  portENTER_CRITICAL(&s_stats_lock);
  ++s_stats.generation;
  ++s_stats.recoveries;
  if (err != ESP_OK)
  {
    ++s_stats.recovery_failures;
    s_stats.last_error = err;
  }
  portEXIT_CRITICAL(&s_stats_lock);
  return err;
}

/**
 * @brief 在已获取总线锁的回调中执行 I2C 总线及挂接外设的复位恢复。
 * @param[in,out] unused unused。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t recover(void *unused);

/**
 * @brief 获取总线互斥锁后执行回调，发生传输超时时尝试恢复总线，最后释放锁。
 * @param[in] operation 操作。
 * @param[in,out] context 上下文。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_i2c_execute(drv_i2c_operation_t operation, void *context)
{
  if (!operation)
  {
    return ESP_ERR_INVALID_ARG;
  }
  if (!s_bus || !s_mutex || owns_bus())
  {
    return ESP_ERR_INVALID_STATE;
  }
  TickType_t wait = pdMS_TO_TICKS(s_config.lock_timeout_ms); /* wait：等待。 */
  if (!wait)
  {
    wait = 1;
  }
  if (xSemaphoreTake(s_mutex, wait) != pdTRUE)
  {
    portENTER_CRITICAL(&s_stats_lock);
    ++s_stats.lock_timeouts;
    s_stats.last_error = ESP_ERR_TIMEOUT;
    portEXIT_CRITICAL(&s_stats_lock);
    return ESP_ERR_TIMEOUT;
  }
  esp_err_t err = operation(context); /* err：错误码。 */
  if (err == ESP_ERR_TIMEOUT && operation != recover)
  {
    /* One recovery, no implicit replay of potentially mutating writes. */
    esp_err_t recovered = drv_i2c_reset_locked(); /* recovered：recovered。 */
    ESP_LOGW("i2c", "timeout; recovery=%s; original operation failed", esp_err_to_name(recovered));
  }
  xSemaphoreGive(s_mutex);
  return err;
}

/**
 * @brief 在已获取总线锁的回调中执行 I2C 总线及挂接外设的复位恢复。
 * @param[in,out] unused unused。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t recover(void *unused)
{
  (void)unused;
  return drv_i2c_reset_locked();
}

/**
 * @brief 通过统一事务入口获取总线锁并执行总线复位恢复。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_i2c_recover(void)
{
  return drv_i2c_execute(recover, NULL);
}

/**
 * @brief 在临界区内复制 I2C 传输与恢复统计，避免读取并发更新中的状态。
 * @param[out] out 输出。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void drv_i2c_get_stats(drv_i2c_stats_t *out)
{
  if (out)
  {
    portENTER_CRITICAL(&s_stats_lock);
    *out = s_stats;
    portEXIT_CRITICAL(&s_stats_lock);
  }
}

/* Legacy APIs never receive a raw bus handle that could bypass mux locking. */
/**
 * @brief 拒绝向上层暴露 S3 原始 I2C 总线句柄，清空输出并返回不支持。
 * @param[out] out 输出。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t board_i2c_get_bus(i2c_master_bus_handle_t *out)
{
  if (!out)
  {
    return ESP_ERR_INVALID_ARG;
  }
  *out = NULL;
  return ESP_ERR_NOT_SUPPORTED;
}

/**
 * @brief 返回 I2C 引脚、频率、超时、复用器地址及八路压力通道映射等驱动配置。
 * @param[out] out 输出。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_i2c_get_config(drv_i2c_config_t *out)
{
  if (!out)
  {
    return ESP_ERR_INVALID_ARG;
  }
  *out = (drv_i2c_config_t){ .port = 0,
    .scl_pin = DRV_I2C_SCL_GPIO,
    .sda_pin = DRV_I2C_SDA_GPIO,
    .reset_pin = DRV_TCA9548A_RESET_GPIO,
    .speed_hz = CONFIG_PILLOW_I2C_SPEED_HZ,
    .timeout_ms = CONFIG_PILLOW_I2C_TIMEOUT_MS,
    .lock_timeout_ms = CONFIG_PILLOW_I2C_LOCK_TIMEOUT_MS,
    .mux_address = 0x70,
    .pressure_address = BOARD_PRESSURE_ADDRESS,
    .pressure_channel = { 0, 1, 2, 3, 4, 5, 6, 7 },
    .pressure_min_pa = BOARD_PRESSURE_MIN_PA,
    .pressure_max_pa = BOARD_PRESSURE_MAX_PA };
  return ESP_OK;
}
