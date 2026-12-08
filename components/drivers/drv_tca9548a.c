/**
 * @file drv_tca9548a.c
 * @brief tca9548a实现。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#include "drv_i2c.h"
#include "drv_tca9548a.h"
#include "board_init.h"
#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "esp_log.h"
static drv_i2c_config_t s_config; /* s_config：配置。 */
static bool s_ready, s_reset_ready,
  s_dirty;                  /* s_ready：就绪标志；s_reset_ready：复位 就绪标志；s_dirty：dirty。 */
static bool s_retry_warned; /* s_retry_warned：重试 warned。 */

/**
 * @brief 对 TCA9548A 复位引脚施加低脉冲并释放，将通道路由标记为需要重新确认。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t hardware_reset(void)
{
  if (!s_reset_ready)
  {
    return ESP_ERR_NOT_SUPPORTED;
  }
  esp_err_t err = gpio_set_level(s_config.reset_pin, 0); /* err：错误码。 */
  if (err != ESP_OK)
  {
    return err;
  }
  /* TI Rev H p8: RESET low >=6ns; use 10us. */
  esp_rom_delay_us(10);
  err = gpio_set_level(s_config.reset_pin, 1);
  esp_rom_delay_us(10);
  s_dirty = true;
  return err;
}

/**
 * @brief 限制 TCA9548A 只允许关闭或单通道选通，写入通道掩码并读回校验。
 * @param[in] mask 位掩码。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t select_mask(uint8_t mask)
{
  if (mask && (mask & (mask - 1)))
  {
    return ESP_ERR_INVALID_ARG;
  }
  uint8_t actual = 0xff;                                                /* actual：实际值。 */
  esp_err_t err = drv_i2c_write_locked(s_config.mux_address, &mask, 1); /* err：错误码。 */
  if (err == ESP_OK)
  {
    err = drv_i2c_read_locked(s_config.mux_address, &actual, 1);
  }
  if (err == ESP_OK && actual != mask)
  {
    err = ESP_ERR_INVALID_RESPONSE;
  }
  return err;
}

/**
 * @brief 配置开漏复位引脚并注册总线复位钩子，复位 TCA9548A 后关闭所有下游通道。
 * @param[in,out] unused unused。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t initialize(void *unused)
{
  (void)unused;
  if (s_ready)
  {
    return ESP_OK;
  }
  esp_err_t err = drv_i2c_get_config(&s_config); /* err：错误码。 */
  if (err != ESP_OK)
  {
    return err;
  }
  if (!GPIO_IS_VALID_OUTPUT_GPIO(s_config.reset_pin) || s_config.reset_pin == s_config.scl_pin ||
    s_config.reset_pin == s_config.sda_pin)
  {
    return ESP_ERR_INVALID_ARG;
  }
  /* Only RESET_A, open drain after boot; never a power-control pin. */
  if (!s_reset_ready)
  {
    err = gpio_set_level(s_config.reset_pin, 1);
    if (err != ESP_OK)
    {
      return err;
    }
    const gpio_config_t reset = { .pin_bit_mask = 1ULL << s_config.reset_pin,
      .mode = GPIO_MODE_OUTPUT_OD,
      .pull_up_en = GPIO_PULLUP_DISABLE,
      .pull_down_en = GPIO_PULLDOWN_DISABLE,
      .intr_type = GPIO_INTR_DISABLE }; /* reset：复位。 */
    err = gpio_config(&reset);
    if (err != ESP_OK)
    {
      return err;
    }
    s_reset_ready = true;
  }
  else if (!s_retry_warned)
  {
    ESP_LOGW("tca9548a",
      "Initialization retry: RESET_A GPIO%d already configured; skipping GPIO configuration",
      s_config.reset_pin);
    s_retry_warned = true;
  }
  err = drv_i2c_set_reset_hook_locked(hardware_reset);
  if (err == ESP_OK)
  {
    err = hardware_reset();
  }
  if (err == ESP_OK)
  {
    err = select_mask(0);
  }
  s_ready = err == ESP_OK;
  s_dirty = !s_ready;
  if (s_ready)
  {
    s_retry_warned = false;
  }
  return err;
}

/**
 * @brief 初始化 I2C 主总线，并在总线锁内完成 TCA9548A 复位及默认全通道关闭。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_tca9548a_init(void)
{
  esp_err_t err = drv_i2c_init(); /* err：错误码。 */
  if (err == ESP_OK)
  {
    return drv_i2c_execute(initialize, NULL);
  }
  else
  {
    return err;
  }
}

typedef struct
{
  int channel;                  /* channel：通道。 */
  drv_i2c_operation_t callback; /* callback：回调。 */
  void *context;                /* context：上下文。 */
} request_t;

/**
 * @brief 在总线锁内恢复脏路由、选通目标通道并执行回调，结束后关闭通道，失败时尝试硬件复位。
 * @param[in,out] arg 参数。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t transaction(void *arg)
{
  request_t *request = arg; /* request：请求。 */
  if (!s_ready)
  {
    return ESP_ERR_INVALID_STATE;
  }
  if (s_dirty)
  {
    esp_err_t err = hardware_reset(); /* err：错误码。 */
    if (err == ESP_OK)
    {
      err = select_mask(0);
    }
    if (err != ESP_OK)
    {
      return err;
    }
    s_dirty = false;
  }
  uint8_t mask = request->channel < 0 ? 0 : (uint8_t)(1U << request->channel); /* mask：位掩码。 */
  esp_err_t err = select_mask(mask);                                           /* err：错误码。 */
  if (err == ESP_OK && request->callback)
  {
    err = request->callback(request->context);
  }
  esp_err_t close = select_mask(0); /* Always close, including failure paths. */
  if (close != ESP_OK)
  {
    s_dirty = true;
    if (hardware_reset() != ESP_OK)
    {
      s_ready = false;
    }
  }
  if (close == ESP_ERR_TIMEOUT)
  {
    return close;
  }
  else
  {
    if (err != ESP_OK)
    {
      return err;
    }
    else
    {
      return close;
    }
  }
}

/**
 * @brief 校验上游或下游通道编号，通过 I2C 锁串行完成选路、操作回调和关闭通道。
 * @param[in] channel 通道。
 * @param[in] operation 操作。
 * @param[in,out] context 上下文。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_tca9548a_execute(int channel, drv_i2c_operation_t operation, void *context)
{
  if (channel < -1 || channel > 7)
  {
    return ESP_ERR_INVALID_ARG;
  }
  request_t request = { channel, operation, context }; /* request：请求。 */
  return drv_i2c_execute(transaction, &request);
}

/**
 * @brief 执行目标通道的选择及读回自检，事务结束即关闭通道，不保留选通状态。
 * @param[in] channel 通道。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_tca9548a_select_channel(int channel)
{
  if (channel < 0)
  {
    return ESP_ERR_INVALID_ARG;
  }
  else
  {
    return drv_tca9548a_execute(channel, NULL, NULL);
  }
}

/**
 * @brief 通过受锁保护的上游事务将 TCA9548A 下游通道全部关闭。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_tca9548a_disable_all(void)
{
  return drv_tca9548a_execute(-1, NULL, NULL);
}

/**
 * @brief 在总线锁内复位 I2C 及复用器，关闭所有下游通道并更新路由脏状态。
 * @param[in,out] unused unused。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t reset(void *unused)
{
  (void)unused;
  esp_err_t err = drv_i2c_reset_locked(); /* err：错误码。 */
  if (err == ESP_OK)
  {
    err = select_mask(0);
  }
  s_dirty = err != ESP_OK;
  return err;
}

/**
 * @brief 通过统一 I2C 事务入口加锁，复位总线及复用器并恢复全通道关闭状态。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_tca9548a_reset(void)
{
  return drv_i2c_execute(reset, NULL);
}

/**
 * @brief 在总线锁内探测 I2C 地址，将应答地址写入调用方位图。
 * @param[out] bitmap 位图。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t scan(void *bitmap)
{
  return drv_i2c_scan_locked(bitmap);
}

/**
 * @brief 校验位图指针，在指定复用器通道内扫描 I2C 地址，结束后关闭通道。
 * @param[in] channel 通道。
 * @param[out] bitmap 位图。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_tca9548a_scan(int channel, uint8_t bitmap[16])
{
  if (bitmap)
  {
    return drv_tca9548a_execute(channel, scan, bitmap);
  }
  else
  {
    return ESP_ERR_INVALID_ARG;
  }
}
