/**
 * @file drv_rgb.c
 * @brief RMT TX 单颗 XL-4020RGBC 状态灯。
 * @author zhang
 * @date 2026-12-11
 */
#include "drv_rgb.h"
#include <stdatomic.h>
#include <stdint.h>
#include "device_state.h"
#include "fault_report.h"
#include "fault_manager.h"
#include "esp_log.h"
#include "driver/rmt_tx.h"
#include "driver/rmt_encoder.h"

static atomic_bool s_wifi;              /* 跨核Wi-Fi关联状态，上电false。 */
static bool s_ready;                    /* 唯一UI所有者初始化状态。 */
static uint32_t s_color;                /* 已成功发送的RGB颜色。 */
static rmt_channel_handle_t s_channel;  /* 独占RMT TX通道。 */
static rmt_encoder_handle_t s_encoder;  /* 原始符号拷贝编码器。 */
static rmt_symbol_word_t s_symbols[26]; /* 帧前复位、24bit GRB及帧后复位，发送完成前保持有效。 */

/**
 * @brief 发送一个颜色并等待锁存完成。
 * @param[in] color RGB各8bit。
 * @return ESP_OK成功，其他为RMT错误。
 * @note 静态缓冲区仅由UI所有者使用。
 */
static esp_err_t send_color(uint32_t color)
{
  uint32_t grb = ((color & 0xff00) << 8) | ((color >> 8) & 0xff00) | (color & 0xff); /* GRB线序。 */
  s_symbols[0] = (rmt_symbol_word_t){ .duration0 = BOARD_RGB_RESET_HALF_TICKS,
    .duration1 = BOARD_RGB_RESET_HALF_TICKS };
  for (unsigned i = 0; i < 24; ++i)
  {
    bool one = (grb & (1UL << (23 - i))) != 0; /* 高位先发的当前位。 */
    s_symbols[i + 1] = (rmt_symbol_word_t){ .level0 = 1,
      .level1 = 0,
      .duration0 = one ? BOARD_RGB_T1H_TICKS : BOARD_RGB_T0H_TICKS,
      .duration1 = one ? BOARD_RGB_T1L_TICKS : BOARD_RGB_T0L_TICKS };
  }
  s_symbols[25] = s_symbols[0];
  rmt_transmit_config_t config = { .loop_count = 0, .flags.eot_level = 0 }; /* 帧结束保持低。 */
  esp_err_t err =
    rmt_transmit(s_channel, s_encoder, s_symbols, sizeof(s_symbols), &config); /* 提交结果。 */
  if (err != ESP_OK)
  {
    return err;
  }
  return rmt_tx_wait_all_done(s_channel, -1);
}

/** @brief 初始化灭灯；约束与返回值见drv_rgb.h。 */
esp_err_t drv_rgb_init(void)
{
  if (s_ready)
  {
    return ESP_OK;
  }
  rmt_tx_channel_config_t config = { .gpio_num = BOARD_RGB_DATA_GPIO,
    .clk_src = RMT_CLK_SRC_DEFAULT,
    .resolution_hz = BOARD_RGB_RESOLUTION_HZ,
    .mem_block_symbols = 64,
    .trans_queue_depth = 1 };                              /* 单帧可完全装入硬件内存。 */
  rmt_copy_encoder_config_t encoder_config;                /* 无自定义ISR编码过程。 */
  esp_err_t err = rmt_new_tx_channel(&config, &s_channel); /* 初始化结果。 */
  if (err != ESP_OK)
  {
    return err;
  }
  err = rmt_new_copy_encoder(&encoder_config, &s_encoder);
  if (err == ESP_OK)
  {
    err = rmt_enable(s_channel);
  }
  if (err != ESP_OK)
  {
    if (s_encoder)
    {
      rmt_del_encoder(s_encoder);
      s_encoder = NULL;
    }
    rmt_del_channel(s_channel);
    s_channel = NULL;
    return err;
  }
  esp_err_t result = send_color(0); /* 启动先明确发送灭灯帧。 */
  if (result == ESP_OK)
  {
    s_color = 0;
    s_ready = true;
  }
  else
  {
    rmt_disable(s_channel);
    rmt_del_encoder(s_encoder);
    rmt_del_channel(s_channel);
    s_encoder = NULL;
    s_channel = NULL;
  }
  return result;
}

/** @brief 保存Wi-Fi关联标志；参数与跨核约束见drv_rgb.h。 */
void drv_rgb_set_wifi_connected(bool connected)
{
  atomic_store(&s_wifi, connected);
}

/** @brief UI所有者执行状态仲裁与刷新；约束见drv_rgb.h。 */
void drv_rgb_poll(void)
{
  if (!s_ready)
  {
    esp_err_t err = drv_rgb_init(); /* 初始化失败后在下次UI周期重试。 */
    if (err != ESP_OK)
    {
      ESP_LOGE("rgb", "init: %s", esp_err_to_name(err));
      return;
    }
  }
  pillow_device_snapshot_t snapshot; /* BLE业务状态快照。 */
  if (!device_state_snapshot(&snapshot))
  {
    return;
  }
  uint32_t color = 0; /* 无任何状态时灭灯。 */
  if (fault_report_any_active() || fault_manager_get() != 0)
  {
    color = BOARD_RGB_BRIGHTNESS << 16;
  }
  else if (atomic_load(&s_wifi))
  {
    color = BOARD_RGB_BRIGHTNESS << 8;
  }
  else if (snapshot.ble_connected)
  {
    color = BOARD_RGB_BRIGHTNESS;
  }
  if (color != s_color)
  {
    esp_err_t err = send_color(color); /* 失败不更新缓存，下周期重试。 */
    if (err == ESP_OK)
    {
      s_color = color;
    }
    else
    {
      ESP_LOGE("rgb", "transmit: %s", esp_err_to_name(err));
    }
  }
}
