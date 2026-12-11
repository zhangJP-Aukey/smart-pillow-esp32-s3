/**
 * @file drv_buzzer.c
 * @brief GPIO1 LEDC蜂鸣器驱动，仅使用真实硬件。
 * @author zhang
 * @date 2026-12-11
 */
#include "drv_buzzer.h"
#include <stdbool.h>
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static TaskHandle_t s_owner; /* 蜂鸣器唯一资源所有者，驱动生命周期内不切换。 */
static bool s_ready;         /* LEDC通道成功初始化标志，仅所有者访问。 */
static portMUX_TYPE s_owner_lock = portMUX_INITIALIZER_UNLOCKED; /* 初始化所有权登记锁。 */

/**
 * @brief 检查当前任务是否为已登记的Core1所有者。
 * @return true可访问驱动；false拒绝操作。
 * @note 仅用于任务上下文，不允许ISR调用本驱动。
 */
static bool is_owner(void)
{
  if (xPortGetCoreID() != 1)
  {
    return false;
  }
  portENTER_CRITICAL(&s_owner_lock);
  bool owner = s_owner == xTaskGetCurrentTaskHandle(); /* 同步读取所有者。 */
  portEXIT_CRITICAL(&s_owner_lock);
  return owner;
}

/**
 * @brief 初始化低速LEDC定时器和通道，预置低电平以保持蜂鸣器关闭。
 * @return ESP_OK成功，非Core1或非所有者返回状态错误，其他为SDK错误。
 * @note 首次调用绑定Core1任务；LEDC资源保留至重启，由ui_owner独占使用。
 */
esp_err_t drv_buzzer_init(void)
{
  if (xPortGetCoreID() != 1)
  {
    return ESP_ERR_INVALID_STATE;
  }
  TaskHandle_t current = xTaskGetCurrentTaskHandle(); /* 申请所有权的当前任务。 */
  portENTER_CRITICAL(&s_owner_lock);
  if (!s_owner)
  {
    s_owner = current;
  }
  bool owner = s_owner == current; /* 原任务可重试，其他任务不接管。 */
  portEXIT_CRITICAL(&s_owner_lock);
  if (!owner)
  {
    return ESP_ERR_INVALID_STATE;
  }
  if (s_ready)
  {
    return ESP_OK;
  }
  /* 在连接LEDC信号前预置关闭电平，避免Q6持续导通。 */
  esp_err_t err =
    gpio_set_level(BOARD_BUZZER_PWM_GPIO, BOARD_BUZZER_IDLE_LEVEL); /* GPIO预置结果。 */
  if (err == ESP_OK)
  {
    err = gpio_set_direction(BOARD_BUZZER_PWM_GPIO, GPIO_MODE_OUTPUT);
  }
  if (err != ESP_OK)
  {
    return err;
  }
  ledc_timer_config_t timer = {
    .speed_mode = BOARD_BUZZER_LEDC_SPEED_MODE,
    .duty_resolution = BOARD_BUZZER_DUTY_BITS,
    .timer_num = BOARD_BUZZER_LEDC_TIMER,
    .freq_hz = BOARD_BUZZER_FREQUENCY_HZ,
    .clk_cfg = BOARD_BUZZER_LEDC_CLOCK,
  }; /* 晶振时钟避免CPU调频改变音调；实际频率存在硬件分频量化误差。 */
  err = ledc_timer_config(&timer);
  if (err != ESP_OK)
  {
    return err;
  }
  ledc_channel_config_t channel = {
    .gpio_num = BOARD_BUZZER_PWM_GPIO,
    .speed_mode = BOARD_BUZZER_LEDC_SPEED_MODE,
    .channel = BOARD_BUZZER_LEDC_CHANNEL,
    .intr_type = LEDC_INTR_DISABLE,
    .timer_sel = BOARD_BUZZER_LEDC_TIMER,
    .duty = 0,
    .hpoint = 0,
  }; /* 初始化0%占空比，start时切换到512/1024=50%。 */
  err = ledc_channel_config(&channel);
  if (err != ESP_OK)
  {
    /* 定时器已配置，尝试将部分配置的通道停在低电平；保留原始错误码。 */
    (void)ledc_stop(
      BOARD_BUZZER_LEDC_SPEED_MODE, BOARD_BUZZER_LEDC_CHANNEL, BOARD_BUZZER_IDLE_LEVEL);
    return err;
  }
  err = ledc_stop(BOARD_BUZZER_LEDC_SPEED_MODE, BOARD_BUZZER_LEDC_CHANNEL, BOARD_BUZZER_IDLE_LEVEL);
  s_ready = err == ESP_OK;
  return err;
}

/**
 * @brief 由唯一所有者开启2700Hz、50%占空比PWM。
 * @return ESP_OK成功，状态不正确返回ESP_ERR_INVALID_STATE，其他为SDK错误。
 * @note 初始化后调用；若SDK启动失败，尝试关闭输出并保留原始错误。
 */
esp_err_t drv_buzzer_start(void)
{
  if (!is_owner() || !s_ready)
  {
    return ESP_ERR_INVALID_STATE;
  }
  /* 仅唯一所有者调用，使用官方基础示例API，不依赖fade服务。 */
  esp_err_t err = ledc_set_duty(BOARD_BUZZER_LEDC_SPEED_MODE, BOARD_BUZZER_LEDC_CHANNEL,
    BOARD_BUZZER_DUTY_HALF); /* 设置512/1024=50%。 */
  if (err == ESP_OK)
  {
    err = ledc_update_duty(BOARD_BUZZER_LEDC_SPEED_MODE, BOARD_BUZZER_LEDC_CHANNEL);
  }
  if (err != ESP_OK)
  {
    (void)ledc_stop(
      BOARD_BUZZER_LEDC_SPEED_MODE, BOARD_BUZZER_LEDC_CHANNEL, BOARD_BUZZER_IDLE_LEVEL);
  }
  return err;
}

/**
 * @brief 由唯一所有者停止PWM并保持低电平。
 * @return ESP_OK成功，状态不正确返回ESP_ERR_INVALID_STATE，其他为SDK错误。
 * @note 不释放LEDC定时器与通道，可由start再次启动。
 */
esp_err_t drv_buzzer_stop(void)
{
  if (!is_owner() || !s_ready)
  {
    return ESP_ERR_INVALID_STATE;
  }
  return ledc_stop(
    BOARD_BUZZER_LEDC_SPEED_MODE, BOARD_BUZZER_LEDC_CHANNEL, BOARD_BUZZER_IDLE_LEVEL);
}
