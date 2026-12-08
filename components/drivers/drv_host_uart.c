/**
 * @file drv_host_uart.c
 * @brief 按 BSP 引脚管理 S3 上位机 UART，隔离协议层与串口外设。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#include "drv_host_uart.h"
#include "board_host_uart.h"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

static QueueHandle_t s_events; /* 接收及线路错误事件队列。 */

/**
 * @brief 配置 BSP 指定的 UART1、GPIO 和 115200 8N1 参数，创建带事件通知的缓冲区。
 * @return ESP_OK 成功，其他值为驱动安装或配置错误。
 * @note 不使用串口0 console；出错后释放已安装驱动。
 */
esp_err_t drv_host_uart_init(void)
{
  if (s_events)
  {
    return ESP_ERR_INVALID_STATE;
  }
  const uart_config_t config = {
    .baud_rate = BOARD_HOST_UART_BAUD,
    .data_bits = UART_DATA_8_BITS,
    .parity = UART_PARITY_DISABLE,
    .stop_bits = UART_STOP_BITS_1,
    .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
    .source_clk = UART_SCLK_DEFAULT,
  }; /* BSP 确定的线路参数。 */
  esp_err_t err =
    uart_driver_install(BOARD_HOST_UART_PORT, 2048, 2048, 20, &s_events, 0); /* 安装结果。 */
  if (err != ESP_OK)
  {
    return err;
  }
  err = uart_param_config(BOARD_HOST_UART_PORT, &config);
  if (err == ESP_OK)
  {
    err = uart_set_pin(BOARD_HOST_UART_PORT, BOARD_HOST_UART_TX_GPIO, BOARD_HOST_UART_RX_GPIO,
      UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
  }
  if (err != ESP_OK)
  {
    uart_driver_delete(BOARD_HOST_UART_PORT);
    s_events = NULL;
  }
  return err;
}

/**
 * @brief 先处理事件错误再读取缓存字节，避免单个 UART 事件大于协议缓冲区时丢弃尾部数据。
 * @param[out] data 字节缓冲区。
 * @param[in] capacity 缓冲区容量。
 * @return 接收长度，暂无数据返回0，错误返回-1。
 * @note 只允许协议所有者消费接收缓冲区。
 */
int drv_host_uart_read(char *data, size_t capacity)
{
  if (!data || !capacity || !s_events)
  {
    return -1;
  }
  uart_event_t event; /* 本次接收或错误事件。 */
  while (xQueueReceive(s_events, &event, 0) == pdTRUE)
  {
    if (event.type == UART_FIFO_OVF || event.type == UART_BUFFER_FULL ||
      event.type == UART_PARITY_ERR || event.type == UART_FRAME_ERR)
    {
      uart_flush_input(BOARD_HOST_UART_PORT);
      xQueueReset(s_events);
      return -1;
    }
  }
  return uart_read_bytes(BOARD_HOST_UART_PORT, data, capacity, pdMS_TO_TICKS(10));
}

/**
 * @brief 向 UART 发送缓冲区写入协议帧，由外设完成实际串行发送。
 * @param[in] data 完整帧。
 * @param[in] size 帧字节数。
 * @return 已写入长度或负值。
 * @note UART 参数及引脚全部由 BSP 提供。
 */
int drv_host_uart_write(const char *data, size_t size)
{
  if (!data || !size || !s_events)
  {
    return -1;
  }
  return uart_write_bytes(BOARD_HOST_UART_PORT, data, size);
}
