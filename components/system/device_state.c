/**
 * @file device_state.c
 * @brief 设备 状态实现。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#include "device_state.h"
#include "board_init.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <string.h>
#include "sdkconfig.h"
static SemaphoreHandle_t s_mutex;        /* s_mutex：互斥锁。 */
static pillow_device_snapshot_t s_state; /* s_state：状态。 */

/**
 * @brief 创建共享状态互斥锁，记录板级安全状态并设置初始核心标记及各通道压力未就绪状态。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t device_state_init(void)
{
  if (s_mutex)
  {
    return ESP_ERR_INVALID_STATE;
  }
  s_mutex = xSemaphoreCreateMutex();
  if (!s_mutex)
  {
    return ESP_ERR_NO_MEM;
  }
  s_state = (pillow_device_snapshot_t){ .power_inhibited = board_power_inhibited(),
    .physical_safe_confirmed = board_physical_safe_confirmed(),
    .last_control_core = -1,
    .last_comm_core = -1 };
  for (unsigned i = 0; i < 8; ++i)
  {
    s_state.pressure[i] = (pillow_pressure_sample_t){ .logical_channel = i,
      .mux_channel = 0xff,
      .error = PRESSURE_NOT_READY,
      .io_error = ESP_ERR_INVALID_STATE };
  }
  return ESP_OK;
}

/**
 * @brief 更新设备状态的序号及变化时间戳，标记共享状态发生一次修改。
 * @return 无返回值。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static void changed(void)
{
  ++s_state.sequence;
  s_state.published_us = esp_timer_get_time();
}

/**
 * @brief 在互斥锁保护下更新 BLE 连接标志，并标记设备状态变化。
 * @param[in] connected 连接标志。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void device_state_set_ble_connected(bool connected)
{
  if (!s_mutex || xSemaphoreTake(s_mutex, pdMS_TO_TICKS(5)) != pdTRUE)
  {
    return;
  }
  s_state.ble_connected = connected;
  changed();
  xSemaphoreGive(s_mutex);
}

/**
 * @brief 记录控制任务运行核心并累计控制节拍，更新设备状态版本。
 * @param[in] core 核。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void device_state_control_tick(int core)
{
  if (!s_mutex || xSemaphoreTake(s_mutex, pdMS_TO_TICKS(5)) != pdTRUE)
  {
    return;
  }
  ++s_state.control_ticks;
  s_state.last_control_core = core;
  changed();
  xSemaphoreGive(s_mutex);
}

/**
 * @brief 记录通信任务应答核心并累计跨核探测应答次数，更新设备状态版本。
 * @param[in] core 核。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void device_state_ack_ping(int core)
{
  if (!s_mutex || xSemaphoreTake(s_mutex, pdMS_TO_TICKS(5)) != pdTRUE)
  {
    return;
  }
  ++s_state.comm_pings;
  s_state.last_comm_core = core;
  changed();
  xSemaphoreGive(s_mutex);
}

/**
 * @brief 在互斥锁保护下复制共享设备状态，检查逐路压力龄期并将过期样本标记无效。
 * @param[out] out 输出。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool device_state_snapshot(pillow_device_snapshot_t *out)
{
  if (!out || !s_mutex || xSemaphoreTake(s_mutex, pdMS_TO_TICKS(5)) != pdTRUE)
  {
    return false;
  }
  *out = s_state;
  xSemaphoreGive(s_mutex);
  int64_t now = esp_timer_get_time(); /* now：当前时间。 */
  for (unsigned i = 0; i < 8; ++i)
  {
    if (out->pressure[i].valid &&
      (out->pressure[i].acquired_us <= 0 || out->pressure[i].acquired_us > now ||
        now - out->pressure[i].acquired_us > (int64_t)CONFIG_PILLOW_SNAPSHOT_MAX_AGE_MS * 1000))
    {
      out->pressure[i].valid = false;
      out->pressure[i].error = PRESSURE_STALE;
      out->pressure_valid_mask &= (uint8_t)~(1U << i);
    }
  }
  return true;
}

/**
 * @brief 将压力帧的通道数据和有效位写入共享设备状态，并更新快照变化标记。
 * @param[in] frame 帧。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void device_state_publish_pressure(const pillow_pressure_frame_t *frame)
{
  if (!frame || !s_mutex || xSemaphoreTake(s_mutex, pdMS_TO_TICKS(5)) != pdTRUE)
  {
    return;
  }
  s_state.pressure_valid_mask = frame->valid_mask;
  memcpy(s_state.pressure, frame->channel, sizeof(s_state.pressure));
  for (unsigned i = 0; i < 8; ++i)
  {
    s_state.pressure_pa[i] = frame->channel[i].pressure_pa;
  }
  changed();
  xSemaphoreGive(s_mutex);
}
