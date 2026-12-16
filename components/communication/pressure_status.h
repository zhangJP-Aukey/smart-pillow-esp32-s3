/**
 * @file pressure_status.h
 * @brief BLE 和 MQTT 共用的状态载荷
 * @author zhang
 * @date 2026-12-16
 */
#pragma once

#include <string.h>
#include "board_pressure.h"
#include "sensor_service.h"
#include "pillow_protocol_defs.h"

#define PILLOW_STATUS_BYTES (1 + 2 * PILLOW_PRESSURE_CHANNEL_COUNT) /* 姿态和八路压力。 */

/**
 * @brief 读取当前实测压力并编码固定长度状态。
 * @param[out] data 状态数据。
 * @return 所有已装通道可编码时返回 true。
 */
static inline bool pillow_read_status(uint8_t data[PILLOW_STATUS_BYTES])
{
  pillow_pressure_frame_t snapshot; /* 已检查采样龄期的压力快照。 */
  if (sensor_service_get_pressure_frame(&snapshot) != ESP_OK ||
    (snapshot.valid_mask & BOARD_ZONE_MASK) != BOARD_ZONE_MASK)
  {
    return false;
  }
  memset(data, 0, PILLOW_STATUS_BYTES);
  data[0] = 0x04; /* 姿态分类未就绪，编码为未知。 */
  for (unsigned i = 0; i < BOARD_ZONE_COUNT; ++i)
  {
    int32_t pa = snapshot.channel[i].pressure_pa; /* 实测压力，单位 Pa。 */
    if (pa < 0 || pa > UINT16_MAX)
    {
      return false;
    }
    data[1 + 2 * i] = (uint8_t)(pa >> 8);
    data[2 + 2 * i] = (uint8_t)pa;
  }
  return true;
}
