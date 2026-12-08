/**
 * @file device_state.h
 * @brief 设备 状态接口声明。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "pressure_data.h"

typedef struct
{
  uint32_t sequence, control_ticks,
    comm_pings; /* sequence：序号；control_ticks：控制 计数；comm_pings：通信 pings。 */
  int last_control_core,
    last_comm_core;     /* last_control_core：上次 控制 核；last_comm_core：上次 通信 核。 */
  int64_t published_us; /* published_us：已发布快照 微秒。 */
  bool ble_connected, power_inhibited,
    physical_safe_confirmed;   /* ble_connected：BLE 连接标志；power_inhibited：功率
                                  禁能标志；physical_safe_confirmed：物理 安全 确认标志。 */
  uint8_t pressure_valid_mask; /* pressure_valid_mask：压力 有效标志 位掩码。 */
  int32_t pressure_pa[8];      /* pressure_pa：压力 帕。 */
  pillow_pressure_sample_t pressure[8]; /* pressure：压力。 */
} pillow_device_snapshot_t;

/**
 * @brief 创建共享状态互斥锁，记录板级安全状态并设置初始核心标记及各通道压力未就绪状态。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t device_state_init(void);
/**
 * @brief 在互斥锁保护下更新 BLE 连接标志，并标记设备状态变化。
 * @param[in] connected 连接标志。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void device_state_set_ble_connected(bool connected);
/**
 * @brief 记录控制任务运行核心并累计控制节拍，更新设备状态版本。
 * @param[in] core 核。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void device_state_control_tick(int core);
/**
 * @brief 记录通信任务应答核心并累计跨核探测应答次数，更新设备状态版本。
 * @param[in] core 核。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void device_state_ack_ping(int core);
/**
 * @brief 在互斥锁保护下复制共享设备状态，检查逐路压力龄期并将过期样本标记无效。
 * @param[out] out 输出。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool device_state_snapshot(pillow_device_snapshot_t *out);
/**
 * @brief 将压力帧的通道数据和有效位写入共享设备状态，并更新快照变化标记。
 * @param[in] frame 帧。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void device_state_publish_pressure(const pillow_pressure_frame_t *frame);
