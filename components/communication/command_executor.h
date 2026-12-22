/**
 * @file command_executor.h
 * @brief BLE 与 MQTT 共用的指令执行入口
 * @author zhang
 * @date 2026-12-17
 */
#pragma once
#include "protocol_parser.h"
#include "pressure_target.h"
#include "pillow_protocol_defs.h"

#define PILLOW_STATUS_BYTES (1 + 2 * PILLOW_PRESSURE_CHANNEL_COUNT) /* 姿态和八路压力。 */

/**
 * @brief 读取当前实测压力并编码固定长度状态。
 * @param[out] data 状态数据。
 * @return 所有已装通道可编码时返回 true。
 */
bool pillow_read_status(uint8_t data[PILLOW_STATUS_BYTES]);

typedef struct
{
  target_source_t source;                                           /* 原始链路。 */
  uint32_t session;                                                 /* 连接代次。 */
  const uint8_t *data;                                              /* 重组后的业务载荷。 */
  size_t length;                                                    /* 业务载荷长度。 */
  uint16_t conn;                                                    /* 蓝牙连接句柄，MQTT 忽略。 */
  uint8_t seq;                                                      /* 请求序号。 */
  int (*send)(uint16_t, uint8_t, uint8_t, const uint8_t *, size_t); /* 原链路应答。 */
  void (*network)(uint16_t, uint8_t, const pillow_ble_command_t *); /* 链路配网事务。 */
  void (*report)(const pillow_ble_command_t *);                     /* 更新本链路定时器。 */
  void (*ota)(uint8_t, const uint8_t *, size_t);                    /* 仅 MQTT 支持云端升级。 */
} cmd_link_t;

/**
 * @brief 统一执行已通过鉴权和仲裁的下行命令。
 * @param[in] link 请求链路及应答接口。
 * @param[in] command 已校验的业务参数，升级由专用接口校验。
 * @return 无，结果通过原链路返回。
 * @note 同步借用输入，异步事务自行复制数据。
 */
void pillow_command_execute(const cmd_link_t *link, const pillow_ble_command_t *command);

/**
 * @brief 在原链路任务中发送调压结果，离线时回收失效结果。
 * @param[in] link 当前链路，离线时发送函数为空。
 * @return 无。
 */
void command_poll_targets(const cmd_link_t *link);
