/**
 * @file ble_gatt.c
 * @brief BLE gatt实现。
 * @author zhang
 * @date 2026-12-08
 */
#include "ble_gatt.h"
#include "ble_security.h"
#include "mqtt_service.h"
#include "fault_report.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_npl.h"

#include <inttypes.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "host/ble_att.h"
#include "host/ble_hs.h"
#include "host/ble_hs_mbuf.h"
#include "host/ble_uuid.h"
#include "os/os_mbuf.h"
#include "ble_profile.h"

static const char *TAG = "pillow_gatt"; /* TAG：日志标签。 */
static const ble_uuid128_t s_service_uuid =
  PILLOW_BLE_SERVICE_UUID_INIT; /* s_service_uuid：服务 uuid。 */
static const ble_uuid128_t s_notify_uuid =
  PILLOW_BLE_NOTIFY_UUID_INIT; /* s_notify_uuid：通知 uuid。 */
static const ble_uuid128_t s_write_uuid =
  PILLOW_BLE_WRITE_UUID_INIT; /* s_write_uuid：写入 uuid。 */
#if PILLOW_BLE_SECURITY_ENABLED
static const ble_uuid128_t s_security_uuid = BLE_UUID128_INIT(0x01, 0xc3, 0x41, 0x90, 0x7e, 0x2b,
  0xd5, 0xa6, 0x91, 0x4c, 0x2b, 0x8e, 0x01, 0x10, 0x3a, 0x7f); /* s_security_uuid：安全 uuid。 */
#endif
static uint16_t s_notify_value_handle; /* s_notify_value_handle：通知 数值 句柄。 */
static uint16_t s_notify_conn_handle =
  BLE_HS_CONN_HANDLE_NONE;                             /* s_notify_conn_handle：通知 连接 句柄。 */
static char s_device_id[13];                           /* s_device_id：设备 标识。 */
static pillow_ble_command_handler_t s_command_handler; /* s_command_handler：命令 处理器。 */
static struct ble_npl_callout s_fault_timer;           /* NimBLE主机队列上的故障发送定时器。 */
static fault_report_stream_t s_fault_stream;           /* BLE独立变化游标，成功发送后提交。 */

/* 8 frame bytes + 5 string lengths + 2 port bytes + maximum strings. */
enum
{
  HEX_MIN_BYTES = PILLOW_WIRE_FRAME_OVERHEAD,
  HEX_MAX_BYTES = PILLOW_WIRE_FRAME_MAX_BYTES + 64
};

/* One connection; all protocol APIs run on the NimBLE host task. */
static struct
{
  uint8_t bytes[HEX_MAX_BYTES]; /* bytes：字节。 */
  size_t length;                /* length：长度。 */
  int64_t started_at;           /* started_at：已启动 时刻。 */
  int64_t last_part_at;         /* last_part_at：上次 part 时刻。 */
} s_rx;                         /* s_rx：接收。 */

/**
 * @brief 将连续两个字节按大端顺序组合为 16 位无符号整数。
 * @param[in] p 指针。
 * @return 返回 uint16_t 类型的计算或查询结果，具体取值见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static uint16_t read_be16(const uint8_t *p)
{
  return ((uint16_t)p[0] << 8) | p[1];
}

/**
 * @brief 将 BLE 接收缓冲区的有效长度清零，丢弃尚未组装完成的帧。
 * @return 无返回值。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static void reset_rx(void)
{
  s_rx.length = 0;
}

/**
 * @brief 取消 BLE 通信优先状态，清空接收缓存并撤销通知连接句柄。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void pillow_ble_gatt_reset_link(void)
{
  pillow_mqtt_set_ble_priority(false);
  reset_rx();
  s_notify_conn_handle = BLE_HS_CONN_HANDLE_NONE;
  s_fault_stream = (fault_report_stream_t){ 0 };
}

/**
 * @brief 记录通知特征的订阅连接，并根据链路安全和授权状态更新 BLE 通信优先标志。
 * @param[in] conn_handle 连接 句柄。
 * @param[in] attr_handle attr 句柄。
 * @param[in] notify 通知。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void pillow_ble_gatt_on_subscribe(uint16_t conn_handle, uint16_t attr_handle, bool notify)
{
  if (attr_handle != s_notify_value_handle)
  {
    return;
  }
  if (notify)
  {
    if (s_notify_conn_handle != conn_handle)
    {
      s_fault_stream = (fault_report_stream_t){ 0 };
    }
    s_notify_conn_handle = conn_handle;
  }
  else if (s_notify_conn_handle == conn_handle)
  {
    s_notify_conn_handle = BLE_HS_CONN_HANDLE_NONE;
  }
  pillow_mqtt_set_ble_priority(notify && pillow_ble_security_can_transfer(conn_handle) &&
    pillow_ble_security_is_authorized(conn_handle));
}

/**
 * @brief 保存业务命令处理回调，供 GATT 模块持有调用方注册的处理入口。
 * @param[in] handler 处理器。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void pillow_ble_gatt_set_command_handler(pillow_ble_command_handler_t handler)
{
  s_command_handler = handler;
}

/* All defined uplink frames fit in a single buffer; status (25 bytes) is
 * split into two notifications when the negotiated ATT MTU is only 23. */
/**
 * @brief 校验响应长度和链路状态，构造带 CRC 的协议帧，按协商 MTU 分片发送 BLE 通知。
 * @param[in] conn_handle 连接 句柄。
 * @param[in] cmd 命令。
 * @param[in] data 数据。
 * @param[in] length 长度。
 * @return 返回 int 类型的计算或查询结果，具体取值见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
int pillow_ble_gatt_send(uint16_t conn_handle, uint8_t cmd, const uint8_t *data, size_t length)
{
  size_t expected; /* expected：预期值。 */
  switch (cmd)
  {
  case PILLOW_WIRE_CMD_ACK:
    expected = PILLOW_WIRE_ACK_BYTES;
    break;
  case PILLOW_WIRE_CMD_PRESSURE:
  case PILLOW_WIRE_CMD_REALTIME_PRESSURE:
    expected = PILLOW_WIRE_PRESSURE_STATUS_PREFIX_BYTES +
      PILLOW_WIRE_PRESSURE_VALUE_BYTES * PILLOW_PRESSURE_CHANNEL_COUNT;
    break;
  case PILLOW_WIRE_CMD_ADJUSTMENT_STATUS:
    expected = PILLOW_WIRE_ADJUSTMENT_STATUS_BYTES;
    break;
  case PILLOW_WIRE_CMD_RESULT:
    if (!data || length < PILLOW_WIRE_FAULT_QUERY_PREFIX_BYTES ||
      length > FAULT_REPORT_QUERY_BYTES || data[0] != PILLOW_WIRE_CMD_QUERY_FAULTS ||
      data[1] != PILLOW_WIRE_STAGE_COMPLETE || data[2] != (PILLOW_WIRE_RESULT_OK >> 8) ||
      data[3] != (PILLOW_WIRE_RESULT_OK & 0xff) ||
      length != PILLOW_WIRE_FAULT_QUERY_PREFIX_BYTES + PILLOW_WIRE_FAULT_ENTRY_BYTES * data[4])
    {
      return BLE_HS_EINVAL;
    }
    expected = length;
    break;
  case PILLOW_WIRE_CMD_FAULT_EVENT:
    expected = PILLOW_WIRE_FAULT_EVENT_BYTES;
    break;
  default:
    return BLE_HS_EINVAL;
  }
  if (length != expected || data == NULL)
  {
    return BLE_HS_EINVAL;
  }
  if (!pillow_ble_security_can_transfer(conn_handle))
  {
    return BLE_HS_EAUTHEN;
  }
  if (s_notify_conn_handle != conn_handle)
  {
    return BLE_HS_ENOTCONN;
  }
  uint16_t mtu = ble_att_mtu(conn_handle); /* mtu：mtu。 */
  if (mtu < BLE_ATT_MTU_DFLT)
  {
    return BLE_HS_ENOTCONN;
  }
  uint8_t
    frame[PILLOW_WIRE_FRAME_OVERHEAD + FAULT_REPORT_QUERY_BYTES]; /* 共用编码器输出的完整帧。 */
  if (!pillow_protocol_encode(cmd, data, length, frame, sizeof(frame)))
  {
    return BLE_HS_EINVAL;
  }
  size_t chunk_max = mtu - 3; /* chunk_max：分块 最大。 */
  for (size_t offset = 0; offset < PILLOW_WIRE_FRAME_OVERHEAD + length;)
  {
    size_t count = PILLOW_WIRE_FRAME_OVERHEAD + length - offset; /* count：数量。 */
    if (count > chunk_max)
    {
      count = chunk_max;
    }
    struct os_mbuf *om = ble_hs_mbuf_from_flat(frame + offset, (uint16_t)count); /* om：om。 */
    if (!om)
    {
      return BLE_HS_ENOMEM;
    }
    int rc = ble_gatts_notify_custom(conn_handle, s_notify_value_handle, om); /* rc：返回码。 */
    if (rc)
    {
      return rc;
    }
    offset += count;
  }
  return 0;
}

/**
 * @brief 在NimBLE主机任务发送发生/恢复事件，断链后重新同步当前活动集合。
 * @param[in] event NPL定时事件。
 * @return 无返回值。
 * @note 每次最多8条，发送失败不推进游标；不从Core1直接访问BLE。
 */
static void report_faults(struct ble_npl_event *event)
{
  (void)event;
  if (s_notify_conn_handle != BLE_HS_CONN_HANDLE_NONE &&
    pillow_ble_security_can_transfer(s_notify_conn_handle))
  {
    for (unsigned i = 0; i < 8; ++i)
    {
      fault_report_stream_t pending = s_fault_stream; /* 可回滚的发送游标副本。 */
      uint8_t data[PILLOW_WIRE_FAULT_EVENT_BYTES];    /* 单条0x85 DATA。 */
      if (!fault_report_next(&pending, data))
      {
        s_fault_stream = pending;
        break;
      }
      if (pillow_ble_gatt_send(
            s_notify_conn_handle, PILLOW_WIRE_CMD_FAULT_EVENT, data, sizeof(data)) != 0)
      {
        break;
      }
      s_fault_stream = pending;
    }
  }
  int rc = ble_npl_callout_reset(
    &s_fault_timer, ble_npl_time_ms_to_ticks32(200)); /* 有界发送周期，不改变采样周期。 */
  if (rc != 0)
  {
    ESP_LOGE(TAG, "Fault timer reset failed: rc=%d", rc);
  }
}

/* Diagnostic-only: no persistence, clock changes, network setup or actuation.
 * Print full parsed provisioning fields for parser verification. */
/**
 * @brief 按命令类型记录解析后的业务字段，对 Wi-Fi 和 MQTT 密码仅记录长度。
 * @param[in] command 命令。
 * @return 无返回值。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static void log_command(const pillow_ble_command_t *command)
{
  switch (command->cmd)
  {
  case PILLOW_WIRE_CMD_SET_BASIC:
    ESP_LOGI(TAG, "CMD 0x01 user basics: sex=%u (%s) height=%u cm weight=%u kg",
      (unsigned)command->basic.sex, command->basic.sex == PILLOW_WIRE_SEX_MALE ? "male" : "female",
      (unsigned)command->basic.height_cm, (unsigned)command->basic.weight_kg);
    break;
  case PILLOW_WIRE_CMD_SET_SLEEP:
    ESP_LOGI(TAG, "CMD 0x02 user parameters: shoulder_width=%u cm mattress=%u (%s) posture=%u (%s)",
      (unsigned)command->sleep.shoulder_width_cm, (unsigned)command->sleep.mattress_firmness,
      command->sleep.mattress_firmness == PILLOW_WIRE_MATTRESS_SOFT     ? "soft" :
        command->sleep.mattress_firmness == PILLOW_WIRE_MATTRESS_MEDIUM ? "medium" :
                                                                          "hard",
      (unsigned)command->sleep.preferred_posture,
      command->sleep.preferred_posture == PILLOW_WIRE_POSTURE_SUPINE ? "supine" : "side");
    break;
  case PILLOW_WIRE_CMD_QUERY_PRESSURE:
    ESP_LOGI(TAG, "CMD 0x03 status query (no payload)");
    break;
  case PILLOW_WIRE_CMD_SET_TIME:
    ESP_LOGI(
      TAG, "CMD 0x04 time sync: unix_time=%" PRIu32 " UTC seconds", command->unix_time_seconds);
    break;
  case PILLOW_WIRE_CMD_SET_NETWORK:
    ESP_LOGI(TAG, "CMD 0x05 network config:");
    ESP_LOGI(TAG, "  ssid=\"%s\" bytes=%zu", command->network.ssid, strlen(command->network.ssid));
    ESP_LOGI(TAG, "  wifi_password=<redacted> bytes=%zu", strlen(command->network.password));
    ESP_LOGI(
      TAG, "  server=\"%s\" bytes=%zu", command->network.server, strlen(command->network.server));
    ESP_LOGI(TAG, "  port=%u", (unsigned)command->network.port);
    ESP_LOGI(TAG, "  mqtt_username=\"%s\" bytes=%zu", command->network.mqtt_username,
      strlen(command->network.mqtt_username));
    ESP_LOGI(TAG, "  mqtt_password=<redacted> bytes=%zu", strlen(command->network.mqtt_password));
    break;
  case PILLOW_WIRE_CMD_SET_PRESSURE:
    ESP_LOGI(TAG, "CMD 0x06 airbag pressure targets (Pa; 0=skip channel)");
    for (unsigned i = 0; i < PILLOW_PRESSURE_CHANNEL_COUNT; ++i)
    {
      ESP_LOGI(TAG, "  G%u=%u Pa%s", i + 1, (unsigned)command->pressure_pa[i],
        command->pressure_pa[i] == 0 ? " (skip)" : "");
    }
    break;
  case PILLOW_WIRE_CMD_STOP:
    ESP_LOGI(TAG, "CMD 0x07 stop adjustment (no payload)");
    break;
  case PILLOW_WIRE_CMD_SET_MODE:
    ESP_LOGI(TAG, "CMD 0x08 work mode: mode=%u (%s)", (unsigned)command->work_mode,
      command->work_mode == PILLOW_WIRE_MODE_MANUAL ? "manual" : "automatic adaptation");
    break;
  case PILLOW_WIRE_CMD_QUERY_SETTINGS:
    ESP_LOGI(TAG, "CMD 0x09 saved settings query: type=0x%02X (%s)", (unsigned)command->query_type,
      command->query_type == PILLOW_WIRE_QUERY_BASIC ?
        "user basics" :
        command->query_type == PILLOW_WIRE_QUERY_SLEEP ?
        "user parameters" :
        command->query_type == PILLOW_WIRE_QUERY_PRESSURE ?
        "saved pressure targets (document says seven channels)" :
        "all");
    break;
  case PILLOW_WIRE_CMD_SET_REPORTING:
    ESP_LOGI(TAG, "CMD 0x0A realtime reporting: enabled=%u period=%u ms",
      (unsigned)command->reporting.enabled, (unsigned)command->reporting.period_ms);
    break;
  case PILLOW_WIRE_CMD_QUERY_DEVICE:
    ESP_LOGI(TAG, "CMD 0x0B device info query (no payload)");
    break;
  case PILLOW_WIRE_CMD_QUERY_NETWORK:
    ESP_LOGI(TAG, "CMD 0x0C network status query (no payload)");
    break;
  case PILLOW_WIRE_CMD_QUERY_FAULTS:
    ESP_LOGI(TAG, "CMD 0x0E active faults query (no payload)");
    break;
  default:
    break;
  }
  if (command->cmd != PILLOW_WIRE_CMD_SET_NETWORK || !PILLOW_MQTT_ENABLED)
  {
    ESP_LOGI(TAG, "Diagnostic only: command not executed; receipt ACK only");
  }
}

/**
 * @brief 解码已组装的 BLE 命令帧，记录命令并提交网络配置，发送表示收到命令的 ACK。
 * @param[in] conn_handle 连接 句柄。
 * @param[in] length 长度。
 * @return 无返回值。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static void process_frame(uint16_t conn_handle, size_t length)
{
  pillow_ble_command_t command = { 0 };                   /* command：命令。 */
  uint8_t cmd = s_rx.bytes[PILLOW_WIRE_FRAME_CMD_OFFSET]; /* cmd：命令。 */
  if (!pillow_protocol_decode(
        cmd, s_rx.bytes + PILLOW_WIRE_FRAME_DATA_OFFSET, length - HEX_MIN_BYTES, &command))
  {
    ESP_LOGW(TAG, "HEX rejected: unsupported command or invalid data cmd=0x%02X", cmd);
    return;
  }
  ESP_LOGI(TAG, "HEX parsed: cmd=0x%02X data_bytes=%zu", cmd, length - HEX_MIN_BYTES);
  /* Intentionally bypass the business hook in diagnostic-only mode. */
  log_command(&command);
  if (command.cmd == PILLOW_WIRE_CMD_SET_NETWORK && PILLOW_MQTT_ENABLED)
  {
    esp_err_t err = pillow_mqtt_configure(&command); /* err：错误码。 */
    if (err != ESP_OK)
    {
      ESP_LOGW(TAG, "Network configuration not queued: %s", esp_err_to_name(err));
      return;
    }
    ESP_LOGI(TAG, "Network configuration queued; ACK confirms receipt, not connection success");
  }
  int rc = pillow_ble_gatt_send(
    conn_handle, PILLOW_WIRE_CMD_ACK, &cmd, PILLOW_WIRE_ACK_BYTES); /* rc：返回码。 */
  if (rc)
  {
    ESP_LOGW(TAG, "HEX ACK not sent: cmd=0x%02X rc=%d", cmd, rc);
  }
  else
  {
    ESP_LOGI(TAG, "HEX receipt ACK sent: cmd=0x80 original_cmd=0x%02X", cmd);
    if (cmd == PILLOW_WIRE_CMD_QUERY_FAULTS)
    {
      uint8_t data[FAULT_REPORT_QUERY_BYTES];  /* 同一活动集合的查询结果。 */
      size_t bytes = fault_report_query(data); /* 含0x84固定结果前缀。 */
      rc = pillow_ble_gatt_send(conn_handle, PILLOW_WIRE_CMD_RESULT, data, bytes);
      if (rc != 0)
      {
        ESP_LOGW(TAG, "Fault query response failed: rc=%d", rc);
      }
    }
  }
}

/**
 * @brief 移除接收缓冲区前部已消费或无效的字节，将剩余数据前移以继续组帧。
 * @param[in] count 数量。
 * @return 无返回值。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static void discard_prefix(size_t count)
{
  s_rx.length -= count;
  memmove(s_rx.bytes, s_rx.bytes + count, s_rx.length);
}

/**
 * @brief 逐字节组装 BLE 帧，检查帧头、长度、版本和 CRC，处理完整帧并丢弃无效前缀。
 * @param[in] conn_handle 连接 句柄。
 * @param[in] byte 字节。
 * @param[in] now 当前时间。
 * @return 无返回值。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static void receive_hex_byte(uint16_t conn_handle, uint8_t byte, int64_t now)
{
  if (s_rx.length == 0)
  {
    s_rx.started_at = now;
  }
  s_rx.bytes[s_rx.length++] = byte;
  s_rx.last_part_at = now;
  for (;;)
  {
    if (s_rx.length && s_rx.bytes[0] != PILLOW_WIRE_FRAME_MAGIC)
    {
      discard_prefix(1);
      continue;
    }
    if (s_rx.length < 2)
    {
      return;
    }
    if (s_rx.bytes[1] != PILLOW_WIRE_FRAME_MAGIC)
    {
      discard_prefix(1);
      continue;
    }
    if (s_rx.length < 4)
    {
      return;
    }
    size_t length = read_be16(s_rx.bytes + PILLOW_WIRE_FRAME_LENGTH_OFFSET); /* length：长度。 */
    if (length < HEX_MIN_BYTES || length > HEX_MAX_BYTES)
    {
      ESP_LOGW(TAG, "HEX rejected: invalid frame length=%zu", length);
      discard_prefix(1);
      continue;
    }
    if (s_rx.length > PILLOW_WIRE_FRAME_VERSION_OFFSET &&
      s_rx.bytes[PILLOW_WIRE_FRAME_VERSION_OFFSET] != PILLOW_WIRE_FRAME_VERSION)
    {
      ESP_LOGW(TAG, "HEX rejected: unsupported protocol version");
      discard_prefix(1);
      continue;
    }
    if (s_rx.length < length)
    {
      return;
    }
    uint16_t calculated_crc = pillow_protocol_crc16(
      s_rx.bytes, length - PILLOW_WIRE_FRAME_CRC_BYTES); /* calculated_crc：calculated CRC。 */
    uint16_t received_crc =
      read_be16(s_rx.bytes + length - PILLOW_WIRE_FRAME_CRC_BYTES); /* received_crc：已接收 CRC。 */
    if (calculated_crc != received_crc)
    {
      ESP_LOGW(TAG, "HEX rejected: CRC mismatch calculated=0x%04X received=0x%04X",
        (unsigned)calculated_crc, (unsigned)received_crc);
      discard_prefix(1);
      continue;
    }
    process_frame(conn_handle, length);
    discard_prefix(length);
  }
}

/**
 * @brief 检查 BLE 加密状态和组帧超时，从写入载荷分块取出字节并交给协议组帧器。
 * @param[in] conn_handle 连接 句柄。
 * @param[in] attr_handle attr 句柄。
 * @param[in] payload payload。
 * @return 返回 int 类型的计算或查询结果，具体取值见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static int receive_write(uint16_t conn_handle, uint16_t attr_handle, const struct os_mbuf *payload)
{
  if (!pillow_ble_security_can_transfer(conn_handle))
  {
    reset_rx();
    ESP_LOGW(TAG, "BLE command rejected: link not encrypted conn=%u", conn_handle);
    return BLE_ATT_ERR_INSUFFICIENT_ENC;
  }
  uint8_t chunk[64];                          /* chunk：分块。 */
  const int length = OS_MBUF_PKTLEN(payload); /* length：长度。 */
  const int64_t now = esp_timer_get_time();   /* now：当前时间。 */
  if (s_rx.length && (now - s_rx.last_part_at >= 10000000 || now - s_rx.started_at >= 60000000))
  {
    ESP_LOGW(TAG, "HEX receive timeout; resetting partial frame");
    reset_rx();
  }
  ESP_LOGI(
    TAG, "HEX Write: conn=%u attr=%u len=%d", (unsigned)conn_handle, (unsigned)attr_handle, length);
  for (int offset = 0; offset < length;)
  {
    int count = length - offset; /* count：数量。 */
    if (count > (int)sizeof(chunk))
    {
      count = sizeof(chunk);
    }
    if (os_mbuf_copydata(payload, offset, count, chunk))
    {
      ESP_LOGE(TAG, "HEX Write copy failed: offset=%d count=%d", offset, count);
      reset_rx();
      return BLE_ATT_ERR_UNLIKELY;
    }
    for (int i = 0; i < count; ++i)
    {
      receive_hex_byte(conn_handle, chunk[i], now);
    }
    offset += count;
  }
  if (s_rx.length >= 4)
  {
    ESP_LOGI(TAG, "HEX RX pending: buffered=%zu expected=%u", s_rx.length,
      (unsigned)read_be16(s_rx.bytes + PILLOW_WIRE_FRAME_LENGTH_OFFSET));
  }
  else
  {
    ESP_LOGI(TAG, "HEX RX end: buffered=%zu (0=consumed or no frame header)", s_rx.length);
  }
  return 0;
}

/**
 * @brief 分发 GATT 特征访问，返回安全状态并接收命令写入，对其他读写请求返回权限错误。
 * @param[in] conn_handle 连接 句柄。
 * @param[in] attr_handle attr 句柄。
 * @param[in,out] ctxt ctxt。
 * @param[in,out] arg 参数。
 * @return 返回 int 类型的计算或查询结果，具体取值见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static int characteristic_access(
  uint16_t conn_handle, uint16_t attr_handle, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
  (void)arg;
#if PILLOW_BLE_SECURITY_ENABLED
  if (ble_uuid_cmp(ctxt->chr->uuid, &s_security_uuid.u) == 0 &&
    ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR)
  {
    if (!pillow_ble_security_can_transfer(conn_handle))
    {
      return BLE_ATT_ERR_INSUFFICIENT_ENC;
    }
    uint8_t status[5] = { 1, pillow_ble_security_is_encrypted(conn_handle),
      pillow_ble_security_is_bonded(conn_handle), pillow_ble_security_is_authenticated(conn_handle),
      pillow_ble_security_is_authorized(conn_handle) }; /* status：状态。 */
    if (os_mbuf_append(ctxt->om, status, sizeof(status)) == 0)
    {
      return 0;
    }
    else
    {
      return BLE_ATT_ERR_INSUFFICIENT_RES;
    }
  }
#endif
  if (ble_uuid_cmp(ctxt->chr->uuid, &s_write_uuid.u) == 0 &&
    ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR)
  {
    return receive_write(conn_handle, attr_handle, ctxt->om);
  }
  if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR)
  {
    return BLE_ATT_ERR_READ_NOT_PERMITTED;
  }
  return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
}

static const struct ble_gatt_chr_def s_characteristics[] = {
  {
    .uuid = &s_notify_uuid.u,
    .access_cb = characteristic_access,
    .flags = BLE_GATT_CHR_F_NOTIFY,
    .val_handle = &s_notify_value_handle,
  },
  {
    .uuid = &s_write_uuid.u,
    .access_cb = characteristic_access,
    .flags = BLE_GATT_CHR_F_WRITE
#if PILLOW_BLE_SECURITY_ENABLED
      | BLE_GATT_CHR_F_WRITE_ENC
#endif
    ,
#if PILLOW_BLE_SECURITY_ENABLED
    .min_key_size = 16,
#endif
  },
#if PILLOW_BLE_SECURITY_ENABLED
  {
    .uuid = &s_security_uuid.u,
    .access_cb = characteristic_access,
    .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC,
    .min_key_size = 16,
  },
#endif
  { 0 },
}; /* s_characteristics：characteristics。 */

static const struct ble_gatt_svc_def s_services[] = {
  {
    .type = BLE_GATT_SVC_TYPE_PRIMARY,
    .uuid = &s_service_uuid.u,
    .characteristics = s_characteristics,
  },
  { 0 },
}; /* s_services：服务集合。 */

/**
 * @brief 根据设备 MAC 准备特征数据，注册自定义 GATT 服务并保存通知特征句柄。
 * @param[in] factory_mac factory mac。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t pillow_ble_gatt_init(const uint8_t factory_mac[6])
{
  snprintf(s_device_id, sizeof(s_device_id), "%02X%02X%02X%02X%02X%02X", (unsigned)factory_mac[0],
    (unsigned)factory_mac[1], (unsigned)factory_mac[2], (unsigned)factory_mac[3],
    (unsigned)factory_mac[4], (unsigned)factory_mac[5]);
  /* Same registration sequence as ESP-IDF 6.1 nimble/bleprph. */
  int rc = ble_gatts_count_cfg(s_services); /* rc：返回码。 */
  if (rc != 0)
  {
    ESP_LOGE(TAG, "GATT resource configuration failed: rc=%d", rc);
    return ESP_FAIL;
  }
  rc = ble_gatts_add_svcs(s_services);
  if (rc != 0)
  {
    ESP_LOGE(TAG, "GATT service registration failed: rc=%d", rc);
    return ESP_FAIL;
  }
  ESP_LOGI(TAG, "Custom GATT service queued: %s", PILLOW_BLE_SERVICE_UUID_STR);
  ESP_LOGI(TAG, "BLE device_id=%s", s_device_id);
  ESP_LOGI(TAG, "BLE transport: HEX A5 A5, version=01, CRC-16/CCITT-FALSE");
  rc = ble_npl_callout_init(&s_fault_timer, nimble_port_get_dflt_eventq(), report_faults, NULL);
  if (rc != 0)
  {
    return ESP_FAIL;
  }
  rc = ble_npl_callout_reset(&s_fault_timer, ble_npl_time_ms_to_ticks32(200));
  if (rc != 0)
  {
    return ESP_FAIL;
  }
  return ESP_OK;
}
