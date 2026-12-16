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
#include "pressure_status.h"
#include "sensor_service.h"
#include <stdatomic.h>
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
  BLE_HS_CONN_HANDLE_NONE;                   /* s_notify_conn_handle：通知 连接 句柄。 */
static char s_device_id[13];                 /* s_device_id：设备 标识。 */
static struct ble_npl_callout s_fault_timer; /* NimBLE主机队列上的故障发送定时器。 */
static fault_report_stream_t s_fault_stream; /* BLE独立变化游标，成功发送后提交。 */

enum
{
  BLE_REPORT_DEFAULT_MS = 10000,                           /* 默认上报周期。 */
  BLE_POLL_MS = 200,                                       /* 故障和配网结果检查周期。 */
  BLE_REASSEMBLY_TIMEOUT_US = 3000000,                     /* 首片起算的重组期限。 */
};

static uint8_t s_physical_frame[PILLOW_BLE_V2_FRAME_MAX]; /* GATT 物理帧。 */

static struct
{
  uint8_t data[PILLOW_BLE_V2_DATA_MAX]; /* 重组后的业务数据。 */
  size_t length;                        /* 已接收的数据长度。 */
  int64_t started_at;                   /* 首片接收时间。 */
  uint8_t seq;                          /* 请求序号。 */
  uint8_t cmd;                          /* 请求命令字。 */
  uint8_t next;                         /* 下一分片索引，零表示无待重组请求。 */
} s_rx;                                 /* 主机任务持有的接收缓存。 */

static uint8_t s_report_seq = 0x80;                  /* 主动上报序号。 */
static uint16_t s_report_ms = BLE_REPORT_DEFAULT_MS; /* 当前连接的上报周期。 */
static int64_t s_next_report_us;                     /* 下次周期上报时间。 */
static uint32_t s_config_token;                      /* 跨连接递增的配网编号。 */
static uint8_t s_config_seq;                         /* 当前连接等待的配网序号。 */
static atomic_uint s_config_result;                  /* 由网络任务发布的配网编号和结果。 */

/**
 * @brief 丢弃当前分片组。
 */
static void reset_rx(void)
{
  s_rx.next = 0;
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
  s_report_seq = 0x80;
  s_report_ms = BLE_REPORT_DEFAULT_MS;
  s_next_report_us = 0;
  s_config_seq = 0;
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
      s_next_report_us = esp_timer_get_time() + (int64_t)s_report_ms * 1000;
    }
    s_notify_conn_handle = conn_handle;
  }
  else if (s_notify_conn_handle == conn_handle)
  {
    reset_rx();
    s_notify_conn_handle = BLE_HS_CONN_HANDLE_NONE;
  }
  pillow_mqtt_set_ble_priority(notify && pillow_ble_security_can_transfer(conn_handle) &&
    pillow_ble_security_is_authorized(conn_handle));
}

/**
 * @brief 按协商 MTU 发送带独立 CRC 的 V2 通知。
 * @param[in] conn 当前连接。
 * @param[in] seq 请求或主动上报序号。
 * @param[in] cmd 上行命令字。
 * @param[in] data 业务数据。
 * @param[in] length 业务数据长度。
 * @return NimBLE 发送结果。
 */
static int send_frame(uint16_t conn, uint8_t seq, uint8_t cmd, const uint8_t *data, size_t length)
{
  uint16_t mtu = ble_att_mtu(conn); /* 实际协商 MTU。 */
  if (s_notify_conn_handle != conn || mtu < BLE_ATT_MTU_DFLT)
  {
    return BLE_HS_ENOTCONN;
  }
  if (!pillow_ble_security_can_transfer(conn))
  {
    return BLE_HS_EAUTHEN;
  }
  if (!data || !length || length > PILLOW_BLE_V2_DATA_MAX)
  {
    return BLE_HS_EINVAL;
  }
  size_t budget = mtu - 3 - PILLOW_BLE_V2_OVERHEAD; /* 本片数据预算。 */
  if (budget > PILLOW_BLE_V2_DATA_MAX)
  {
    budget = PILLOW_BLE_V2_DATA_MAX;
  }
  uint8_t frame[PILLOW_BLE_V2_FRAME_MAX]; /* 单条物理帧。 */
  uint8_t index = 0;                      /* 分片索引。 */
  for (size_t offset = 0; offset < length; ++index)
  {
    size_t count = length - offset; /* 尚未发送的数据长度。 */
    uint8_t ctrl = index;           /* 单包及尾片不置继续标志。 */
    if (count > budget)
    {
      count = budget;
      ctrl |= PILLOW_BLE_V2_MORE;
    }
    pillow_ble_v2_frame_t part = {
      .seq = seq, .ctrl = ctrl, .cmd = cmd, .data = data + offset, .length = count
    }; /* 本片描述。 */
    size_t bytes = pillow_protocol_ble_v2_encode(&part, frame, sizeof(frame)); /* 帧长。 */
    if (!bytes)
    {
      return BLE_HS_EINVAL;
    }
    struct os_mbuf *om = ble_hs_mbuf_from_flat(frame, (uint16_t)bytes); /* 通知缓存。 */
    if (!om)
    {
      return BLE_HS_ENOMEM;
    }
    int rc = ble_gatts_notify_custom(conn, s_notify_value_handle, om); /* 通知结果。 */
    if (rc)
    {
      return rc;
    }
    offset += count;
  }
  return 0;
}

/**
 * @brief 分配循环的主动上报序号。
 * @return 0x80 至 0xFE 的序号。
 */
static uint8_t next_report_seq(void)
{
  uint8_t seq = s_report_seq++; /* 本次上报序号。 */
  if (s_report_seq == UINT8_MAX)
  {
    s_report_seq = 0x80;
  }
  return seq;
}

/**
 * @brief 发送短格式执行结果及可选查询数据。
 * @param[in] conn 当前连接。
 * @param[in] seq 原请求序号。
 * @param[in] cmd 原命令字。
 * @param[in] stage 执行阶段。
 * @param[in] code 执行结果。
 * @param[in] extra 附加数据。
 * @param[in] length 附加数据长度。
 * @return NimBLE 发送结果。
 */
static int send_result(uint16_t conn, uint8_t seq, uint8_t cmd, uint8_t stage, uint8_t code,
  const uint8_t *extra, size_t length)
{
  uint8_t data[PILLOW_WIRE_RESULT_PREFIX_BYTES + 2] = { cmd, stage, code, 0 }; /* 执行结果。 */
  if (length > sizeof(data) - PILLOW_WIRE_RESULT_PREFIX_BYTES)
  {
    return BLE_HS_EINVAL;
  }
  if (length)
  {
    memcpy(data + PILLOW_WIRE_RESULT_PREFIX_BYTES, extra, length);
  }
  return send_frame(
    conn, seq, PILLOW_WIRE_CMD_RESULT, data, PILLOW_WIRE_RESULT_PREFIX_BYTES + length);
}

/**
 * @brief 从网络任务发布配网终态，由 NimBLE 主机发送。
 * @param[in] token 原配网任务编号。
 * @param[in] code 协议结果码。
 */
static void config_completed(uint32_t token, uint8_t code)
{
  atomic_store(&s_config_result, (token << 8) | code);
}

/**
 * @brief 发送当前会话的配网终态和周期状态。
 * @param[in] conn 当前连接。
 * @param[in] now 当前微秒时间。
 */
static void report_status(uint16_t conn, int64_t now)
{
  unsigned completed = atomic_load(&s_config_result); /* 网络任务最新配网结果。 */
  if (s_config_seq && (completed >> 8) == s_config_token)
  {
    uint8_t code = (uint8_t)completed;          /* 配网结果码。 */
    uint8_t stage = PILLOW_WIRE_STAGE_COMPLETE; /* 配网终态。 */
    if (code != PILLOW_WIRE_RESULT_OK)
    {
      stage = PILLOW_WIRE_STAGE_FAILED;
    }
    if (send_result(conn, s_config_seq, PILLOW_WIRE_CMD_SET_NETWORK, stage, code, NULL, 0) == 0)
    {
      s_config_seq = 0;
    }
  }
  if (s_report_ms && now >= s_next_report_us)
  {
    uint8_t data[PILLOW_STATUS_BYTES]; /* 周期状态载荷。 */
    s_next_report_us = now + (int64_t)s_report_ms * 1000;
    if (pillow_read_status(data))
    {
      (void)send_frame(conn, next_report_seq(), PILLOW_WIRE_CMD_PRESSURE, data, sizeof(data));
    }
  }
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
  int64_t now = esp_timer_get_time(); /* 当前微秒时间。 */
  if (s_rx.next && now - s_rx.started_at >= BLE_REASSEMBLY_TIMEOUT_US)
  {
    reset_rx();
  }
  if (s_notify_conn_handle != BLE_HS_CONN_HANDLE_NONE &&
    pillow_ble_security_can_transfer(s_notify_conn_handle))
  {
    report_status(s_notify_conn_handle, now);
    for (unsigned i = 0; i < 8; ++i)
    {
      fault_report_stream_t pending = s_fault_stream; /* 可回滚的发送游标副本。 */
      uint8_t data[PILLOW_WIRE_FAULT_EVENT_BYTES];    /* 单条0x85 DATA。 */
      if (!fault_report_next(&pending, data))
      {
        s_fault_stream = pending;
        break;
      }
      if (send_frame(s_notify_conn_handle, next_report_seq(), PILLOW_WIRE_CMD_FAULT_EVENT, data,
            sizeof(data)) != 0)
      {
        break;
      }
      s_fault_stream = pending;
    }
  }
  int rc = ble_npl_callout_reset(
    &s_fault_timer, ble_npl_time_ms_to_ticks32(BLE_POLL_MS)); /* 有界发送周期，不改变采样周期。 */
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
 * @brief 解析完整业务数据并使用原请求序号回执。
 * @param[in] conn 当前连接。
 * @param[in] seq 请求序号。
 * @param[in] cmd 请求命令字。
 * @param[in] data 请求数据。
 * @param[in] length 请求数据长度。
 */
static void process_frame(uint16_t conn, uint8_t seq, uint8_t cmd, const uint8_t *data, size_t length)
{
  pillow_ble_command_t command = { 0 }; /* 共享的业务命令结构。 */
  if (!pillow_protocol_decode(cmd, data, length, &command))
  {
    uint8_t code = PILLOW_WIRE_RESULT_INVALID_PARAMETER; /* 已知命令的参数错误。 */
    if (cmd == PILLOW_WIRE_CMD_RESERVED || cmd == 0 || cmd > PILLOW_WIRE_CMD_QUERY_FAULTS)
    {
      code = PILLOW_WIRE_RESULT_UNSUPPORTED;
    }
    (void)send_result(conn, seq, cmd, PILLOW_WIRE_STAGE_FAILED, code, NULL, 0);
    return;
  }

  log_command(&command);
  if (cmd == PILLOW_WIRE_CMD_SET_NETWORK)
  {
    if (s_config_seq)
    {
      (void)send_result(conn, seq, cmd, PILLOW_WIRE_STAGE_FAILED, PILLOW_WIRE_RESULT_BUSY, NULL, 0);
      return;
    }
    uint32_t token = s_config_token % 0xFFFFFF + 1; /* 24 位任务编号，避开零值。 */
    esp_err_t err = pillow_mqtt_configure(&command, token, config_completed); /* 任务提交结果。 */
    if (err != ESP_OK)
    {
      uint8_t code = PILLOW_WIRE_RESULT_BUSY; /* 配网工作槽不可用。 */
      if (err == ESP_ERR_INVALID_ARG)
      {
        code = PILLOW_WIRE_RESULT_INVALID_PARAMETER;
      }
      else if (err == ESP_ERR_NOT_SUPPORTED)
      {
        code = PILLOW_WIRE_RESULT_UNSUPPORTED;
      }
      (void)send_result(conn, seq, cmd, PILLOW_WIRE_STAGE_FAILED, code, NULL, 0);
      return;
    }
    s_config_token = token;
    s_config_seq = seq;
  }

  (void)send_frame(conn, seq, PILLOW_WIRE_CMD_ACK, &cmd, PILLOW_WIRE_ACK_BYTES);
  switch (cmd)
  {
  case PILLOW_WIRE_CMD_QUERY_PRESSURE:
  {
    uint8_t status[PILLOW_STATUS_BYTES]; /* 实测压力状态载荷。 */
    if (pillow_read_status(status))
    {
      (void)send_frame(conn, seq, PILLOW_WIRE_CMD_PRESSURE, status, sizeof(status));
    }
    else
    {
      (void)send_result(
        conn, seq, cmd, PILLOW_WIRE_STAGE_FAILED, PILLOW_WIRE_RESULT_NOT_READY, NULL, 0);
    }
    break;
  }
  case PILLOW_WIRE_CMD_SET_NETWORK:
    (void)send_result(conn, seq, cmd, PILLOW_WIRE_STAGE_ACCEPTED, PILLOW_WIRE_RESULT_OK, NULL, 0);
    break;
  case PILLOW_WIRE_CMD_SET_REPORTING:
    s_report_ms = command.reporting.period_ms;
    s_next_report_us = esp_timer_get_time() + (int64_t)s_report_ms * 1000;
    (void)send_result(conn, seq, cmd, PILLOW_WIRE_STAGE_COMPLETE, PILLOW_WIRE_RESULT_OK, NULL, 0);
    break;
  case PILLOW_WIRE_CMD_QUERY_NETWORK:
  {
    uint8_t status[2]; /* Wi-Fi 和 MQTT 网络状态。 */
    pillow_mqtt_get_network_status(status);
    (void)send_result(
      conn, seq, cmd, PILLOW_WIRE_STAGE_COMPLETE, PILLOW_WIRE_RESULT_OK, status, sizeof(status));
    break;
  }
  case PILLOW_WIRE_CMD_QUERY_FAULTS:
  {
    static uint8_t faults[FAULT_REPORT_QUERY_BYTES]; /* 主机任务持有的活动故障快照。 */
    size_t bytes = fault_report_query(faults);       /* 实际载荷长度。 */
    if (bytes <= PILLOW_BLE_V2_DATA_MAX)
    {
      (void)send_frame(conn, seq, PILLOW_WIRE_CMD_RESULT, faults, bytes);
    }
    else
    {
      (void)send_result(
        conn, seq, cmd, PILLOW_WIRE_STAGE_FAILED, PILLOW_WIRE_RESULT_STORAGE, NULL, 0);
    }
    break;
  }
  case PILLOW_WIRE_CMD_QUERY_SETTINGS:
  {
    uint8_t type = command.query_type; /* 查询失败时也需回填的设置类型。 */
    if (type == PILLOW_WIRE_QUERY_ALL)
    {
      for (type = PILLOW_WIRE_QUERY_BASIC; type <= PILLOW_WIRE_QUERY_PRESSURE; ++type)
      {
        (void)send_result(
          conn, seq, cmd, PILLOW_WIRE_STAGE_FAILED, PILLOW_WIRE_RESULT_NOT_READY, &type, 1);
      }
    }
    else
    {
      (void)send_result(
        conn, seq, cmd, PILLOW_WIRE_STAGE_FAILED, PILLOW_WIRE_RESULT_NOT_READY, &type, 1);
    }
    break;
  }
  case PILLOW_WIRE_CMD_QUERY_DEVICE:
    (void)send_result(
      conn, seq, cmd, PILLOW_WIRE_STAGE_FAILED, PILLOW_WIRE_RESULT_NOT_READY, NULL, 0);
    break;
  default:
    (void)send_result(
      conn, seq, cmd, PILLOW_WIRE_STAGE_FAILED, PILLOW_WIRE_RESULT_UNSUPPORTED, NULL, 0);
    break;
  }
}

/**
 * @brief 校验单条 GATT 写入并重组连续的 V2 数据片段。
 * @param[in] conn_handle 当前连接。
 * @param[in] attr_handle 写入特征句柄。
 * @param[in] payload 单片物理帧。
 * @return GATT 层接收结果。格式错误丢弃且无业务回执。
 */
static int receive_write(uint16_t conn_handle, uint16_t attr_handle, const struct os_mbuf *payload)
{
  (void)attr_handle;
  if (!pillow_ble_security_can_transfer(conn_handle))
  {
    reset_rx();
    return BLE_ATT_ERR_INSUFFICIENT_ENC;
  }
  if (s_notify_conn_handle != conn_handle)
  {
    reset_rx();
    return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
  }
  uint16_t mtu = ble_att_mtu(conn_handle);   /* 实际协商 MTU。 */
  uint16_t length = OS_MBUF_PKTLEN(payload); /* 本次写入的字节数。 */
  int64_t now = esp_timer_get_time();        /* 本片接收时间。 */
  pillow_ble_v2_frame_t part;                /* 已校验的物理帧描述。 */
  if (mtu < BLE_ATT_MTU_DFLT || length > mtu - 3 || length > sizeof(s_physical_frame) ||
    os_mbuf_copydata(payload, 0, length, s_physical_frame) ||
    !pillow_protocol_ble_v2_decode(s_physical_frame, length, &part) || part.seq > 0x7F)
  {
    reset_rx();
    ESP_LOGW(TAG, "BLE HEX V2 rejected physical frame");
    return 0;
  }
  if (s_rx.next && now - s_rx.started_at >= BLE_REASSEMBLY_TIMEOUT_US)
  {
    reset_rx();
  }
  if (part.ctrl == 0)
  {
    reset_rx();
    process_frame(conn_handle, part.seq, part.cmd, part.data, part.length);
    return 0;
  }
  uint8_t index = part.ctrl & PILLOW_BLE_V2_INDEX_MASK; /* 本片索引。 */
  if (index != s_rx.next || (index && (part.seq != s_rx.seq || part.cmd != s_rx.cmd)) ||
    part.length > sizeof(s_rx.data) - s_rx.length)
  {
    reset_rx();
    return 0;
  }
  if (index == 0)
  {
    s_rx.seq = part.seq;
    s_rx.cmd = part.cmd;
    s_rx.started_at = now;
  }
  memcpy(s_rx.data + s_rx.length, part.data, part.length);
  s_rx.length += part.length;
  if (part.ctrl & PILLOW_BLE_V2_MORE)
  {
    s_rx.next = index + 1;
  }
  else
  {
    process_frame(conn_handle, part.seq, part.cmd, s_rx.data, s_rx.length);
    reset_rx();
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
static int characteristic_access(uint16_t conn_handle, uint16_t attr_handle, struct ble_gatt_access_ctxt *ctxt, void *arg)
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
  ESP_LOGI(TAG, "BLE transport: HEX A5 A5, version=02, CRC-16/CCITT-FALSE");
  rc = ble_npl_callout_init(&s_fault_timer, nimble_port_get_dflt_eventq(), report_faults, NULL);
  if (rc != 0)
  {
    return ESP_FAIL;
  }
  rc = ble_npl_callout_reset(&s_fault_timer, ble_npl_time_ms_to_ticks32(BLE_POLL_MS));
  if (rc != 0)
  {
    return ESP_FAIL;
  }
  return ESP_OK;
}
