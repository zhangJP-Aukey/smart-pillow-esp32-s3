/**
 * @file mqtt_service.c
 * @brief MQTT 服务实现。
 * @author zhang
 * @date 2026-12-08
 */
#include "command_executor.h"
#include "mqtt_service.h"
#include "ota_service.h"
#include "drv_rgb.h"
#include "task_manager.h"
#include "fault_report.h"
#if PILLOW_MQTT_ENABLED
#include <string.h>
#include <stdio.h>
#include <stdatomic.h>
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "esp_check.h"
#include "esp_mac.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "esp_crt_bundle.h"
#include "esp_timer.h"
#include "mqtt_client.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"

#define FRAME_MAX PILLOW_BLE_V2_FRAME_MAX
#define WIFI_UP BIT0
#define MQTT_UP BIT1
#define SUB_OK BIT2
#define BLE_PRIORITY BIT3
#define PUB_ACK BIT4
#define OTA_STOP_REQUEST BIT5
#define OTA_STOP_DONE BIT6
#define OTA_PROGRESS_STEP 5
static bool ota_tracking; /* 仅网络任务维护已受理指令的进度。 */
static uint8_t ota_seq;   /* 对应原始升级指令序号。 */
static int ota_last;      /* 上次成功入队的百分比。 */
#define CONFIG_TIMEOUT_MS 30000
static const char *TAG = "pillow_mqtt"; /* TAG：日志标签。 */
typedef __typeof__(((pillow_ble_command_t *)0)->network) network_t;

typedef struct
{
  bool config;                           /* config：配置。 */
  uint8_t seq;                           /* 原 MQTT 请求序号。 */
  bool from_mqtt;                        /* from_mqtt：from MQTT。 */
  uint32_t config_token;                 /* BLE 配网请求编号。 */
  pillow_mqtt_config_done_t config_done; /* 将终态交回 BLE 的回调。 */
  size_t length;                         /* length：长度。 */
  unsigned session;                      /* session：会话。 */
  int64_t queued_us;                     /* queued_us：已入队 微秒。 */

  union
  {
    network_t network;        /* network：网络。 */
    uint8_t frame[FRAME_MAX]; /* frame：帧。 */
  } data;                     /* data：数据。 */
} job_t;

static QueueHandle_t jobs;              /* jobs：jobs。 */
static SemaphoreHandle_t config_slot;   /* config_slot：配置 slot。 */
static EventGroupHandle_t events;       /* events：事件集合。 */
static esp_mqtt_client_handle_t client; /* client：客户端。 */
static network_t active;                /* active：活动标志。 */
static bool have_active;                /* have_active：have 活动标志。 */
static char device_id[13], client_id[24], down_topic[40],
  up_topic[40]; /* device_id：设备 标识；client_id：客户端 标识；down_topic：down 主题；up_topic：up
                  主题。 */
static atomic_int wifi_state, mqtt_state, sub_id,
  published_id; /* wifi_state：WiFi 状态；mqtt_state：MQTT 状态；sub_id：sub
                  标识；published_id：已发布快照 标识。 */
/* Suppress reconnects while intentionally stopping/reconfiguring Wi-Fi. */
static atomic_bool wifi_reconnect_allowed; /* wifi_reconnect_allowed：WiFi reconnect 允许标志。 */
static bool wifi_driver_started;           /* Network worker owns start/stop calls. */
static atomic_uint session;                /* session：会话。 */
static unsigned long tx_count, tx_enqueued, tx_failed,
  tx_skipped; /* tx_count：发送 数量；tx_enqueued：发送 enqueued；tx_failed：发送
                失败标志；tx_skipped：发送 skipped。 */
#if PILLOW_MQTT_PRESSURE_REPORT_ENABLE
static bool reporting = true;                                   /* reporting：报告。 */
static uint16_t report_ms = 10000;                              /* report_ms：报告 毫秒。 */
static int64_t next_report;                                     /* next_report：下次 报告。 */
static portMUX_TYPE report_lock = portMUX_INITIALIZER_UNLOCKED; /* report_lock：报告 锁。 */
#endif
static fault_report_stream_t fault_stream; /* MQTT独立发送游标，由网络任务独占。 */
static unsigned fault_session;             /* 网络任务上次同步的连接代次。 */

/**
 * @brief 分配网络任务独占的主动上报序号。
 * @return 循环使用 0x80 至 0xFE。
 */
static uint8_t next_event_seq(void)
{
  static uint8_t next = 0x80; /* 下一条主动上报序号。 */
  uint8_t seq = next++;       /* 本次上报序号。 */
  if (next == 0xFF)
  {
    next = 0x80;
  }
  return seq;
}

/**
 * @brief 将协议故障码转换为串口日志名称。
 * @param[in] code 故障码。
 * @return 故障名称，未定义的故障返回 Unknown。
 */
static const char *mqtt_fault_name(uint16_t code)
{
  static const char *const names[] = { /* 按协议枚举索引，不依赖声明顺序。 */
    [REPORT_PRESSURE_SENSOR] = "Pressure sensor error",
    [REPORT_PRESSURE_STALE] = "Pressure data stale",
    [REPORT_OVERPRESSURE] = "Overpressure",
    [REPORT_ACTION_TIMEOUT] = "Adjustment timeout",
    [REPORT_PUMP] = "Pump error",
    [REPORT_VALVE] = "Valve error",
    [REPORT_STORAGE] = "Storage error",
    [REPORT_PUMP_HOT] = "Pump overtemperature",
    [REPORT_VALVE_HOT] = "Valve overtemperature",
    [REPORT_PUMP_NTC_OPEN] = "Pump NTC open",
    [REPORT_PUMP_NTC_SHORT] = "Pump NTC short",
    [REPORT_VALVE_NTC_OPEN] = "Valve NTC open",
    [REPORT_VALVE_NTC_SHORT] = "Valve NTC short",
    [REPORT_PUMP_TEMP_RANGE] = "Pump temperature out of range",
    [REPORT_VALVE_TEMP_RANGE] = "Valve temperature out of range",
    [REPORT_PUMP_OVERCURRENT] = "Pump overcurrent",
    [REPORT_VALVE_OVERCURRENT] = "Valve overcurrent",
    [REPORT_PUMP_CURRENT_INVALID] = "Invalid pump current",
    [REPORT_VALVE_CURRENT_INVALID] = "Invalid valve current",
    [REPORT_PUMP_TEMP_INVALID] = "Invalid pump temperature",
    [REPORT_VALVE_TEMP_INVALID] = "Invalid valve temperature",
    [REPORT_IMU] = "IMU error",
    [REPORT_NOT_READY] = "Actuator not ready or inhibited",
    [REPORT_QUEUE_OVERFLOW] = "Queue overflow",
    [REPORT_PUMP_FEEDBACK] = "Pump feedback error or timeout"
  };
  if (code >= sizeof(names) / sizeof(names[0]) || !names[code])
  {
    return "Unknown";
  }
  return names[code];
}

/**
 * @brief 构造含帧头、长度和 CRC 的二进制响应，通过 MQTT 上行主题发布。
 * @param[in] seq 帧序号。
 * @param[in] cmd 命令。
 * @param[in] data 数据。
 * @param[in] length 长度。
 * @return 返回 int 类型的计算或查询结果，具体取值见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static int send_frame(uint8_t seq, uint8_t cmd, const uint8_t *data, size_t length)
{
  /* Only this network worker owns publishing and client start/stop/destroy. */
  const int qos = cmd == PILLOW_WIRE_CMD_PRESSURE && seq >= 0x80 ? 0 : 1; /* qos：qos。 */
  const bool retain = false, store = qos == 0; /* retain：retain；store：存储。 */
  const bool connected = client && (xEventGroupGetBits(events) & MQTT_UP) &&
    esp_mqtt_client_get_state(client) == MQTT_CLIENT_STATE_CONNECTED; /* connected：连接标志。 */
  const int outbox = client ? esp_mqtt_client_get_outbox_size(client) : -1; /* outbox：outbox。 */
  if (!connected || length > FRAME_MAX - PILLOW_BLE_V2_OVERHEAD || (length && !data) ||
    (qos == 0 && outbox != 0))
  {
    /* At most one queued periodic sample; never build an offline backlog. */
    ESP_LOGW(TAG,
      "[MQTT TX] SKIP connected=%d topic=%s payload_len=%zu cmd=0x%02X qos=%d retain=%d store=%d outbox=%d skipped=%lu reason=%s",
      connected, up_topic, length + PILLOW_BLE_V2_OVERHEAD, cmd, qos, retain, store, outbox,
      ++tx_skipped,
      !connected                                                           ? "disconnected" :
        (length > FRAME_MAX - PILLOW_BLE_V2_OVERHEAD || (length && !data)) ? "invalid payload" :
                                                                            "outbox busy");
    return -1;
  }
  uint8_t frame[FRAME_MAX]; /* 共用编码器输出的完整帧。 */
  const pillow_ble_v2_frame_t part = {
    .seq = seq, .ctrl = 0, .cmd = cmd, .data = data, .length = length
  }; /* 每次发布只包含一条完整帧。 */
  if (!pillow_protocol_ble_v2_encode(&part, frame, sizeof(frame)))
  {
    ESP_LOGE(TAG, "TX encode failed cmd=0x%02X seq=%u data_len=%zu", cmd, seq, length);
    return -1;
  }
  int id = esp_mqtt_client_enqueue(client, up_topic, (const char *)frame,
    length + PILLOW_BLE_V2_OVERHEAD, qos, retain, store); /* id：标识。 */
  ++tx_count;
  if (id >= 0)
  {
    ++tx_enqueued;
    if (cmd == PILLOW_WIRE_CMD_FAULT_EVENT && length == PILLOW_WIRE_FAULT_EVENT_BYTES)
    {
      uint16_t code = ((uint16_t)data[0] << 8) | data[1]; /* 故障码高字节在前。 */
      ESP_LOGI(TAG, "TX cmd=0x%02X len=%zu id=%d FAULT code=0x%04X CH=%u %s %s", cmd,
        length + PILLOW_BLE_V2_OVERHEAD, id, code, data[2], data[3] ? "ACTIVE" : "RECOVERED",
        mqtt_fault_name(code));
    }
    else
    {
      ESP_LOGI(TAG, "TX cmd=0x%02X len=%zu id=%d", cmd, length + PILLOW_BLE_V2_OVERHEAD, id);
    }
  }
  else
  {
    ++tx_failed;
    ESP_LOGE(TAG,
      "[MQTT TX] enqueue failed connected=%d topic=%s payload_len=%zu cmd=0x%02X qos=%d retain=%d store=%d outbox=%d api_ret=%d attempt=%lu enqueue_ok=%lu enqueue_fail=%lu",
      connected, up_topic, length + PILLOW_BLE_V2_OVERHEAD, cmd, qos, retain, store, outbox, id,
      tx_count, tx_enqueued, tx_failed);
  }
  return id;
}

/**
 * @brief 组装原命令、执行状态、错误码及附加字段，发送 MQTT 命令结果响应。
 * @param[in] seq 帧序号。
 * @param[in] cmd 命令。
 * @param[in] stage stage。
 * @param[in] code 代码。
 * @param[in] extra 附加。
 * @param[in] length 长度。
 * @return 返回 int 类型的计算或查询结果，具体取值见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static int result(
  uint8_t seq, uint8_t cmd, uint8_t stage, uint8_t code, const uint8_t *extra, size_t length)
{
  uint8_t data[FRAME_MAX - PILLOW_BLE_V2_OVERHEAD] = { cmd, stage, code, 0 }; /* data：数据。 */
  if (length > sizeof(data) - PILLOW_WIRE_RESULT_PREFIX_BYTES)
  {
    return -1;
  }
  if (length)
  {
    memcpy(data + PILLOW_WIRE_RESULT_PREFIX_BYTES, extra, length);
  }
  return send_frame(seq, PILLOW_WIRE_CMD_RESULT, data, length + PILLOW_WIRE_RESULT_PREFIX_BYTES);
}

/**
 * @brief 将 Wi-Fi 断开原因码转换为可读提示，辅助定位认证、握手及接入点问题。
 * @param[in] reason 原因。
 * @return 返回 char 类型的计算或查询结果，具体取值见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static const char *wifi_disconnect_reason(uint8_t reason)
{
  switch (reason)
  {
  case WIFI_REASON_NO_AP_FOUND:
    return "AP not found (check SSID, 2.4 GHz and signal)";
  case WIFI_REASON_AUTH_FAIL:
    return "authentication failed (check password/security)";
  case WIFI_REASON_AUTH_EXPIRE:
    return "authentication timeout";
  case WIFI_REASON_ASSOC_FAIL:
    return "association failed";
  case WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT:
  case WIFI_REASON_HANDSHAKE_TIMEOUT:
    return "key handshake timeout (check password/signal)";
  case WIFI_REASON_BEACON_TIMEOUT:
    return "AP beacon timeout";
  case WIFI_REASON_NO_AP_FOUND_W_COMPATIBLE_SECURITY:
    return "no AP with compatible security";
  case WIFI_REASON_NO_AP_FOUND_IN_AUTHMODE_THRESHOLD:
    return "AP security below required threshold";
  case WIFI_REASON_NO_AP_FOUND_IN_RSSI_THRESHOLD:
    return "AP signal below required threshold";
  default:
    return "see ESP-IDF wifi_err_reason_t";
  }
}

/**
 * @brief 处理 Wi-Fi 断开和获取 IP 事件，更新网络状态及事件位，并按重连许可恢复连接。
 * @param[in,out] arg 参数。
 * @param[in] base base。
 * @param[in] id 标识。
 * @param[in,out] data 数据。
 * @return 无返回值。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static void wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
  (void)arg;
  if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP)
  {
    atomic_store(&wifi_state, PILLOW_WIRE_NETWORK_CONNECTED);
    xEventGroupSetBits(events, WIFI_UP);
    const ip_event_got_ip_t *ip = data; /* ip：ip。 */
    if (ip)
    {
      ESP_LOGI(TAG, "Wi-Fi got IP: " IPSTR, IP2STR(&ip->ip_info.ip));
    }
  }
  else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_CONNECTED)
  {
    drv_rgb_set_wifi_connected(true);
  }
  else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START)
  {
    if (!atomic_load(&wifi_reconnect_allowed))
    {
      return;
    }
    atomic_store(&wifi_state, PILLOW_WIRE_NETWORK_CONNECTING);
    esp_err_t err = esp_wifi_connect(); /* err：错误码。 */
    if (err != ESP_OK)
    {
      ESP_LOGW(TAG, "Wi-Fi connect request failed: %s", esp_err_to_name(err));
    }
  }
  else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_STOP)
  {
    drv_rgb_set_wifi_connected(false);
    xEventGroupClearBits(events, WIFI_UP | MQTT_UP | SUB_OK);
  }
  else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED)
  {
    drv_rgb_set_wifi_connected(false);
    if (!atomic_load(&wifi_reconnect_allowed))
    {
      return;
    }
    const wifi_event_sta_disconnected_t *disconnected = data; /* disconnected：disconnected。 */
    if (disconnected)
    {
      ESP_LOGW(TAG, "Wi-Fi disconnected: reason=%u (%s); retrying", (unsigned)disconnected->reason,
        wifi_disconnect_reason(disconnected->reason));
    }
    atomic_store(&wifi_state, PILLOW_WIRE_NETWORK_CONNECTING);
    xEventGroupClearBits(events, WIFI_UP | MQTT_UP | SUB_OK);
    esp_err_t err = esp_wifi_connect(); /* err：错误码。 */
    if (err != ESP_OK)
    {
      ESP_LOGW(TAG, "Wi-Fi reconnect request failed: %s", esp_err_to_name(err));
    }
  }
}

/**
 * @brief 记录 TLS 可用的内部堆及外部堆，单位为字节。
 * @param[in] stage 当前连接阶段。
 */
static void log_mqtt_heap(const char *stage)
{
  const uint32_t internal = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT; /* 与 TLS 分配条件一致。 */
  const uint32_t external = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;   /* 可按字节访问的外部堆。 */
  ESP_LOGI(TAG, "heap %s internal_free=%zu largest=%zu min=%zu psram_free=%zu largest=%zu", stage,
    heap_caps_get_free_size(internal), heap_caps_get_largest_free_block(internal),
    heap_caps_get_minimum_free_size(internal), heap_caps_get_free_size(external),
    heap_caps_get_largest_free_block(external));
}

/**
 * @brief 处理 MQTT 连接、断开、发布确认及下行数据事件，维护会话并将命令交给工作队列。
 * @param[in,out] arg 参数。
 * @param[in] base base。
 * @param[in] id 标识。
 * @param[in,out] data 数据。
 * @return 无返回值。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static void mqtt_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
  (void)arg;
  (void)base;
  esp_mqtt_event_handle_t e = data; /* e：临时值。 */
  static job_t rx;                  /* rx：接收。 */
  static size_t received;           /* received：已接收。 */
  static bool receiving;            /* receiving：receiving。 */
  switch (id)
  {
  case MQTT_EVENT_BEFORE_CONNECT:
    log_mqtt_heap("before_connect");
    break;
  case MQTT_EVENT_CONNECTED:
    log_mqtt_heap("connected");
    atomic_fetch_add(&session, 1);
    atomic_store(&mqtt_state, PILLOW_WIRE_NETWORK_CONNECTING);
    xEventGroupSetBits(events, MQTT_UP);
    atomic_store(&sub_id, esp_mqtt_client_subscribe(e->client, down_topic, 1));
#if PILLOW_MQTT_PRESSURE_REPORT_ENABLE
    portENTER_CRITICAL(&report_lock);
    reporting = true;
    report_ms = 10000;
    next_report = esp_timer_get_time() + (int64_t)report_ms * 1000;
    portEXIT_CRITICAL(&report_lock);
#endif
    ESP_LOGI(TAG, "Broker connected; subscribing %s", down_topic);
    break;
  case MQTT_EVENT_SUBSCRIBED:
    if (e->msg_id == atomic_load(&sub_id) && e->data_len == 1 && e->data &&
      (uint8_t)e->data[0] == 1)
    {
      atomic_store(&mqtt_state, PILLOW_WIRE_NETWORK_CONNECTED);
      xEventGroupSetBits(events, SUB_OK);
      ESP_LOGI(TAG, "Downlink subscription ready (QoS 1)");
    }
    else
    {
      atomic_store(&mqtt_state, PILLOW_WIRE_NETWORK_FAILED);
      ESP_LOGW(TAG, "Subscription rejected or QoS 1 not granted");
    }
    break;
  case MQTT_EVENT_PUBLISHED:
    ESP_LOGI(TAG, "PUBACK id=%d", e->msg_id);
    atomic_store(&published_id, e->msg_id);
    xEventGroupSetBits(events, PUB_ACK);
    break;
  case MQTT_EVENT_ERROR:
    log_mqtt_heap("error");
    atomic_store(&mqtt_state, PILLOW_WIRE_NETWORK_FAILED);
    ESP_LOGW(TAG, "MQTT connection/transport error");
    break;
  case MQTT_EVENT_DISCONNECTED:
    atomic_store(&mqtt_state, PILLOW_WIRE_NETWORK_CONNECTING);
    receiving = false;
    atomic_fetch_add(&session, 1);
    xEventGroupClearBits(events, MQTT_UP | SUB_OK);
    break;
  case MQTT_EVENT_DATA:
  {
    const size_t expected_len = strlen(down_topic); /* expected_len：预期值 长度。 */
    const bool topic_match = e->topic && e->topic_len == (int)expected_len &&
      memcmp(e->topic, down_topic, expected_len) == 0; /* topic_match：主题 match。 */
    /* Topic exists on the first fragment only; never use strcmp on it. */
    ESP_LOGI(TAG,
      "[MQTT RX] topic=%.*s topic_len=%d expected_topic=%s expected_topic_len=%zu topic_match=%d retain=%d qos=%d data_len=%d total_data_len=%d current_data_offset=%d max_payload_len=%d payload=<redacted>",
      e->topic && e->topic_len > 0 ? e->topic_len : 0, e->topic ? e->topic : "", e->topic_len,
      down_topic, expected_len, topic_match, e->retain, e->qos, e->data_len, e->total_data_len,
      e->current_data_offset, FRAME_MAX);
    if (!(xEventGroupGetBits(events) & MQTT_UP))
    {
      receiving = false;
      ESP_LOGW(TAG, "[MQTT RX] DROP: invalid state (disconnected)");
      break;
    }
    if (e->current_data_offset == 0)
    {
      receiving = false;
      received = 0;
      if (e->retain)
      {
        ESP_LOGW(TAG, "[MQTT RX] DROP: retained message");
        break;
      }
      if (e->qos != 1)
      {
        ESP_LOGW(TAG, "[MQTT RX] DROP: unexpected QoS (expected 1)");
        break;
      }
      if (e->total_data_len < PILLOW_BLE_V2_OVERHEAD)
      {
        ESP_LOGW(TAG, "[MQTT RX] DROP: payload too short (minimum 10)");
        break;
      }
      if (e->total_data_len > FRAME_MAX)
      {
        ESP_LOGW(TAG, "[MQTT RX] DROP: payload oversized");
        break;
      }
      if (!topic_match)
      {
        ESP_LOGW(TAG, "[MQTT RX] DROP: topic mismatch (includes missing topic/length mismatch)");
        break;
      }
      rx.length = e->total_data_len;
      rx.config = false;
      rx.session = atomic_load(&session);
      rx.queued_us = esp_timer_get_time();
      receiving = true;
    }
    if (!receiving)
    {
      ESP_LOGW(TAG, "[MQTT RX] DROP: invalid state (no accepted first fragment)");
      break;
    }
    if (e->current_data_offset < 0 || (size_t)e->current_data_offset != received ||
      e->total_data_len != (int)rx.length || received > rx.length || !e->data || e->data_len <= 0 ||
      (size_t)e->data_len > rx.length - received ||
      (e->current_data_offset > 0 && e->topic_len != 0 && !topic_match))
    {
      receiving = false;
      ESP_LOGW(TAG, "[MQTT RX] DROP: invalid fragment (offset/total/data/topic)");
      break;
    }
    memcpy(rx.data.frame + received, e->data, e->data_len);
    received += e->data_len;
    if (received == rx.length)
    {
      receiving = false;
      if (xQueueSend(jobs, &rx, 0) != pdPASS)
      {
        ESP_LOGW(TAG, "[MQTT RX] DROP: queue full");
      }
      else
      {
        ESP_LOGI(TAG,
          "[MQTT RX] Accepted len=%zu (complete payload queued; protocol validation pending)",
          received);
      }
    }
    break;
  }
  default:
    break;
  }
}

/**
 * @brief 在 NVS 中读取或保存网络配置，返回持久化操作结果。
 * @param[in,out] network 网络。
 * @param[in] write 写入。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t store_network(network_t *network, bool write)
{
  nvs_handle_t nvs; /* nvs：nvs。 */
  esp_err_t err =
    nvs_open("pillow_mqtt", write ? NVS_READWRITE : NVS_READONLY, &nvs); /* err：错误码。 */
  if (err != ESP_OK)
  {
    if (err != ESP_ERR_NVS_NOT_FOUND)
    {
      fault_report_set(REPORT_STORAGE, 0, true);
    }
    return err;
  }
  if (write)
  {
    err = nvs_set_blob(nvs, "network_v1", network, sizeof(*network));
    if (err == ESP_OK)
    {
      err = nvs_commit(nvs);
    }
  }
  else
  {
    size_t size = sizeof(*network); /* size：大小。 */
    err = nvs_get_blob(nvs, "network_v1", network, &size);
    if (err == ESP_OK && size != sizeof(*network))
    {
      err = ESP_ERR_INVALID_SIZE;
    }
  }
  nvs_close(nvs);
  if (err == ESP_OK)
  {
    fault_report_set(REPORT_STORAGE, 0, false);
  }
  else if (err != ESP_ERR_NVS_NOT_FOUND)
  {
    fault_report_set(REPORT_STORAGE, 0, true);
  }
  return err;
}

/**
 * @brief 检查 Wi-Fi 和 MQTT 配置的字符串、端口等字段，拒绝不完整或越界的网络参数。
 * @param[in] n 元素数量。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static bool valid_network(const network_t *n)
{
  return n->ssid[0] && n->server[0] && n->port && memchr(n->ssid, 0, sizeof(n->ssid)) &&
    memchr(n->password, 0, sizeof(n->password)) && memchr(n->server, 0, sizeof(n->server)) &&
    memchr(n->mqtt_username, 0, sizeof(n->mqtt_username)) &&
    memchr(n->mqtt_password, 0, sizeof(n->mqtt_password)) && !strpbrk(n->server, "/?#@ \t\r\n");
}

/* Runs on the network worker; credentials come from CMD 0x05 or saved NVS. */
/**
 * @brief 停止旧连接并应用 Wi-Fi 和 MQTT 参数，等待网络就绪，建立新的 MQTT 会话。
 * @param[in] n 元素数量。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t connect_network(const network_t *n)
{
  atomic_store(&wifi_reconnect_allowed, false);
  if (client)
  {
    esp_mqtt_client_stop(client);
    esp_mqtt_client_destroy(client);
    client = NULL;
  }
  esp_err_t err; /* err：错误码。 */
  if (wifi_driver_started)
  {
    err = esp_wifi_stop();
    if (err != ESP_OK)
    {
      return err;
    }
    wifi_driver_started = false;
  }
  xEventGroupClearBits(events, WIFI_UP | MQTT_UP | SUB_OK);
  atomic_store(&wifi_state, PILLOW_WIRE_NETWORK_CONNECTING);
  atomic_store(&mqtt_state, PILLOW_WIRE_NETWORK_DISCONNECTED);
  wifi_config_t wifi = { 0 }; /* wifi：WiFi。 */
  /* SSIDs are case-sensitive: preserve the APP's UTF-8 bytes exactly. */
  memcpy(wifi.sta.ssid, n->ssid, strlen(n->ssid));
  memcpy(wifi.sta.password, n->password, strlen(n->password));
  wifi.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
  wifi.sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;
  wifi.sta.threshold.rssi = -127;
  wifi.sta.threshold.authmode = n->password[0] ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
  wifi.sta.pmf_cfg.capable = true;
#ifdef CONFIG_ESP_WIFI_ENABLE_WPA3_SAE
  wifi.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;
#endif
  err = esp_wifi_set_config(WIFI_IF_STA, &wifi);
  if (err != ESP_OK)
  {
    return err;
  }
  ESP_LOGI(TAG, "Connecting to APP/saved Wi-Fi: ssid=\"%s\"", n->ssid);
  atomic_store(&wifi_reconnect_allowed, true);
  err = esp_wifi_start();
  if (err != ESP_OK)
  {
    atomic_store(&wifi_reconnect_allowed, false);
    return err;
  }
  wifi_driver_started = true;
  /* Like the official STA example, STA_START initiates the connection. */
  if (!(xEventGroupWaitBits(events, WIFI_UP, false, true, pdMS_TO_TICKS(CONFIG_TIMEOUT_MS)) &
        WIFI_UP))
  {
    atomic_store(&wifi_state, PILLOW_WIRE_NETWORK_FAILED);
    return ESP_ERR_TIMEOUT;
  }
  esp_mqtt_client_config_t cfg = {
    .broker.address.hostname = n->server,
    .broker.address.port = n->port,
#ifdef CONFIG_PILLOW_MQTT_TLS
    .broker.address.transport = MQTT_TRANSPORT_OVER_SSL,
    .broker.verification.crt_bundle_attach = esp_crt_bundle_attach,
#else
    .broker.address.transport = MQTT_TRANSPORT_OVER_TCP,
#endif
    .credentials.client_id = client_id,
    .credentials.username = n->mqtt_username[0] ? n->mqtt_username : NULL,
    .credentials.authentication.password = n->mqtt_password[0] ? n->mqtt_password : NULL,
    .session.protocol_ver = MQTT_PROTOCOL_V_3_1_1,
    .session.disable_clean_session = false,
    .network.timeout_ms = 5000,
    .buffer.size = 256,
    .outbox.limit = 4096,
  }; /* cfg：cfg。 */
  atomic_store(&mqtt_state, PILLOW_WIRE_NETWORK_CONNECTING);
  client = esp_mqtt_client_init(&cfg);
  if (!client)
  {
    return ESP_ERR_NO_MEM;
  }
  err = esp_mqtt_client_register_event(client, ESP_EVENT_ANY_ID, mqtt_event, NULL);
  if (err == ESP_OK)
  {
    err = esp_mqtt_client_start(client);
  }
  if (err != ESP_OK)
  {
    return err;
  }
  if (!(xEventGroupWaitBits(events, SUB_OK, false, true, pdMS_TO_TICKS(CONFIG_TIMEOUT_MS)) &
        SUB_OK))
  {
    atomic_store(&mqtt_state, PILLOW_WIRE_NETWORK_FAILED);
    return ESP_ERR_TIMEOUT;
  }
  return ESP_OK;
}

/**
 * @brief 在限定时间内等待指定 MQTT 消息的发布确认，超时或消息无效时返回失败。
 * @param[in] message_id message 标识。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static bool wait_published(int message_id)
{
  int64_t deadline = esp_timer_get_time() + 5000000; /* deadline：截止时间。 */
  while (message_id >= 0 && esp_timer_get_time() < deadline)
  {
    if (atomic_load(&published_id) == message_id)
    {
      return true;
    }
    xEventGroupWaitBits(events, PUB_ACK, true, false, pdMS_TO_TICKS(100));
  }
  return false;
}

/**
 * @brief 尝试连接并保存候选网络配置，失败时恢复已有配置，并回报远程配置结果。
 * @param[in] job 作业。
 * @return 无返回值。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static void reconfigure(const job_t *job)
{
  const uint8_t seq = job->seq; /* 切换网络前后保持同一请求编号。 */
  /* For MQTT changes preserve the old connection until accepted is PUBACKed. */
  if (job->from_mqtt)
  {
    uint8_t cmd = PILLOW_WIRE_CMD_SET_NETWORK; /* cmd：命令。 */
    send_frame(seq, PILLOW_WIRE_CMD_ACK, &cmd, PILLOW_WIRE_ACK_BYTES);
    if (!wait_published(result(seq, PILLOW_WIRE_CMD_SET_NETWORK, PILLOW_WIRE_STAGE_ACCEPTED,
          PILLOW_WIRE_RESULT_OK, NULL, 0)))
    {
      result(seq, PILLOW_WIRE_CMD_SET_NETWORK, PILLOW_WIRE_STAGE_FAILED, PILLOW_WIRE_RESULT_TIMEOUT,
        NULL, 0);
      xSemaphoreGive(config_slot);
      return;
    }
  }
  network_t candidate = job->data.network;     /* candidate：candidate。 */
  esp_err_t err = connect_network(&candidate); /* err：错误码。 */
  if (err == ESP_OK)
  {
    err = store_network(&candidate, true);
  }
  if (err == ESP_OK)
  {
    active = candidate;
    have_active = true;
    ESP_LOGI(TAG, "New Wi-Fi/MQTT configuration verified and saved");
    if (job->from_mqtt)
    {
      result(seq, PILLOW_WIRE_CMD_SET_NETWORK, PILLOW_WIRE_STAGE_COMPLETE, PILLOW_WIRE_RESULT_OK,
        NULL, 0);
    }
  }
  else
  {
    ESP_LOGW(
      TAG, "Network configuration failed: %s; restoring saved network", esp_err_to_name(err));
    if (have_active)
    {
      connect_network(&active);
    }
    if (job->from_mqtt)
    {
      result(seq, PILLOW_WIRE_CMD_SET_NETWORK, PILLOW_WIRE_STAGE_FAILED,
        err == ESP_ERR_TIMEOUT ? PILLOW_WIRE_RESULT_TIMEOUT : PILLOW_WIRE_RESULT_STORAGE, NULL, 0);
    }
  }
  if (job->config_done)
  {
    uint8_t code = PILLOW_WIRE_RESULT_OK; /* 配网终态。 */
    if (err == ESP_ERR_TIMEOUT)
    {
      code = PILLOW_WIRE_RESULT_TIMEOUT;
    }
    else if (err != ESP_OK)
    {
      code = PILLOW_WIRE_RESULT_STORAGE;
    }
    job->config_done(job->config_token, code);
  }
  xSemaphoreGive(config_slot);
}

/**
 * @brief 判断命令是否属于允许在 BLE 优先期间处理的只读查询类别。
 * @param[in] cmd 命令。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static bool is_query(uint8_t cmd)
{
  return cmd == PILLOW_WIRE_CMD_QUERY_PRESSURE || cmd == PILLOW_WIRE_CMD_QUERY_SETTINGS ||
    cmd == PILLOW_WIRE_CMD_QUERY_DEVICE || cmd == PILLOW_WIRE_CMD_QUERY_NETWORK ||
    cmd == PILLOW_WIRE_CMD_QUERY_FAULTS;
}

/**
 * @brief 通过当前 MQTT 会话应答。
 * @param[in] conn 连接句柄。
 * @param[in] seq 请求序号。
 * @param[in] cmd 命令字。
 * @param[in] data 数据。
 * @param[in] length 长度。
 * @return 发布编号或错误码。
 */
static int mqtt_reply(uint16_t conn, uint8_t seq, uint8_t cmd, const uint8_t *data, size_t length)
{
  (void)conn;
  if (send_frame(seq, cmd, data, length) < 0)
  {
    return -1;
  }
  return 0;
}

/**
 * @brief 处理 MQTT 配网事务。
 * @param[in] conn 连接句柄。
 * @param[in] seq 请求序号。
 * @param[in] command 已解析参数。
 * @return 无。
 */
static void mqtt_network(uint16_t conn, uint8_t seq, const pillow_ble_command_t *command)
{
  (void)conn;
  const uint8_t cmd = command->cmd; /* 配网命令。 */
  if (!valid_network(&command->network))
  {
    result(seq, cmd, PILLOW_WIRE_STAGE_FAILED, PILLOW_WIRE_RESULT_INVALID_PARAMETER, NULL, 0);
  }
  else if (pillow_ota_is_busy() || xSemaphoreTake(config_slot, 0) != pdTRUE)
  {
    result(seq, cmd, PILLOW_WIRE_STAGE_FAILED, PILLOW_WIRE_RESULT_BUSY, NULL, 0);
  }
  else
  {
    job_t config = { .config = true, .from_mqtt = true, .seq = seq }; /* config：配置。 */
    config.data.network = command->network;
    reconfigure(&config);
  }
}

#if PILLOW_MQTT_PRESSURE_REPORT_ENABLE
/**
 * @brief 更新 MQTT 上报周期。
 * @param[in] command 已解析参数。
 * @return 无。
 */
static void mqtt_report(const pillow_ble_command_t *command)
{
  portENTER_CRITICAL(&report_lock);
  reporting = command->reporting.enabled;
  report_ms = command->reporting.period_ms;
  next_report = esp_timer_get_time() + (int64_t)report_ms * 1000;
  portEXIT_CRITICAL(&report_lock);
}
#endif

/**
 * @brief 校验并提交云端升级。
 * @param[in] seq 请求序号。
 * @param[in] data 数据。
 * @param[in] length 长度。
 * @return 无。
 */
static void mqtt_upgrade(uint8_t seq, const uint8_t *data, size_t length)
{
  uint8_t cmd = PILLOW_WIRE_CMD_OTA_START; /* 升级命令。 */
#if PILLOW_CLOUD_OTA_ENABLED
  pillow_ota_command_t ota; /* 复制请求，避免异步使用回调缓冲。 */
  if (!pillow_protocol_mqtt_ota_decode(data, length, &ota))
  {
    result(seq, cmd, PILLOW_WIRE_STAGE_FAILED, PILLOW_WIRE_RESULT_INVALID_PARAMETER, NULL, 0);
    return;
  }
  if ((xEventGroupGetBits(events) & BLE_PRIORITY) || xSemaphoreTake(config_slot, 0) != pdTRUE)
  {
    result(seq, cmd, PILLOW_WIRE_STAGE_FAILED, PILLOW_WIRE_RESULT_BUSY, NULL, 0);
    return;
  }
  send_frame(seq, PILLOW_WIRE_CMD_ACK, &cmd, PILLOW_WIRE_ACK_BYTES);
  uint8_t code = pillow_ota_request_cloud(&ota); /* 本地队列接收后确认受理。 */
  xSemaphoreGive(config_slot);
  if (code == PILLOW_WIRE_RESULT_OK)
  {
    ota_seq = seq;
    ota_tracking = true;
    ota_last = -1;
  }
  result(seq, cmd,
    code == PILLOW_WIRE_RESULT_OK ? PILLOW_WIRE_STAGE_ACCEPTED : PILLOW_WIRE_STAGE_FAILED, code,
    NULL, 0);
#else
  (void)data;
  (void)length;
  result(seq, cmd, PILLOW_WIRE_STAGE_FAILED, PILLOW_WIRE_RESULT_UNSUPPORTED, NULL, 0);
#endif
}

/**
 * @brief 校验 MQTT 下行帧和命令参数，执行通信优先仲裁，分发配置、查询及控制命令并发送结果。
 * @param[in] job 作业。
 * @return 无返回值。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static void process_frame(const job_t *job)
{
  pillow_ble_v2_frame_t part; /* 已完成 MQTT 回调重组的整帧。 */
  if (!pillow_protocol_ble_v2_decode(job->data.frame, job->length, &part) || part.seq > 0x7F ||
    part.ctrl != 0)
  {
    ESP_LOGW(TAG, "Invalid MQTT V2 payload");
    return;
  }
  const uint8_t seq = part.seq; /* 请求序号。 */
  uint8_t cmd = part.cmd;       /* 请求命令。 */
  if (cmd >= PILLOW_WIRE_CMD_ACK)
  {
    return;
  }
  pillow_ble_command_t command = { 0 }; /* 共用业务参数。 */
  if (cmd == PILLOW_WIRE_CMD_OTA_START)
  {
    command.cmd = cmd;
  }
  else if (!pillow_protocol_decode(cmd, part.data, part.length, &command))
  {
    ESP_LOGW(TAG, "RX cmd=0x%02X parse=unsupported/invalid parameters", cmd);
    result(seq, cmd, PILLOW_WIRE_STAGE_FAILED,
      (cmd >= PILLOW_WIRE_CMD_SET_BASIC && cmd <= PILLOW_WIRE_CMD_QUERY_FAULTS &&
        cmd != PILLOW_WIRE_CMD_RESERVED) ?
        PILLOW_WIRE_RESULT_INVALID_PARAMETER :
        PILLOW_WIRE_RESULT_UNSUPPORTED,
      NULL, 0);
    return;
  }
  ESP_LOGI(TAG, "RX cmd=0x%02X parse=ok", cmd);
#if !PILLOW_MQTT_PRESSURE_REPORT_ENABLE
  /* 禁止云端读取实时压力或重开周期上报，保留调压、停止及故障事件。 */
  if (cmd == PILLOW_WIRE_CMD_QUERY_PRESSURE || cmd == PILLOW_WIRE_CMD_SET_REPORTING)
  {
    send_frame(seq, PILLOW_WIRE_CMD_ACK, &cmd, PILLOW_WIRE_ACK_BYTES);
    result(seq, cmd, PILLOW_WIRE_STAGE_FAILED, PILLOW_WIRE_RESULT_UNSUPPORTED, NULL, 0);
    return;
  }
#endif
  if (cmd != PILLOW_WIRE_CMD_OTA_START && !is_query(cmd) && cmd != PILLOW_WIRE_CMD_SET_REPORTING &&
    (xEventGroupGetBits(events) & BLE_PRIORITY))
  {
    result(seq, cmd, PILLOW_WIRE_STAGE_FAILED, PILLOW_WIRE_RESULT_BUSY, NULL, 0);
    return;
  }
  const cmd_link_t link = { .source = TARGET_MQTT,
    .session = job->session,
    .data = part.data,
    .length = part.length,
    .seq = seq,
    .send = mqtt_reply,
    .network = mqtt_network,
#if PILLOW_MQTT_PRESSURE_REPORT_ENABLE
    .report = mqtt_report,
#endif
    .ota = mqtt_upgrade }; /* MQTT 回包路径。 */
  pillow_command_execute(&link, &command);
}

void pillow_mqtt_prepare_ota_restart(void)
{
  if (!events)
  {
    return;
  }
  xEventGroupSetBits(events, OTA_STOP_REQUEST);
  if (!(xEventGroupWaitBits(events, OTA_STOP_DONE, false, true, pdMS_TO_TICKS(3000)) & OTA_STOP_DONE))
  {
    ESP_LOGW(TAG, "MQTT stop timed out; proceeding with OTA restart");
  }
}

/**
 * @brief 从本地写入快照发送进度，切换分区后发送 100 并停止 MQTT。
 * @return 无。仅网络任务操作客户端，掉线不影响 OTA。
 */
static void poll_ota_progress(void)
{
  bool stop = (xEventGroupGetBits(events) & OTA_STOP_REQUEST) != 0; /* 已提交启动槽。 */
  if (ota_tracking && client && (xEventGroupGetBits(events) & MQTT_UP))
  {
    pillow_ota_status_t status; /* 同步读取写入字节数与总长度。 */
    pillow_ota_get_status(&status);
    if (!status.busy && status.error != ESP_OK)
    {
      uint8_t code = PILLOW_WIRE_RESULT_STORAGE; /* 通用执行错误。 */
      if (status.error == ESP_ERR_TIMEOUT)
      {
        code = PILLOW_WIRE_RESULT_TIMEOUT;
      }
      ota_tracking = result(ota_seq, PILLOW_WIRE_CMD_OTA_START, PILLOW_WIRE_STAGE_FAILED,
                       code, NULL, 0) < 0;
    }
    else if (stop || status.total > 0)
    {
      uint8_t percent = 100; /* 只有校验通过且切换启动槽后才能报告 100。 */
      if (!stop)
      {
        int written = (int)((int64_t)status.downloaded * 100 / status.total); /* 已写入比例。 */
        percent = (uint8_t)(written / OTA_PROGRESS_STEP * OTA_PROGRESS_STEP);
        if (percent == 100)
        {
          percent = 99;
        }
      }
      if (percent > ota_last)
      {
        int id = result(ota_seq, PILLOW_WIRE_CMD_OTA_START, PILLOW_WIRE_STAGE_RUNNING,
          PILLOW_WIRE_RESULT_OK, &percent, 1); /* 进度帧对应的发布编号。 */
        if (id >= 0)
        {
          ota_last = percent;
          int64_t limit = esp_timer_get_time() + 700000; /* 最后一帧最多等待 700 毫秒。 */
          while (stop && atomic_load(&published_id) != id && esp_timer_get_time() < limit)
          {
            xEventGroupWaitBits(events, PUB_ACK, true, false, pdMS_TO_TICKS(50));
          }
        }
      }
    }
  }
  if (stop)
  {
    if (client)
    {
      esp_err_t err = esp_mqtt_client_stop(client); /* 已连接时客户端主动发送 DISCONNECT。 */
      ESP_LOGI(TAG, "OTA MQTT stop: %s", esp_err_to_name(err));
    }
    xEventGroupSetBits(events, OTA_STOP_DONE);
    vTaskSuspend(NULL);
  }
}

/**
 * @brief 加载已保存网络并尝试连接，循环处理配置和下行任务，丢弃过期或旧会话命令。
 * @param[in,out] arg 参数。
 * @return 无返回值。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static void worker(void *arg)
{
  (void)arg;
  if (store_network(&active, false) == ESP_OK && valid_network(&active))
  {
    have_active = true;
    esp_err_t err = connect_network(&active); /* err：错误码。 */
    if (err != ESP_OK)
    {
      ESP_LOGW(TAG, "Saved network startup: %s", esp_err_to_name(err));
    }
  }
  else
  {
    ESP_LOGI(TAG, "No saved network; waiting for BLE CMD 0x05");
  }
  job_t job; /* job：作业。 */
  for (;;)
  {
    if (xQueueReceive(jobs, &job, pdMS_TO_TICKS(100)) == pdTRUE)
    {
      if (job.config)
      {
        reconfigure(&job);
      }
      else if (job.session == atomic_load(&session) &&
        esp_timer_get_time() - job.queued_us <= 2000000 && (xEventGroupGetBits(events) & MQTT_UP))
      {
        process_frame(&job);
      }
      else
      {
        ESP_LOGW(TAG, "Stale/disconnected downlink discarded");
      }
    }
    poll_ota_progress();
    cmd_link_t route = { .source = TARGET_MQTT,
      .session = atomic_load(&session) }; /* 只向原连接发送终态。 */
    if (client && (xEventGroupGetBits(events) & MQTT_UP))
    {
      route.send = mqtt_reply;
    }
    command_poll_targets(&route);
    if (!client || !(xEventGroupGetBits(events) & MQTT_UP))
    {
      fault_stream = (fault_report_stream_t){ 0 };
      continue;
    }
    unsigned current_session = atomic_load(&session); /* 捕获短暂断线重连。 */
    if (fault_session != current_session)
    {
      fault_stream = (fault_report_stream_t){ 0 };
      fault_session = current_session;
    }
    if (!pillow_mqtt_report_ready())
    {
      continue;
    }
#if PILLOW_MQTT_PRESSURE_REPORT_ENABLE
    /* 周期压力优先走 MQTT，蓝牙优先标志仍用于下行指令仲裁。 */
    {
      int64_t now = esp_timer_get_time(); /* 单调时钟，单位微秒。 */
      portENTER_CRITICAL(&report_lock);
      /* 编译开关优先于云端的周期设置。 */
      bool due = reporting && now >= next_report; /* 周期上报是否到期。 */
      if (due)
      {
        next_report = now + (int64_t)report_ms * 1000;
      }
      portEXIT_CRITICAL(&report_lock);
      uint8_t status[PILLOW_STATUS_BYTES]; /* 未就绪时跳过本次采样。 */
      if (due && pillow_read_status(status))
      {
        send_frame(next_event_seq(), PILLOW_WIRE_CMD_PRESSURE, status, sizeof(status));
      }
    }
#endif
    for (unsigned i = 0; i < 8; ++i)
    {
      fault_report_stream_t pending = fault_stream; /* 仅入队成功才提交游标。 */
      uint8_t data[PILLOW_WIRE_FAULT_EVENT_BYTES];  /* 单条0x85发生或恢复事件。 */
      if (!fault_report_next(&pending, data))
      {
        fault_stream = pending;
        break;
      }
      if (send_frame(next_event_seq(), PILLOW_WIRE_CMD_FAULT_EVENT, data, sizeof(data)) < 0)
      {
        break;
      }
      fault_stream = pending;
    }
  }
}

/**
 * @brief 创建网络事件、任务队列及配置互斥资源，初始化 Wi-Fi 并启动 MQTT 工作任务。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t pillow_mqtt_init(void)
{
  if (jobs)
  {
    return ESP_ERR_INVALID_STATE;
  }
  esp_err_t nvs_status = nvs_flash_init(); /* 不擦除存储，失败时上报已有存储故障类。 */
  if (nvs_status != ESP_OK)
  {
    fault_report_set(REPORT_STORAGE, 0, true);
    ESP_LOGE(TAG, "NVS init failed: %s", esp_err_to_name(nvs_status));
    return nvs_status;
  }
  ESP_RETURN_ON_ERROR(esp_netif_init(), TAG, "netif init");
  esp_err_t err = esp_event_loop_create_default(); /* err：错误码。 */
  if (err != ESP_OK && err != ESP_ERR_INVALID_STATE)
  {
    return err;
  }
  events = xEventGroupCreate();
  jobs = xQueueCreate(4, sizeof(job_t));
  config_slot = xSemaphoreCreateBinary();
  if (!events || !jobs || !config_slot)
  {
    return ESP_ERR_NO_MEM;
  }
  xSemaphoreGive(config_slot);
  if (!esp_netif_create_default_wifi_sta())
  {
    return ESP_ERR_NO_MEM;
  }
  wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT(); /* init：初始化。 */
  ESP_RETURN_ON_ERROR(esp_wifi_init(&init), TAG, "Wi-Fi init");
  ESP_RETURN_ON_ERROR(esp_wifi_set_storage(WIFI_STORAGE_RAM), TAG, "Wi-Fi RAM config");
  ESP_RETURN_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_STA), TAG, "Wi-Fi mode");
  ESP_RETURN_ON_ERROR(
    esp_wifi_set_country_code(PILLOW_WIFI_COUNTRY_CODE, false), TAG, "Wi-Fi country");
  ESP_RETURN_ON_ERROR(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event, NULL),
    TAG, "Wi-Fi events");
  ESP_RETURN_ON_ERROR(
    esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event, NULL), TAG, "IP events");

  uint8_t mac[6]; /* mac：mac。 */
  /* Use the same Bluetooth interface MAC as the BLE advertising identity. */
  ESP_RETURN_ON_ERROR(esp_read_mac(mac, ESP_MAC_BT), TAG, "Bluetooth MAC");
  snprintf(device_id, sizeof(device_id), "%02X%02X%02X%02X%02X%02X", mac[0], mac[1], mac[2], mac[3],
    mac[4], mac[5]);
  snprintf(client_id, sizeof(client_id), "pillow_%s", device_id);
  snprintf(down_topic, sizeof(down_topic), "pillow/down/%s", device_id);
  snprintf(up_topic, sizeof(up_topic), "pillow/up/%s", device_id);
  ESP_RETURN_ON_ERROR(task_manager_create(PILLOW_TASK_NETWORK, worker, NULL), TAG, "network task");
  ESP_LOGI(TAG, "MQTT enabled: client=%s up=%s", client_id, up_topic);
  return ESP_OK;
}

/**
 * @brief 校验网络配置命令，独占配置槽并将候选配置提交给网络工作任务。
 * @param[in] command 命令。
 * @param[in] token 原请求编号。
 * @param[in] done 网络任务执行完毕时调用的回调。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t pillow_mqtt_configure(
  const pillow_ble_command_t *command, uint32_t token, pillow_mqtt_config_done_t done)
{
  if (!command || command->cmd != PILLOW_WIRE_CMD_SET_NETWORK || !valid_network(&command->network))
  {
    return ESP_ERR_INVALID_ARG;
  }
  if (!jobs || !config_slot)
  {
    return ESP_ERR_INVALID_STATE;
  }
  if (xSemaphoreTake(config_slot, 0) != pdTRUE)
  {
    return ESP_ERR_INVALID_STATE;
  }
  if (pillow_ota_is_busy())
  {
    xSemaphoreGive(config_slot);
    return ESP_ERR_INVALID_STATE;
  }
  job_t job = { .config = true, .config_token = token, .config_done = done }; /* 配网任务。 */
  job.data.network = command->network;
  if (xQueueSend(jobs, &job, 0) != pdPASS)
  {
    xSemaphoreGive(config_slot);
    return ESP_ERR_NO_MEM;
  }
  return ESP_OK;
}

/**
 * @brief 设置或清除 BLE 优先事件位，供 MQTT 下行命令仲裁使用。
 * @param[in] ready 就绪标志。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void pillow_mqtt_set_ble_priority(bool ready)
{
  if (!events)
  {
    return;
  }
  if (ready)
  {
    xEventGroupSetBits(events, BLE_PRIORITY);
  }
  else
  {
    xEventGroupClearBits(events, BLE_PRIORITY);
  }
}

/**
 * @brief 读取网络任务发布的 Wi-Fi 和 MQTT 状态。
 * @param[out] status 两个网络状态字节。
 */
void pillow_mqtt_get_network_status(uint8_t status[2])
{
  status[0] = atomic_load(&wifi_state);
  status[1] = atomic_load(&mqtt_state);
}

/** @brief 同一次读取连接和订阅标志，断线后允许蓝牙接手。 */
bool pillow_mqtt_report_ready(void)
{
  const EventBits_t required = MQTT_UP | SUB_OK; /* 已连接且订阅就绪。 */
  return events && (xEventGroupGetBits(events) & required) == required;
}
#else
/** @brief 未编入 MQTT 时由蓝牙承担周期上报。 */
bool pillow_mqtt_report_ready(void)
{
  return false;
}

/**
 * @brief MQTT 编译禁用时直接返回成功，不创建网络资源或工作任务。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t pillow_mqtt_init(void)
{
  return ESP_OK;
}

/**
 * @brief 校验网络配置命令；当前为未实现的占位接口，返回 ESP_ERR_NOT_SUPPORTED，不操作硬件。
 * @param[in] command 命令。
 * @param[in] token 原请求编号。
 * @param[in] done 配网完成回调。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t pillow_mqtt_configure(
  const pillow_ble_command_t *command, uint32_t token, pillow_mqtt_config_done_t done)
{
  (void)command;
  (void)token;
  (void)done;
  return ESP_ERR_NOT_SUPPORTED;
}

/**
 * @brief 在网络功能禁用时返回断开状态。
 * @param[out] status 两个网络状态字节。
 */
void pillow_mqtt_get_network_status(uint8_t status[2])
{
  status[0] = PILLOW_WIRE_NETWORK_DISCONNECTED;
  status[1] = PILLOW_WIRE_NETWORK_DISCONNECTED;
}

/**
 * @brief MQTT 编译禁用时忽略 BLE 优先标志，不更新网络仲裁状态。
 * @param[in] ready 就绪标志。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void pillow_mqtt_set_ble_priority(bool ready)
{
  (void)ready;
}
void pillow_mqtt_prepare_ota_restart(void)
{
  /* 未启用 MQTT，无连接需要停止。 */
}
#endif
