/**
 * @file mqtt_service.c
 * @brief MQTT 服务实现。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#include "mqtt_service.h"
#include "task_manager.h"
#if PILLOW_MQTT_ENABLED
#include <string.h>
#include <stdio.h>
#include <stdatomic.h>
#include "esp_log.h"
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

#define FRAME_MAX 494
#define WIFI_UP BIT0
#define MQTT_UP BIT1
#define SUB_OK BIT2
#define BLE_PRIORITY BIT3
#define PUB_ACK BIT4
#define CONFIG_TIMEOUT_MS 30000
static const char *TAG = "pillow_mqtt"; /* TAG：日志标签。 */
typedef __typeof__(((pillow_ble_command_t *)0)->network) network_t;

typedef struct
{
  bool config;       /* config：配置。 */
  bool from_mqtt;    /* from_mqtt：from MQTT。 */
  size_t length;     /* length：长度。 */
  unsigned session;  /* session：会话。 */
  int64_t queued_us; /* queued_us：已入队 微秒。 */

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
static bool reporting = true;                                   /* reporting：报告。 */
static uint16_t report_ms = 1000;                               /* report_ms：报告 毫秒。 */
static int64_t next_report;                                     /* next_report：下次 报告。 */
static portMUX_TYPE report_lock = portMUX_INITIALIZER_UNLOCKED; /* report_lock：报告 锁。 */

/**
 * @brief 构造含帧头、长度和 CRC 的二进制响应，通过 MQTT 上行主题发布。
 * @param[in] cmd 命令。
 * @param[in] data 数据。
 * @param[in] length 长度。
 * @return 返回 int 类型的计算或查询结果，具体取值见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static int send_frame(uint8_t cmd, const uint8_t *data, size_t length)
{
  /* Only this network worker owns publishing and client start/stop/destroy. */
  const int qos = cmd == 0x82 ? 0 : 1;         /* qos：qos。 */
  const bool retain = false, store = qos == 0; /* retain：retain；store：存储。 */
  const bool connected = client && (xEventGroupGetBits(events) & MQTT_UP) &&
    esp_mqtt_client_get_state(client) == MQTT_CLIENT_STATE_CONNECTED; /* connected：连接标志。 */
  const int outbox = client ? esp_mqtt_client_get_outbox_size(client) : -1; /* outbox：outbox。 */
  if (!connected || length > FRAME_MAX - 8 || (length && !data) || (qos == 0 && outbox != 0))
  {
    /* At most one queued periodic sample; never build an offline backlog. */
    ESP_LOGW(TAG,
      "[MQTT TX] SKIP connected=%d topic=%s payload_len=%zu cmd=0x%02X qos=%d retain=%d store=%d outbox=%d skipped=%lu reason=%s",
      connected, up_topic, length + 8, cmd, qos, retain, store, outbox, ++tx_skipped,
      !connected                                      ? "disconnected" :
        (length > FRAME_MAX - 8 || (length && !data)) ? "invalid payload" :
                                                        "outbox busy");
    return -1;
  }
  uint8_t frame[FRAME_MAX] = { 0xa5, 0xa5, (uint8_t)((length + 8) >> 8), (uint8_t)(length + 8), 1,
    cmd }; /* frame：帧。 */
  if (length)
  {
    memcpy(frame + 6, data, length);
  }
  uint16_t crc = pillow_protocol_crc16(frame, length + 6); /* crc：CRC。 */
  frame[length + 6] = crc >> 8;
  frame[length + 7] = crc;
  int id = esp_mqtt_client_enqueue(
    client, up_topic, (const char *)frame, length + 8, qos, retain, store); /* id：标识。 */
  ++tx_count;
  if (id >= 0)
  {
    ++tx_enqueued; /* QoS 0 success is message id 0. */
  }
  else
  {
    ++tx_failed;
  }
  ESP_LOGI(TAG,
    "[MQTT TX] connected=%d topic=%s payload_len=%zu cmd=0x%02X qos=%d retain=%d store=%d outbox=%d api_ret=%d attempt=%lu enqueue_ok=%lu enqueue_fail=%lu (generated; network delivery/business result unconfirmed)",
    connected, up_topic, length + 8, cmd, qos, retain, store, outbox, id, tx_count, tx_enqueued,
    tx_failed);
  return id;
}

/**
 * @brief 组装原命令、执行状态、错误码及附加字段，发送 MQTT 命令结果响应。
 * @param[in] cmd 命令。
 * @param[in] stage stage。
 * @param[in] code 代码。
 * @param[in] extra 附加。
 * @param[in] length 长度。
 * @return 返回 int 类型的计算或查询结果，具体取值见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static int result(uint8_t cmd, uint8_t stage, uint8_t code, const uint8_t *extra, size_t length)
{
  uint8_t data[FRAME_MAX - 8] = { cmd, stage, code, 0 }; /* data：数据。 */
  if (length > sizeof(data) - 4)
  {
    return -1;
  }
  if (length)
  {
    memcpy(data + 4, extra, length);
  }
  return send_frame(0x84, data, length + 4);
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
    atomic_store(&wifi_state, 2);
    xEventGroupSetBits(events, WIFI_UP);
    const ip_event_got_ip_t *ip = data; /* ip：ip。 */
    if (ip)
    {
      ESP_LOGI(TAG, "Wi-Fi got IP: " IPSTR, IP2STR(&ip->ip_info.ip));
    }
  }
  else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START)
  {
    if (!atomic_load(&wifi_reconnect_allowed))
    {
      return;
    }
    atomic_store(&wifi_state, 1);
    esp_err_t err = esp_wifi_connect(); /* err：错误码。 */
    if (err != ESP_OK)
    {
      ESP_LOGW(TAG, "Wi-Fi connect request failed: %s", esp_err_to_name(err));
    }
  }
  else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_STOP)
  {
    xEventGroupClearBits(events, WIFI_UP | MQTT_UP | SUB_OK);
  }
  else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED)
  {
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
    atomic_store(&wifi_state, 1);
    xEventGroupClearBits(events, WIFI_UP | MQTT_UP | SUB_OK);
    esp_err_t err = esp_wifi_connect(); /* err：错误码。 */
    if (err != ESP_OK)
    {
      ESP_LOGW(TAG, "Wi-Fi reconnect request failed: %s", esp_err_to_name(err));
    }
  }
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
  case MQTT_EVENT_CONNECTED:
    atomic_store(&mqtt_state, 1);
    xEventGroupSetBits(events, MQTT_UP);
    atomic_store(&sub_id, esp_mqtt_client_subscribe(e->client, down_topic, 1));
    portENTER_CRITICAL(&report_lock);
    reporting = true;
    report_ms = 1000;
    next_report = 0;
    portEXIT_CRITICAL(&report_lock);
    ESP_LOGI(TAG, "Broker connected; subscribing %s", down_topic);
    break;
  case MQTT_EVENT_SUBSCRIBED:
    if (e->msg_id == atomic_load(&sub_id) && e->data_len == 1 && e->data &&
      (uint8_t)e->data[0] == 1)
    {
      atomic_store(&mqtt_state, 2);
      xEventGroupSetBits(events, SUB_OK);
      ESP_LOGI(TAG, "Downlink subscription ready (QoS 1)");
    }
    else
    {
      atomic_store(&mqtt_state, 3);
      ESP_LOGW(TAG, "Subscription rejected or QoS 1 not granted");
    }
    break;
  case MQTT_EVENT_PUBLISHED:
    ESP_LOGI(TAG, "Broker PUBACK id=%d (not business success)", e->msg_id);
    atomic_store(&published_id, e->msg_id);
    xEventGroupSetBits(events, PUB_ACK);
    break;
  case MQTT_EVENT_ERROR:
    atomic_store(&mqtt_state, 3);
    ESP_LOGW(TAG, "MQTT connection/transport error");
    break;
  case MQTT_EVENT_DISCONNECTED:
    atomic_store(&mqtt_state, 1);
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
      if (e->total_data_len < 8)
      {
        ESP_LOGW(TAG, "[MQTT RX] DROP: payload too short (minimum 8)");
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
  atomic_store(&wifi_state, 1);
  atomic_store(&mqtt_state, 0);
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
    atomic_store(&wifi_state, 3);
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
  atomic_store(&mqtt_state, 1);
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
    atomic_store(&mqtt_state, 3);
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
  /* For MQTT changes preserve the old connection until accepted is PUBACKed. */
  if (job->from_mqtt)
  {
    uint8_t cmd = 5; /* cmd：命令。 */
    send_frame(0x80, &cmd, 1);
    if (!wait_published(result(5, 1, 0, NULL, 0)))
    {
      result(5, 4, 5, NULL, 0);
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
      result(5, 3, 0, NULL, 0);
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
      result(5, 4, err == ESP_ERR_TIMEOUT ? 5 : 8, NULL, 0);
    }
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
  return cmd == 3 || cmd == 9 || cmd == 0x0b || cmd == 0x0c || cmd == 0x0e;
}

/**
 * @brief 校验 MQTT 下行帧和命令参数，执行通信优先仲裁，分发配置、查询及控制命令并发送结果。
 * @param[in] job 作业。
 * @return 无返回值。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static void process_frame(const job_t *job)
{
  const uint8_t *p = job->data.frame; /* p：指针。 */
  size_t n = job->length;             /* n：元素数量。 */
  if (n < 8 || n > FRAME_MAX || p[0] != 0xa5 || p[1] != 0xa5 || (((size_t)p[2] << 8) | p[3]) != n ||
    p[4] != 1 || pillow_protocol_crc16(p, n - 2) != (((uint16_t)p[n - 2] << 8) | p[n - 1]))
  {
    ESP_LOGW(
      TAG, "RX topic=%s len=%zu payload=<redacted> parse=invalid frame; discarded", down_topic, n);
    return;
  }
  uint8_t cmd = p[5]; /* cmd：命令。 */
  /* Never dump untrusted data or network credentials, even with a bad CRC. */
  ESP_LOGI(TAG, "RX topic=%s len=%zu cmd=%02X payload=<redacted> frame=valid", down_topic, n, cmd);
  /* Never ACK uplink commands, including frames looped back by a server. */
  if (cmd >= 0x80)
  {
    return;
  }
  pillow_ble_command_t command = { 0 }; /* command：命令。 */
  if (!pillow_protocol_decode(cmd, p + 6, n - 8, &command))
  {
    ESP_LOGW(TAG, "RX cmd=%02X parse=unsupported/invalid parameters", cmd);
    result(cmd, 4, (cmd >= 1 && cmd <= 0x0e && cmd != 0x0d) ? 1 : 2, NULL, 0);
    return;
  }
  ESP_LOGI(TAG, "RX cmd=%02X parse=ok", cmd);
  if (!is_query(cmd) && (xEventGroupGetBits(events) & BLE_PRIORITY))
  {
    result(cmd, 4, 3, NULL, 0);
    return;
  }
  if (cmd == 5)
  {
    if (!valid_network(&command.network))
    {
      result(cmd, 4, 1, NULL, 0);
    }
    else if (xSemaphoreTake(config_slot, 0) != pdTRUE)
    {
      result(cmd, 4, 3, NULL, 0);
    }
    else
    {
      job_t config = { .config = true, .from_mqtt = true }; /* config：配置。 */
      config.data.network = command.network;
      reconfigure(&config);
    }
    return;
  }
  if (cmd == 0x0a)
  {
    send_frame(0x80, &cmd, 1);
    portENTER_CRITICAL(&report_lock);
    reporting = command.reporting.enabled;
    report_ms = command.reporting.period_ms;
    next_report = 0;
    portEXIT_CRITICAL(&report_lock);
    result(cmd, 3, 0, NULL, 0);
  }
  else if (cmd == 0x0c)
  {
    uint8_t status[] = { atomic_load(&wifi_state), atomic_load(&mqtt_state) }; /* status：状态。 */
    send_frame(0x80, &cmd, 1);
    result(cmd, 3, 0, status, sizeof(status));
  }
  else if (cmd == 0x0b)
  {
    /* Product identity strings must be explicitly supplied, not invented. */
    result(cmd, 4, 4, NULL, 0);
  }
  else if (cmd == 3 || cmd == 9)
  {
    uint8_t type = command.query_type; /* type：类型。 */
    if (cmd == 9 && type == 0xff)
    {
      for (type = 1; type <= 3; ++type)
      {
        result(cmd, 4, 4, &type, 1);
      }
    }
    else
    {
      result(cmd, 4, 4, cmd == 9 ? &type : NULL, cmd == 9 ? 1 : 0);
    }
  }
  else
  {
    /* No actuator/storage/sleep business backend is active in this build. */
    result(cmd, 4, 2, NULL, 0);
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
  ESP_RETURN_ON_ERROR(nvs_flash_init(), TAG, "NVS init");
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
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t pillow_mqtt_configure(const pillow_ble_command_t *command)
{
  if (!command || command->cmd != 5 || !valid_network(&command->network))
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
  job_t job = { .config = true }; /* job：作业。 */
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
#else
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
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t pillow_mqtt_configure(const pillow_ble_command_t *command)
{
  (void)command;
  return ESP_ERR_NOT_SUPPORTED;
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
#endif
