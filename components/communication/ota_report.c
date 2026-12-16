/**
 * @file ota_report.c
 * @brief 云端升级状态上报及重启恢复
 * @author zhang
 * @date 2026-12-16
 */
#include "ota_report.h"
#include "esp_http_client.h"
#include "esp_ota_ops.h"
#include "esp_app_desc.h"
#include "esp_timer.h"
#include "esp_mac.h"
#include "esp_log.h"
#include "task_manager.h"
#include "freertos/queue.h"
#include "cJSON.h"
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <strings.h>
#include <string.h>
#include <inttypes.h>

static QueueHandle_t reports;               /* 传递不可变的上报快照。 */
static cloud_record_t record;               /* 受理后交由 OTA 工作任务独占。 */
static atomic_bool outstanding, reboot_ack; /* 未确认任务及重启报告确认。 */
static char identity[13];                   /* 与 MQTT 一致的蓝牙地址。 */
static int64_t last_time;                   /* 上次进度产生时间。 */
static unsigned last_progress, checkpoint;  /* 最近上报及持久化百分比。 */

typedef struct
{
  char body[512]; /* 有界响应体。 */
  size_t length;  /* 累计字节。 */
  unsigned retry; /* 限流等待秒数。 */
  bool invalid;   /* 响应体异常。 */
} response_t;

/**
 * @brief 获取成功写入比例。
 * @param[in] s 状态快照。
 * @return 百分比。
 */
static unsigned percent(const cloud_snapshot_t *s)
{
  if (!s->total)
  {
    return 0;
  }
  return (uint64_t)s->written * 100 / s->total;
}

/**
 * @brief 编码受控文本字段及整数。
 * @param[in] s 状态快照。
 * @param[out] body 发送缓冲。
 * @return 完整编码时为真。
 */
static bool encode(const cloud_snapshot_t *s, char *body)
{
  const char *version = esp_app_get_description()->version; /* 工程生成的 V主.次.修订。 */
  if (strnlen(version, 32) >= 32 || strpbrk(version, "\"\\\r\n\t"))
  {
    return false;
  }
  int n = snprintf(body, sizeof(record.terminal),
    "{\"deviceId\":\"%s\",\"reportSeq\":%" PRIu32 ",\"status\":%u,\"progress\":%u,"
    "\"totalSize\":%" PRIu32 ",\"downloadedSize\":%" PRIu32 ",\"errorCode\":%u,"
    "\"httpCode\":%u,\"version\":\"%s\",\"sha256\":\"%s\"}",
    identity, s->seq, s->state, percent(s), s->total, s->written, s->error, s->http, version,
    s->sha); /* 实际编码长度。 */
  return n > 0 && n < sizeof(record.terminal);
}

/**
 * @brief 收集响应体及限流时间。
 * @param[in] event HTTP 事件。
 * @return 回调结果。
 */
static esp_err_t response_event(esp_http_client_event_t *event)
{
  response_t *r = event->user_data; /* 本次上报的应答。 */
  if (event->event_id == HTTP_EVENT_ON_DATA && event->data_len > 0)
  {
    if (event->data_len >= sizeof(r->body) - r->length || memchr(event->data, 0, event->data_len))
    {
      r->invalid = true;
    }
    else
    {
      memcpy(r->body + r->length, event->data, event->data_len);
      r->length += event->data_len;
    }
  }
  if (event->event_id == HTTP_EVENT_ON_HEADER && !strcasecmp(event->header_key, "Retry-After"))
  {
    r->retry = strtoul(event->header_value, NULL, 10);
  }
  return ESP_OK;
}

/**
 * @brief 核对后台业务确认。
 * @param[in] response HTTP 响应。
 * @param[in] seq 原序号。
 * @return 确认匹配时为真。
 */
static bool confirmed(const response_t *response, uint32_t seq)
{
  cJSON *json = cJSON_ParseWithOpts(response->body, NULL, true);       /* 严格解析完整响应。 */
  cJSON *id = cJSON_GetObjectItemCaseSensitive(json, "deviceId");      /* 设备身份。 */
  cJSON *code = cJSON_GetObjectItemCaseSensitive(json, "code");        /* 处理结果。 */
  cJSON *number = cJSON_GetObjectItemCaseSensitive(json, "reportSeq"); /* 已接收序号。 */
  bool ok = !response->invalid && cJSON_IsString(id) && !strcmp(id->valuestring, identity) &&
    cJSON_IsNumber(code) && code->valuedouble == 0 && cJSON_IsNumber(number) &&
    number->valuedouble == seq; /* 三项同时匹配。 */
  cJSON_Delete(json);
  return ok;
}

/**
 * @brief 使用独立的测试 HTTP 连接发送一份 JSON。
 * @param[in] body 原始 JSON。
 * @param[in] seq 原始序号。
 * @param[out] delay 限流秒数。
 * @return 确认、可重试或永久失败分别返回 1、0、负值。
 */
static int post(const char *body, uint32_t seq, unsigned *delay)
{
  response_t response = { 0 }; /* 响应回调上下文。 */
  esp_http_client_config_t config = { .url = CONFIG_PILLOW_OTA_REPORT_URL,
    .method = HTTP_METHOD_POST,
    .disable_auto_redirect = true,
    .timeout_ms = 5000,
    .event_handler = response_event,
    .user_data = &response }; /* 禁止转发认证信息。 */
  if (!ota_report_ready())
  {
    return -1;
  }
  esp_http_client_handle_t client = esp_http_client_init(&config); /* 上报独立连接。 */
  if (!client)
  {
    return 0;
  }
  char auth[180]; /* 测试令牌请求头，不记录日志。 */
  snprintf(auth, sizeof(auth), "Bearer %s", ota_storage_token());
  int result = 0; /* 默认可重试。 */
  if (esp_http_client_set_header(client, "Content-Type", "application/json") == ESP_OK &&
    esp_http_client_set_header(client, "Authorization", auth) == ESP_OK &&
    esp_http_client_set_post_field(client, body, strlen(body)) == ESP_OK &&
    esp_http_client_perform(client) == ESP_OK)
  {
    int status = esp_http_client_get_status_code(client); /* POST 响应码。 */
    if (status == 200 && confirmed(&response, seq))
    {
      result = 1;
    }
    else if (status == 429)
    {
      *delay = response.retry;
    }
    else if (status >= 300 && status < 500 && status != 408)
    {
      ESP_LOGE("ota", "Report rejected HTTP %d", status);
      result = -1;
    }
  }
  esp_http_client_cleanup(client);
  return result;
}

/**
 * @brief 顺序发布报告，终态只在后台确认后删除。
 * @param[in] arg 保留参数。
 */
static void report_worker(void *arg)
{
  (void)arg;
  static const unsigned backoff[] = { 2, 5, 10, 30, 60 }; /* 重试间隔，单位秒。 */
  cloud_snapshot_t item;                                  /* 当前待发送快照。 */
  for (;;)
  {
    task_manager_heartbeat(PILLOW_TASK_OTA_REPORT);
    if (xQueueReceive(reports, &item, pdMS_TO_TICKS(500)) != pdTRUE)
    {
      continue;
    }
    char body[sizeof(record.terminal)];          /* 终态必须原文重试。 */
    bool terminal = item.state >= CLOUD_SUCCESS; /* 需要可靠确认。 */
    if (terminal)
    {
      memcpy(body, record.terminal, sizeof(body));
    }
    else if (!encode(&item, body))
    {
      continue;
    }
    unsigned index = 0; /* 退避档位。 */
    for (;;)
    {
      unsigned delay = 0;                        /* 服务器指定等待。 */
      int result = post(body, item.seq, &delay); /* 本次发送结果。 */
      if (result == 1)
      {
        if (item.state == CLOUD_REBOOTING)
        {
          atomic_store(&reboot_ack, true);
        }
        if (!terminal)
        {
          break;
        }
        if (ota_storage_clear())
        {
          atomic_store(&outstanding, false);
          break;
        }
      }
      if (result < 0)
      {
        ESP_LOGE("ota", "Report needs operator attention, seq=%" PRIu32, item.seq);
        break;
      }
      if (!terminal && !delay)
      {
        break;
      }
      if (!delay)
      {
        delay = backoff[index];
        if (index < 4)
        {
          index++;
        }
      }
      while (delay--)
      {
        task_manager_heartbeat(PILLOW_TASK_OTA_REPORT);
        vTaskDelay(pdMS_TO_TICKS(1000));
      }
      if (!terminal)
      {
        break;
      }
    }
  }
}

/**
 * @brief 初始化报告队列及独立工作任务。
 * @return 初始化结果。
 */
esp_err_t ota_report_init(void)
{
  uint8_t mac[6];                            /* 与 MQTT 的 deviceId 使用同一接口。 */
  esp_err_t err = ota_storage_init(&record); /* 先恢复序号及记录。 */
  if (err != ESP_OK || esp_read_mac(mac, ESP_MAC_BT) != ESP_OK)
  {
    return ESP_FAIL;
  }
  snprintf(identity, sizeof(identity), "%02X%02X%02X%02X%02X%02X", mac[0], mac[1], mac[2], mac[3],
    mac[4], mac[5]);

  reports = xQueueCreate(12, sizeof(cloud_snapshot_t));
  if (!reports)
  {
    return ESP_ERR_NO_MEM;
  }
  atomic_store(&outstanding, record.schema != 0);
  err = task_manager_create(PILLOW_TASK_OTA_REPORT, report_worker, NULL);
  if (err != ESP_OK)
  {
    vQueueDelete(reports);
    reports = NULL;
    atomic_store(&outstanding, false);
  }
  return err;
}

/** @brief 检查隔离测试环境配置。 @return 配置可用时为真。 */
bool ota_report_ready(void)
{
  return reports && ota_storage_token()[0] && !strncmp(CONFIG_PILLOW_OTA_REPORT_URL, "http://", 7);
}

/** @brief 检查上次终态。 @return 尚有未确认任务时为真。 */
bool ota_report_pending(void)
{
  return atomic_load(&outstanding);
}

/**
 * @brief 推送状态快照，队列拥塞时淘汰过时的进度。
 */
static void publish(void)
{
  if (xQueueSend(reports, &record.data, 0) != pdTRUE)
  {
    cloud_snapshot_t old; /* 已被新报告覆盖的旧快照。 */
    xQueueReceive(reports, &old, 0);
    xQueueSend(reports, &record.data, 0);
  }
}

/**
 * @brief 记录关键阶段。
 * @param[in] state 升级阶段。
 * @param[in] error 协议错误码。
 * @return 持久化及入队成功时为真。
 */
bool ota_report_phase(cloud_phase_t state, cloud_error_t error)
{
  record.data.state = state;
  record.data.error = error;
  record.data.seq = ota_storage_next();
  if (!record.data.seq || (state >= CLOUD_SUCCESS && !encode(&record.data, record.terminal)) ||
    !ota_storage_save(&record))
  {
    ESP_LOGE("ota", "Cannot persist phase %d", state);
    return false;
  }
  last_time = esp_timer_get_time();
  publish();
  return true;
}

/**
 * @brief 持久化受理记录。
 * @param[in] sha 小写摘要。
 * @return 成功时为真。
 */
bool ota_report_begin(const char *sha)
{
  record = (cloud_record_t){ .schema = 1, .original = esp_ota_get_running_partition()->address };
  memcpy(record.previous, esp_app_get_description()->version, 32);
  memcpy(record.data.sha, sha, 65);
  checkpoint = 0;
  last_progress = 0;
  atomic_store(&reboot_ack, false);
  atomic_store(&outstanding, true);
  if (!ota_report_phase(CLOUD_ACCEPTED, CLOUD_OK))
  {
    atomic_store(&outstanding, false);
    return false;
  }
  return true;
}

/**
 * @brief 更新进度，限制普通进度频率并按四分之一保存检查点。
 * @param[in] http GET 状态。
 * @param[in] total 固件大小。
 * @param[in] written 已写入字节。
 */
void ota_report_progress(int http, int total, int written)
{
  cloud_snapshot_t *s = &record.data; /* 当前下载阶段。 */
  s->http = http > 0 ? http : 0;
  s->total = total;
  s->written = written;
  unsigned value = percent(s);                        /* 当前比例。 */
  int64_t elapsed = esp_timer_get_time() - last_time; /* 距上报间隔。 */
  if (value < 100 && elapsed < 5000000 && (value < last_progress + 5 || elapsed < 1000000))
  {
    return;
  }
  last_progress = value;
  last_time = esp_timer_get_time();
  s->seq = ota_storage_next();
  if (s->seq)
  {
    if (value / 25 > checkpoint && ota_storage_save(&record))
    {
      checkpoint = value / 25;
    }
    publish();
  }
}

/**
 * @brief 设置启动分区前保存候选镜像。
 * @param[in] target 分区地址。
 * @param[in] version 版本字符串。
 * @param[in] elf 镜像 ELF 标识。
 * @return 是否可继续切换。
 */
bool ota_report_candidate(uint32_t target, const char *version, const uint8_t *elf)
{
  record.target = target;
  memcpy(record.candidate, version, 32);
  memcpy(record.elf, elf, 32);
  return ota_storage_save(&record);
}

/**
 * @brief 识别新镜像、已确认镜像、回滚与下载中断。
 * @param[in] pending 本次启动需要验收。
 * @return 待验收镜像身份正确时为真。
 */
bool ota_report_restore(bool pending)
{
  if (!ota_report_pending())
  {
    return true;
  }
  if (record.terminal[0])
  {
    if (pending)
    {
      return false;
    }
    publish();
    return true;
  }
  const esp_partition_t *running = esp_ota_get_running_partition(); /* 当前启动槽。 */
  const esp_app_desc_t *desc = esp_app_get_description();           /* 当前运行版本。 */
  if (record.target == running->address && !memcmp(record.elf, desc->app_elf_sha256, 32) &&
    !memcmp(record.candidate, desc->version, 32))
  {
    if (pending)
    {
      return ota_report_phase(CLOUD_SELF_TEST, CLOUD_OK);
    }
    esp_ota_img_states_t state; /* 断电前可能已经完成确认。 */
    if (esp_ota_get_state_partition(running, &state) == ESP_OK && state == ESP_OTA_IMG_VALID)
    {
      ota_report_phase(CLOUD_SUCCESS, CLOUD_OK);
      return true;
    }
  }
  if (pending)
  {
    return false;
  }
  const esp_partition_t *bad = esp_ota_get_last_invalid_partition(); /* 回滚候选槽。 */
  if (record.target && record.original == running->address &&
    ((bad && bad->address == record.target) || record.data.state == CLOUD_SELF_TEST))
  {
    ota_report_phase(CLOUD_ROLLBACK, CLOUD_REVERTED);
  }
  else
  {
    ota_report_phase(CLOUD_FAILED, CLOUD_INTERRUPTED);
  }
  return true;
}

/** @brief 等待重启报告确认，至多三秒。 */
void ota_report_wait(void)
{
  for (int i = 0; i < 30 && !atomic_load(&reboot_ack); i++)
  {
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}
