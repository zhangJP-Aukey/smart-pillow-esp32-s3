/**
 * @file ota_service.c
 * @brief 串行执行 HTTP 应用固件升级及首次启动验收。
 * @author zhang
 * @date 2026-12-14
 */
#include "ota_service.h"
#include "ota_report.h"
#include <strings.h>
#include "boot_fill.h"
#include "task_manager.h"
#include "esp_app_desc.h"
#include "esp_ota_ops.h"
#include "esp_http_client.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "freertos/queue.h"
#include "psa/crypto.h"
#include <string.h>
#include <stdio.h>

static QueueHandle_t s_queue;                                           /* OTA 工作任务请求队列。 */
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;              /* 进度状态临界区锁。 */
static pillow_ota_status_t s_status = { .phase = "idle", .total = -1 }; /* 对外发布的状态。 */
static char active_sha[65];                                             /* 仅在状态锁内访问。 */
static cloud_error_t failure; /* 下载任务独占的错误分类。 */
static bool s_pending;        /* 当前固件是否等待首次启动验收。 */

/**
 * @brief 发布工作任务当前阶段。
 * @param[in] phase 静态阶段名称。
 * @param[in] err 操作结果。
 * @return 无。
 */
static void phase(const char *phase, esp_err_t err)
{
  portENTER_CRITICAL(&s_lock);
  s_status.phase = phase;
  s_status.error = err;
  portEXIT_CRITICAL(&s_lock);
  ESP_LOGI("ota", "phase=%s result=%s", phase, esp_err_to_name(err));
}

/**
 * @brief 复制升级进度。
 * @param[out] status 进度快照。
 * @return 无。
 */
void pillow_ota_get_status(pillow_ota_status_t *status)
{
  if (status)
  {
    portENTER_CRITICAL(&s_lock);
    *status = s_status;
    portEXIT_CRITICAL(&s_lock);
  }
}

/**
 * @brief 检测当前应用是否处于待验证状态。
 * @return true 表示固件尚未通过首次启动验收。
 */
static bool pending(void)
{
  esp_ota_img_states_t state;                                   /* 引导程序记录的 OTA 状态。 */
  const esp_partition_t *app = esp_ota_get_running_partition(); /* 当前运行的应用槽位。 */
  return app && esp_ota_get_state_partition(app, &state) == ESP_OK &&
    state == ESP_OTA_IMG_PENDING_VERIFY;
}

/**
 * @brief 待验证应用启动失败时重启以触发回滚。
 * @return 普通基线固件直接返回。
 */
void pillow_ota_startup_failed(void)
{
  if (pending())
  {
    esp_restart();
  }
}

/**
 * @brief 等待执行器唯一所有者确认关断结果。
 * @return 限时等待后的关断结果。
 */
static esp_err_t shutdown_wait(void)
{
  boot_fill_request_maintenance();
  for (unsigned i = 0; i < 100; ++i)
  {
    esp_err_t err = boot_fill_maintenance_status(); /* 执行器所有者发布的关断确认。 */
    if (err != ESP_ERR_NOT_FINISHED)
    {
      return err;
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
  return ESP_ERR_TIMEOUT;
}

/**
 * @brief 检查已有Wi-Fi是否取得IPv4地址。
 * @return true表示网络可用。
 */
static bool network_ready(void)
{
  esp_netif_t *netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF"); /* STA接口。 */
  esp_netif_ip_info_t ip = { 0 };                                       /* 网络地址快照。 */
  return netif && esp_netif_is_netif_up(netif) && esp_netif_get_ip_info(netif, &ip) == ESP_OK &&
    ip.ip.addr;
}

typedef struct
{
  bool binary;  /* 原始镜像类型。 */
  bool invalid; /* 不接受内容压缩。 */
} headers_t;

/**
 * @brief 检查云端下载的响应类型和编码。
 * @param[in] event HTTP 响应事件。
 * @return 回调处理结果。
 */
static esp_err_t header_event(esp_http_client_event_t *event)
{
  if (event->event_id == HTTP_EVENT_ON_HEADER)
  {
    headers_t *headers = event->user_data; /* 当前请求的响应标志。 */
    if (!strcasecmp(event->header_key, "Content-Type"))
    {
      headers->binary = !strcasecmp(event->header_value, "application/octet-stream");
    }
    if (!strcasecmp(event->header_key, "Content-Encoding") &&
      strcasecmp(event->header_value, "identity"))
    {
      headers->invalid = true;
    }
  }
  return ESP_OK;
}

/**
 * @brief 查询维护中的升级状态。
 * @return 验收或下载期间为真。
 */
bool pillow_ota_is_busy(void)
{
  portENTER_CRITICAL(&s_lock);
  bool busy = s_pending || s_status.busy; /* 同步快照。 */
  portEXIT_CRITICAL(&s_lock);
  return busy;
}

/**
 * @brief 检查后台下发的 HTTP 固件地址。
 * @param[in] url 解码后的地址。
 * @return 主机及路径非空且无凭据、片段或控制字符时返回真。
 */
static bool valid_download_url(const char *url)
{
  if (strncmp(url, "http://", 7) || strpbrk(url, "@#\\"))
  {
    return false;
  }
  const char *host = url + 7;             /* 跳过协议前缀。 */
  const char *path = strpbrk(host, "/?"); /* 查询参数不能代替路径。 */
  if (!path || path == host || *host == ':' || *path != '/' || !path[1] || path[1] == '?')
  {
    return false;
  }
  for (const unsigned char *p = (const unsigned char *)host; *p; ++p)
  {
    if (*p <= ' ' || *p == 0x7f)
    {
      return false;
    }
  }
  return true;
}

/**
 * @brief 校验 MQTT 固件地址并独占升级。
 * @param[in] cmd 已解码请求。
 * @return 协议受理结果码。
 */
uint8_t pillow_ota_request_cloud(const pillow_ota_command_t *cmd)
{
  if (!PILLOW_CLOUD_OTA_ENABLED || !s_queue || !ota_report_ready())
  {
    return PILLOW_WIRE_RESULT_NOT_READY;
  }
  if (!cmd || !memchr(cmd->url, 0, sizeof(cmd->url)) || !valid_download_url(cmd->url))
  {
    return PILLOW_WIRE_RESULT_INVALID_PARAMETER;
  }
  portENTER_CRITICAL(&s_lock);
  bool duplicate = s_status.busy && !strcmp(active_sha, cmd->sha); /* 当前任务重复投递。 */
  bool busy = s_status.busy || s_pending || ota_report_pending();  /* 未确认前禁止覆盖。 */
  if (!busy)
  {
    memcpy(active_sha, cmd->sha, sizeof(active_sha));
    s_status = (pillow_ota_status_t){ .busy = true, .phase = "queued", .total = -1 };
  }
  portEXIT_CRITICAL(&s_lock);
  if (busy)
  {
    if (duplicate)
    {
      return PILLOW_WIRE_RESULT_OK;
    }
    return PILLOW_WIRE_RESULT_BUSY;
  }
  if (ota_report_begin(cmd->sha))
  {
    if (xQueueSend(s_queue, cmd, 0) == pdTRUE)
    {
      return PILLOW_WIRE_RESULT_OK;
    }
    ota_report_phase(CLOUD_FAILED, CLOUD_INTERNAL);
  }
  portENTER_CRITICAL(&s_lock);
  active_sha[0] = 0;
  s_status.busy = false;
  portEXIT_CRITICAL(&s_lock);
  return PILLOW_WIRE_RESULT_STORAGE;
}

/**
 * @brief 打开HTTP文件并要求200响应及已知长度，不跟随重定向。
 * @param[in] url 文件地址。
 * @param[out] http HTTP句柄，调用方负责清理。
 * @param[out] len 文件长度。
 * @param[out] hdr 下载期间有效的响应头状态。
 * @return 请求结果。
 */
static esp_err_t get_bin(const char *url, esp_http_client_handle_t *http, int *len, headers_t *hdr)
{
  esp_http_client_config_t config = { .url = url,
    .timeout_ms = 10000,
    .method = HTTP_METHOD_GET,
    .event_handler = header_event,
    .user_data = hdr,
    .disable_auto_redirect = true,
    .transport_type = HTTP_TRANSPORT_OVER_TCP }; /* 本地HTTP配置。 */
  *http = esp_http_client_init(&config);
  if (!*http)
  {
    return ESP_ERR_NO_MEM;
  }
  esp_http_client_set_header(*http, "Accept-Encoding", "identity");
  esp_http_client_set_header(*http, "Accept", "application/octet-stream");
  esp_err_t err = esp_http_client_open(*http, 0); /* 打开GET请求。 */
  if (err != ESP_OK)
  {
    return err;
  }
  int64_t size = esp_http_client_fetch_headers(*http); /* 服务端Content-Length。 */
  int status = esp_http_client_get_status_code(*http); /* 固件响应码。 */
  ota_report_progress(status, 0, 0);
  failure = CLOUD_TRANSFER;
  if (status != HttpStatus_Ok || !hdr->binary || hdr->invalid)
  {
    return ESP_ERR_INVALID_RESPONSE;
  }
  failure = CLOUD_LENGTH;
  if (size <= 0 || size > INT32_MAX || esp_http_client_is_chunked_response(*http))
  {
    return ESP_ERR_INVALID_RESPONSE;
  }
  *len = (int)size;
  return ESP_OK;
}

/**
 * @brief 边下载边计算SHA256，匹配后才结束OTA并切换启动分区。
 * @param[in] request 工作任务持有的 MQTT 固件地址及摘要。
 * @return ESP_OK表示已提交启动分区；其他结果不得重启。
 */
static esp_err_t download(const pillow_ota_command_t *request)
{
  unsigned char digest[32];                            /* 下载流的实际摘要。 */
  unsigned char buffer[2048];                          /* 下载、写入及摘要共用的数据块。 */
  headers_t headers = { 0 };                           /* HTTP 回调状态持续到会话清理。 */
  esp_http_client_handle_t client = NULL;              /* BIN下载会话。 */
  esp_ota_handle_t ota = 0;                            /* OTA写入句柄。 */
  bool active = false;                                 /* 是否需要在失败时调用esp_ota_abort。 */
  psa_hash_operation_t hash = PSA_HASH_OPERATION_INIT; /* 流式摘要上下文。 */
  int total = 0;                                       /* 服务端声明长度。 */
  int received = 0;                                    /* 已校验并写入的字节数。 */
  size_t digest_length = 0;                            /* 摘要输出长度。 */
  phase("shutdown", ESP_OK);
  esp_err_t err = shutdown_wait(); /* 仅由Core1原所有者关断执行器。 */
  if (err != ESP_OK)
  {
    return err;
  }
  if (!network_ready())
  {
    failure = CLOUD_WIFI;
    return ESP_ERR_INVALID_STATE;
  }
  phase("checksum", ESP_OK);
  const esp_partition_t *target = esp_ota_get_next_update_partition(NULL); /* 非运行槽。 */
  const esp_partition_t *running = esp_ota_get_running_partition();        /* 当前运行槽。 */
  if (!target || !running || target->address == running->address)
  {
    failure = CLOUD_SPACE;
    return ESP_ERR_NOT_FOUND;
  }
  if (!ota_report_phase(CLOUD_DOWNLOADING, CLOUD_OK))
  {
    return ESP_FAIL;
  }
  failure = CLOUD_CONNECT;
  err = get_bin(request->url, &client, &total, &headers);
  if (err == ESP_OK && total > target->size)
  {
    failure = CLOUD_SPACE;
    err = ESP_ERR_INVALID_SIZE;
  }
  if (err == ESP_OK &&
    (psa_crypto_init() != PSA_SUCCESS || psa_hash_setup(&hash, PSA_ALG_SHA_256) != PSA_SUCCESS))
  {
    err = ESP_FAIL;
  }
  if (err == ESP_OK)
  {
    failure = CLOUD_WRITE;
    err = esp_ota_begin(target, total, &ota);
    active = err == ESP_OK;
  }
  int64_t deadline =
    esp_timer_get_time() + (int64_t)CONFIG_PILLOW_OTA_TIMEOUT_SECONDS * 1000000; /* 下载期限。 */
  phase("downloading", err);
  while (err == ESP_OK && received < total)
  {
    failure = CLOUD_TRANSFER;
    if (esp_timer_get_time() >= deadline)
    {
      err = ESP_ERR_TIMEOUT;
      break;
    }
    int remaining = total - received; /* 剩余文件长度。 */
    int count = esp_http_client_read(client, (char *)buffer,
      remaining < sizeof(buffer) ? remaining : sizeof(buffer)); /* 本次网络字节数。 */
    if (count <= 0)
    {
      failure = count == 0 ? CLOUD_LENGTH : CLOUD_TRANSFER;
      err = ESP_ERR_INVALID_SIZE;
      break;
    }
    if (psa_hash_update(&hash, buffer, count) != PSA_SUCCESS)
    {
      err = ESP_FAIL;
      break;
    }
    err = esp_ota_write(ota, buffer, count);
    if (err != ESP_OK)
    {
      failure = CLOUD_WRITE;
      break;
    }
    received += count;
    ota_report_progress(HttpStatus_Ok, total, received);
    portENTER_CRITICAL(&s_lock);
    s_status.downloaded = received;
    s_status.total = total;
    portEXIT_CRITICAL(&s_lock);
    vTaskDelay(1);
  }
  if (err == ESP_OK)
  {
    failure = CLOUD_LENGTH;
    if (!ota_report_phase(CLOUD_VERIFYING, CLOUD_OK))
    {
      failure = CLOUD_INTERNAL;
      err = ESP_FAIL;
    }
  }
  if (err == ESP_OK && (received != total || !esp_http_client_is_complete_data_received(client)))
  {
    err = ESP_ERR_INVALID_SIZE;
  }
  if (err == ESP_OK &&
    (psa_hash_finish(&hash, digest, sizeof(digest), &digest_length) != PSA_SUCCESS ||
      digest_length != sizeof(digest)))
  {
    err = ESP_FAIL;
  }
  if (err == ESP_OK && memcmp(digest, request->digest, sizeof(digest)))
  {
    ESP_LOGE("ota", "SHA256 mismatch: abort OTA; keep boot partition; no reboot");
    failure = CLOUD_HASH;
    err = ESP_ERR_INVALID_CRC;
  }
  (void)psa_hash_abort(&hash);
  if (client)
  {
    esp_http_client_cleanup(client);
  }
  if (err != ESP_OK)
  {
    if (active)
    {
      (void)esp_ota_abort(ota);
    }
    return err;
  }
  phase("image_verifying", ESP_OK);
  failure = CLOUD_IMAGE;
  err = esp_ota_end(ota); /* 校验镜像并释放句柄；失败后不能再abort该句柄。 */
  if (err != ESP_OK)
  {
    return err;
  }
  esp_app_desc_t image;                                      /* 目标镜像版本及项目描述。 */
  const esp_app_desc_t *current = esp_app_get_description(); /* 当前固件描述。 */
  failure = CLOUD_VERSION;
  err = esp_ota_get_partition_description(target, &image);
  if (err != ESP_OK ||
    memcmp(image.project_name, current->project_name, sizeof(image.project_name)))
  {
    return ESP_ERR_INVALID_VERSION;
  }
  if (!memcmp(image.version, current->version, sizeof(image.version)))
  {
    ESP_LOGI("ota", "Same version verified; keep current boot slot and do not reboot");
    return ESP_ERR_INVALID_VERSION;
  }
  failure = CLOUD_INTERNAL;
  if (!memchr(image.version, 0, sizeof(image.version)) || !image.version[0] ||
    !ota_report_phase(CLOUD_INSTALLING, CLOUD_OK) ||
    !ota_report_candidate(target->address, image.version, image.app_elf_sha256))
  {
    return ESP_FAIL;
  }
  failure = CLOUD_BOOT;
  phase("committing", ESP_OK);
  return esp_ota_set_boot_partition(target);
}

/**
 * @brief 验证软件任务持续运行；不用于判定物理硬件合格。
 * @return 首次启动软件验收结果。
 */
static esp_err_t verify_boot(void)
{
  static const pillow_task_id_t required[] = { PILLOW_TASK_ACTUATOR, PILLOW_TASK_CONTROL,
    PILLOW_TASK_PROTOCOL, PILLOW_TASK_PRESSURE, PILLOW_TASK_ADC }; /* 需要检查的软件任务集合。 */
  uint32_t before[sizeof(required) / sizeof(required[0])] = {
    0
  }; /* 观察期开始时的任务心跳计数。 */
  for (unsigned i = 0; i < sizeof(required) / sizeof(required[0]); ++i)
  {
    pillow_task_info_t info; /* 任务注册信息快照。 */
    if (!task_manager_get_info(required[i], &info) || !info.handle)
    {
      return ESP_ERR_INVALID_STATE;
    }
    before[i] = info.iterations;
  }
  vTaskDelay(pdMS_TO_TICKS(10000));
  if (boot_fill_maintenance_status() != ESP_OK)
  {
    return ESP_ERR_INVALID_STATE;
  }
  for (unsigned i = 0; i < sizeof(required) / sizeof(required[0]); ++i)
  {
    pillow_task_info_t info; /* 任务运行进度快照。 */
    if (!task_manager_get_info(required[i], &info) || info.iterations == before[i] ||
      info.observed_core != info.spec.core)
    {
      return ESP_ERR_INVALID_STATE;
    }
  }
  return esp_ota_mark_app_valid_cancel_rollback();
}

/**
 * @brief 执行首次启动自检并串行处理升级请求。
 * @param[in] arg 未使用。
 * @return 任务不返回。
 */
static void ota_process(void *arg)
{
  (void)arg;
  bool cloud_boot = s_pending && ota_report_pending(); /* 是否有待验收云端任务。 */
  bool matched = ota_report_restore(s_pending);        /* 校验镜像并恢复断电记录。 */
  if (s_pending)
  {
    phase("boot_verifying", ESP_OK);
    esp_err_t err = matched ?
      verify_boot() :
      ESP_ERR_INVALID_VERSION; /* 仅验证软件运行状态，不代表硬件验证通过。 */
    if (err != ESP_OK)
    {
      phase("rollback", err);
      (void)esp_ota_mark_app_invalid_rollback_and_reboot();
      esp_restart();
    }
    if (cloud_boot && ota_report_pending())
    {
      ota_report_phase(CLOUD_SUCCESS, CLOUD_OK);
    }
    boot_fill_release_maintenance();
    portENTER_CRITICAL(&s_lock);
    s_pending = false;
    portEXIT_CRITICAL(&s_lock);
    phase("boot_valid", ESP_OK);
  }
  for (;;)
  {
    pillow_ota_command_t request; /* 由工作任务独占处理的请求副本。 */
    task_manager_heartbeat(PILLOW_TASK_OTA);
    if (xQueueReceive(s_queue, &request, pdMS_TO_TICKS(1000)) != pdTRUE)
    {
      continue;
    }
    failure = CLOUD_INTERNAL;
    esp_err_t err = download(&request); /* 网络操作期间不持有状态临界区锁。 */
    if (err == ESP_OK)
    {
      phase("rebooting", ESP_OK);
      ota_report_phase(CLOUD_REBOOTING, CLOUD_OK);
      ota_report_wait();
      esp_restart();
    }
    phase("failed", err);
    if (!network_ready() &&
      (failure == CLOUD_TRANSFER || failure == CLOUD_CONNECT || failure == CLOUD_LENGTH))
    {
      failure = CLOUD_WIFI;
    }
    ota_report_phase(CLOUD_FAILED, failure);
    if (boot_fill_maintenance_status() == ESP_OK)
    {
      boot_fill_release_maintenance();
    }
    portENTER_CRITICAL(&s_lock);
    active_sha[0] = 0;
    s_status.busy = false;
    portEXIT_CRITICAL(&s_lock);
  }
}

/**
 * @brief 在释放统一启动屏障前初始化 OTA 服务。
 * @return 初始化结果。
 */
esp_err_t pillow_ota_service_init(void)
{
  if (s_queue)
  {
    return ESP_ERR_INVALID_STATE;
  }
  s_pending = pending();
#if PILLOW_CLOUD_OTA_ENABLED
  if (ota_report_init() != ESP_OK)
  {
    ESP_LOGE("ota", "Cloud OTA unavailable: storage or task initialization failed");
    if (s_pending)
    {
      return ESP_ERR_INVALID_STATE;
    }
  }
#endif
  bool maintenance = s_pending; /* 普通模式仅在新固件待验证时请求维护。 */
  if (maintenance)
  {
    boot_fill_request_maintenance();
  }
  s_queue = xQueueCreate(1, sizeof(pillow_ota_command_t));
  if (!s_queue)
  {
    return ESP_ERR_NO_MEM;
  }
  esp_err_t err = task_manager_create(
    PILLOW_TASK_OTA, ota_process, NULL); /* 通过任务管理器注册 Core0 OTA 工作任务。 */
  if (err != ESP_OK)
  {
    vQueueDelete(s_queue);
    s_queue = NULL;
  }
  return err;
}
