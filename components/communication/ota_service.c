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
#if PILLOW_OTA_BOOT_TEST
#include <stdatomic.h>
static atomic_bool s_test_ble_ready; /* 跨任务锁存首次BLE广播启动成功。 */

/**
 * @brief 锁存首次BLE广播成功，回调内不执行阻塞操作。
 * @return 无。
 */
void pillow_ota_test_ble_started(void)
{
  atomic_store(&s_test_ble_ready, true);
}

/**
 * @brief 读取测试广播就绪标志。
 * @return true表示曾成功启动广播。
 */
bool pillow_ota_test_ble_ready(void)
{
  return atomic_load(&s_test_ble_ready);
}
#endif

typedef struct
{
  bool cloud;               /* 从 MQTT 受理。 */
  pillow_ota_command_t cmd; /* 云端命令。 */
  char base_url[256];       /* 局域网HTTP服务器根地址副本。 */
} ota_request_t;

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
 * @brief 解析一个十六进制字符。
 * @param[in] c 输入字符。
 * @return 返回 0～15；无效字符返回 -1。
 */
static int nibble(char c)
{
  if (c >= '0' && c <= '9')
  {
    return c - '0';
  }
  if (c >= 'a' && c <= 'f')
  {
    return c - 'a' + 10;
  }
  if (c >= 'A' && c <= 'F')
  {
    return c - 'A' + 10;
  }
  return -1;
}

/**
 * @brief 请求从局域网服务器下载清单及应用固件。
 * @param[in] base_url HTTP目录地址，不带结尾斜杠。
 * @return ESP_OK已入队，其他值表示参数或状态错误。
 * @note 不访问硬件，调用方负责保证服务器位于可信测试网络。
 */
esp_err_t pillow_ota_request(const char *base_url)
{
  ota_request_t request = { 0 }; /* 请求副本。 */
  if (!s_queue || !base_url || strncmp(base_url, "http://", 7) || !base_url[7] ||
    strnlen(base_url, sizeof(request.base_url)) >= sizeof(request.base_url) ||
    strpbrk(base_url, "@#?\r\n\t ") || base_url[strlen(base_url) - 1] == '/')
  {
    return ESP_ERR_INVALID_ARG;
  }
  strcpy(request.base_url, base_url);
  portENTER_CRITICAL(&s_lock);
  bool busy =
    s_status.busy || s_pending || ota_report_pending(); /* 禁止并发升级及待验证期间升级。 */
  if (!busy)
  {
    s_status = (pillow_ota_status_t){ .busy = true, .phase = "queued", .total = -1 };
  }
  portEXIT_CRITICAL(&s_lock);
  if (busy)
  {
    return ESP_ERR_INVALID_STATE;
  }
  if (xQueueSend(s_queue, &request, 0) != pdTRUE)
  {
    portENTER_CRITICAL(&s_lock);
    s_status.busy = false;
    portEXIT_CRITICAL(&s_lock);
    return ESP_ERR_NO_MEM;
  }
  return ESP_OK;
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
} download_headers_t;

/**
 * @brief 检查云端下载的响应类型和编码。
 * @param[in] event HTTP 响应事件。
 * @return 回调处理结果。
 */
static esp_err_t header_event(esp_http_client_event_t *event)
{
  if (event->event_id == HTTP_EVENT_ON_HEADER)
  {
    download_headers_t *headers = event->user_data; /* 当前请求的响应标志。 */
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
 * @brief 校验测试网白名单并独占云端升级。
 * @param[in] cmd 已解码请求。
 * @return 协议受理结果码。
 */
uint8_t pillow_ota_request_cloud(const pillow_ota_command_t *cmd)
{
  if (!PILLOW_CLOUD_OTA_ENABLED || PILLOW_OTA_BOOT_TEST || !s_queue || !ota_report_ready())
  {
    return PILLOW_WIRE_RESULT_NOT_READY;
  }
  const char *origin = CONFIG_PILLOW_OTA_HTTP_ORIGIN; /* 固件源必须精确匹配主机及端口。 */
  size_t n = strlen(origin);                          /* 来源长度。 */
  if (!cmd || n <= 7 || n >= sizeof(cmd->url) || strncmp(origin, "http://", 7) ||
    strncmp(cmd->url, origin, n) || cmd->url[n] != '/' || !cmd->url[n + 1] ||
    strpbrk(cmd->url, "@#\\ \t\r\n"))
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
  ota_request_t request = { .cloud = true, .cmd = *cmd }; /* 按值传输，队列容量一条。 */
  if (ota_report_begin(cmd->sha))
  {
    if (xQueueSend(s_queue, &request, 0) == pdTRUE)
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
 * @param[out] client HTTP句柄，调用方负责清理。
 * @param[out] length 文件长度。
 * @return 请求结果。
 */
static esp_err_t open_file(
  const char *url, esp_http_client_handle_t *client, int *length, bool cloud)
{
  download_headers_t headers = { 0 }; /* 响应头检查结果。 */
  esp_http_client_config_t config = { .url = url,
    .timeout_ms = 10000,
    .event_handler = cloud ? header_event : NULL,
    .user_data = &headers,
    .disable_auto_redirect = true,
    .transport_type = HTTP_TRANSPORT_OVER_TCP }; /* 本地HTTP配置。 */
  *client = esp_http_client_init(&config);
  if (!*client)
  {
    return ESP_ERR_NO_MEM;
  }
  if (cloud)
  {
    esp_http_client_set_header(*client, "Accept-Encoding", "identity");
    esp_http_client_set_header(*client, "Accept", "application/octet-stream");
  }
  esp_err_t err = esp_http_client_open(*client, 0); /* 打开GET请求。 */
  if (err != ESP_OK)
  {
    return err;
  }
  int64_t size = esp_http_client_fetch_headers(*client); /* 服务端Content-Length。 */
  if (cloud)
  {
    int status = esp_http_client_get_status_code(*client); /* 固件响应码。 */
    ota_report_progress(status, 0, 0);
    failure = CLOUD_TRANSFER;
    if (status != HttpStatus_Ok || !headers.binary || headers.invalid)
    {
      return ESP_ERR_INVALID_RESPONSE;
    }
    failure = CLOUD_LENGTH;
  }
  if (esp_http_client_get_status_code(*client) != HttpStatus_Ok || size <= 0 || size > INT32_MAX ||
    esp_http_client_is_chunked_response(*client))
  {
    return ESP_ERR_INVALID_RESPONSE;
  }
  *length = (int)size;
  return ESP_OK;
}

/**
 * @brief 下载并解析清单，只匹配smart_pillow_S3.bin，支持原五项清单。
 * @param[in] base_url HTTP目录。
 * @param[out] expected 预期SHA256摘要。
 * @return 解析结果，重复或缺少应用条目均失败。
 */
static esp_err_t fetch_checksum(const char *base_url, unsigned char *expected)
{
  char url[320];                          /* 清单地址。 */
  char text[2049];                        /* 有界清单缓冲区。 */
  esp_http_client_handle_t client = NULL; /* HTTP清单会话。 */
  int length = 0;                         /* 清单长度。 */
  snprintf(url, sizeof(url), "%s/SHA256SUMS_S3.txt", base_url);
  esp_err_t err = open_file(url, &client, &length, false); /* 获取清单。 */
  if (err == ESP_OK && length >= sizeof(text))
  {
    err = ESP_ERR_INVALID_SIZE;
  }
  int used = 0; /* 已读取清单字节数。 */
  while (err == ESP_OK && used < length)
  {
    int count = esp_http_client_read(client, text + used, length - used); /* 本次读取数。 */
    if (count <= 0)
    {

      err = ESP_ERR_INVALID_SIZE;
      break;
    }
    used += count;
  }
  if (client)
  {
    esp_http_client_cleanup(client);
  }
  if (err != ESP_OK)
  {
    return err;
  }
  text[used] = 0;
  if (memchr(text, 0, used))
  {
    return ESP_ERR_INVALID_RESPONSE;
  }
  unsigned matches = 0; /* 精确文件名匹配数。 */
  char *save = NULL;    /* 清单逐行解析上下文。 */
  for (char *line = strtok_r(text, "\n", &save); line; line = strtok_r(NULL, "\n", &save))
  {
    size_t size = strlen(line); /* 当前行长度。 */
    if (size && line[size - 1] == '\r')
    {
      line[--size] = 0;
    }
    if (size < 66 || (line[64] != ' ' && line[64] != '\t'))
    {
      continue;
    }
    char *name = line + 64; /* 文件名起点，跳过空白及可选二进制标记。 */
    while (*name == ' ' || *name == '\t')
    {
      ++name;
    }
    if (*name == '*')
    {
      ++name;
    }
    if (strcmp(name, "smart_pillow_S3.bin"))
    {
      continue;
    }
    ++matches;
    for (unsigned i = 0; i < 32; ++i)
    {
      int high = nibble(line[i * 2]);    /* 摘要高四位。 */
      int low = nibble(line[i * 2 + 1]); /* 摘要低四位。 */
      if (high < 0 || low < 0)
      {
        return ESP_ERR_INVALID_RESPONSE;
      }
      expected[i] = (high << 4) | low;
    }
  }
  if (matches != 1)
  {
    return ESP_ERR_INVALID_RESPONSE;
  }
  return ESP_OK;
}

/**
 * @brief 边下载边计算SHA256，匹配后才结束OTA并切换启动分区。
 * @param[in] request 工作任务持有的目录请求。
 * @return ESP_OK表示已提交启动分区；其他结果不得重启。
 */
static esp_err_t download(const ota_request_t *request)
{
  unsigned char expected[32];                          /* 清单中的预期摘要。 */
  unsigned char digest[32];                            /* 下载流的实际摘要。 */
  unsigned char buffer[2048];                          /* 下载、写入及摘要共用的数据块。 */
  char url[320];                                       /* 应用BIN地址。 */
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
  if (request->cloud)
  {
    memcpy(expected, request->cmd.digest, sizeof(expected));
  }
  else
  {
    err = fetch_checksum(request->base_url, expected);
  }
  if (err != ESP_OK)
  {
    return err;
  }
  const esp_partition_t *target = esp_ota_get_next_update_partition(NULL); /* 非运行槽。 */
  const esp_partition_t *running = esp_ota_get_running_partition();        /* 当前运行槽。 */
  if (!target || !running || target->address == running->address)
  {
    failure = CLOUD_SPACE;
    return ESP_ERR_NOT_FOUND;
  }
  if (request->cloud)
  {
    if (!ota_report_phase(CLOUD_DOWNLOADING, CLOUD_OK))
    {
      return ESP_FAIL;
    }
    failure = CLOUD_CONNECT;
    err = open_file(request->cmd.url, &client, &total, true);
  }
  else
  {
    snprintf(url, sizeof(url), "%s/smart_pillow_S3.bin", request->base_url);
    err = open_file(url, &client, &total, false);
  }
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
    if (request->cloud)
    {
      ota_report_progress(HttpStatus_Ok, total, received);
    }
    portENTER_CRITICAL(&s_lock);
    s_status.downloaded = received;
    s_status.total = total;
    portEXIT_CRITICAL(&s_lock);
    vTaskDelay(1);
  }
  if (err == ESP_OK)
  {
    failure = CLOUD_LENGTH;
    if (request->cloud && !ota_report_phase(CLOUD_VERIFYING, CLOUD_OK))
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
  if (err == ESP_OK && memcmp(digest, expected, sizeof(digest)))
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
  if (request->cloud &&
    (!memchr(image.version, 0, sizeof(image.version)) || !image.version[0] ||
      !ota_report_phase(CLOUD_INSTALLING, CLOUD_OK) ||
      !ota_report_candidate(target->address, image.version, image.app_elf_sha256)))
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
  bool verified_boot = s_pending; /* 新镜像验收启动不重复上电测试。 */
  (void)verified_boot;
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
#if PILLOW_OTA_BOOT_TEST
  if (!verified_boot)
  {
    phase("waiting_ble", ESP_OK);
    while (!pillow_ota_test_ble_ready())
    {
      vTaskDelay(pdMS_TO_TICKS(100));
    }
    phase("waiting_wifi", ESP_OK);
    for (unsigned i = 0; i < 120 && !network_ready(); ++i)
    {
      vTaskDelay(pdMS_TO_TICKS(1000));
    }
    esp_err_t err = ESP_ERR_TIMEOUT; /* Wi-Fi未取得IP时不进入下载。 */
    if (network_ready())
    {
      err = pillow_ota_request(PILLOW_OTA_SERVER_URL);
    }
    if (err != ESP_OK)
    {
      phase("failed", err);
    }
  }
#endif
  for (;;)
  {
    ota_request_t request; /* 由工作任务独占处理的请求副本。 */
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
      if (request.cloud)
      {
        ota_report_phase(CLOUD_REBOOTING, CLOUD_OK);
        ota_report_wait();
      }
      else
      {
        vTaskDelay(pdMS_TO_TICKS(200));
      }
      esp_restart();
    }
    phase("failed", err);
    if (request.cloud)
    {
      if (!network_ready() &&
        (failure == CLOUD_TRANSFER || failure == CLOUD_CONNECT || failure == CLOUD_LENGTH))
      {
        failure = CLOUD_WIFI;
      }
      ota_report_phase(CLOUD_FAILED, failure);
    }
    if (!PILLOW_OTA_BOOT_TEST && boot_fill_maintenance_status() == ESP_OK)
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
#if PILLOW_OTA_BOOT_TEST
  maintenance = true;
#endif
  if (maintenance)
  {
    boot_fill_request_maintenance();
  }
  s_queue = xQueueCreate(1, sizeof(ota_request_t));
  if (!s_queue)
  {
    return ESP_ERR_NO_MEM;
  }
  esp_err_t err = task_manager_create(PILLOW_TASK_OTA, ota_process, NULL); /* 通过任务管理器注册 Core0 OTA 工作任务。 */
  if (err != ESP_OK)
  {
    vQueueDelete(s_queue);
    s_queue = NULL;
  }
  return err;
}
