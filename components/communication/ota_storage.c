/**
 * @file ota_storage.c
 * @brief 云端升级记录及序号管理
 * @author zhang
 * @date 2026-12-16
 */
#include "ota_storage.h"
#include "nvs_flash.h"
#include <string.h>
#include "esp_log.h"

static nvs_handle_t store;     /* OTA 专用命名空间。 */
static uint32_t cursor, limit; /* 已分配序号及预留上限。 */
static char token[161];        /* 仅允许隔离测试网使用的设备凭据。 */

/**
 * @brief 加载上报凭据。
 * @return 配置的单机令牌。
 */
const char *ota_storage_token(void)
{
  return token;
}

/**
 * @brief 启动屏障前初始化存储，不自动擦除。
 * @param[out] record 恢复记录。
 * @return NVS 操作结果。
 */
esp_err_t ota_storage_init(cloud_record_t *record)
{
  esp_err_t err = nvs_flash_init(); /* 存储初始化结果。 */
  if (err != ESP_OK)
  {
    return err;
  }
  err = nvs_open("pillow_ota", NVS_READWRITE, &store);
  if (err != ESP_OK)
  {
    return err;
  }
  size_t bytes = sizeof(token); /* 令牌容量。 */
  err = nvs_get_str(store, "test_token", token, &bytes);
  if (err != ESP_OK || strpbrk(token, "\r\n "))
  {
    token[0] = 0;
    ESP_LOGW("ota", "No valid HTTP test_token provisioned");
  }
  bytes = sizeof(*record);
  err = nvs_get_blob(store, "record", record, &bytes);
  if (err != ESP_ERR_NVS_NOT_FOUND &&
    (err != ESP_OK || bytes != sizeof(*record) || record->schema != 1 ||
      record->data.state > CLOUD_ROLLBACK || record->terminal[sizeof(record->terminal) - 1] ||
      record->data.sha[64]))
  {
    return ESP_ERR_INVALID_STATE;
  }
  err = nvs_get_u32(store, "seq_limit", &limit);
  if (err == ESP_ERR_NVS_NOT_FOUND && !record->schema)
  {
    uint8_t known = 0; /* 已经分配过设备序号的标记。 */
    if (nvs_get_u8(store, "known", &known) != ESP_ERR_NVS_NOT_FOUND)
    {
      return ESP_ERR_INVALID_STATE;
    }
    return ESP_OK;
  }
  if (err != ESP_OK || limit < record->data.seq || limit == UINT32_MAX)
  {
    return ESP_ERR_INVALID_STATE;
  }
  cursor = limit;
  return ESP_OK;
}

/**
 * @brief 申请新报告序号，写入预留边界后再使用。
 * @return 非零序号，零表示需要同步或存储失败。
 */
uint32_t ota_storage_next(void)
{
  if (cursor == limit)
  {
    if (limit == UINT32_MAX)
    {
      return 0;
    }
    uint32_t high = limit > UINT32_MAX - 256 ? UINT32_MAX : limit + 256; /* 新上限。 */
    if (nvs_set_u32(store, "seq_limit", high) != ESP_OK ||
      nvs_set_u8(store, "known", 1) != ESP_OK || nvs_commit(store) != ESP_OK)
    {
      return 0;
    }
    limit = high;
  }
  return ++cursor;
}

/**
 * @brief 保存单个完整记录。
 * @param[in] record 升级快照。
 * @return 提交成功时为真。
 */
bool ota_storage_save(const cloud_record_t *record)
{
  return nvs_set_blob(store, "record", record, sizeof(*record)) == ESP_OK &&
    nvs_commit(store) == ESP_OK;
}

/**
 * @brief 清除已确认的终态。
 * @return 清除成功时为真。
 */
bool ota_storage_clear(void)
{
  esp_err_t err = nvs_erase_key(store, "record"); /* 只删除升级记录。 */
  return (err == ESP_OK || err == ESP_ERR_NVS_NOT_FOUND) && nvs_commit(store) == ESP_OK;
}
