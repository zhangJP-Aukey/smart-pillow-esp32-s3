/**
 * @file ota_service.h
 * @brief HTTP 应用固件升级及首次启动软件验证。
 * @author zhang
 * @date 2026-12-14
 */
#pragma once
#include "esp_err.h"
#include "protocol_parser.h"
#ifndef PILLOW_CLOUD_OTA_ENABLED
#define PILLOW_CLOUD_OTA_ENABLED 1 /* 本版 MQTT 触发的 HTTP OTA，置 0 关闭。 */
#endif
/**
 * @brief 接受云端升级请求。
 * @param[in] cmd 完整固件地址与摘要。
 * @return MQTT 业务结果码。
 */
uint8_t pillow_ota_request_cloud(const pillow_ota_command_t *cmd);
/**
 * @brief 判断配网是否需等待升级完成。
 * @return 正在下载或启动验收时为真。
 */
bool pillow_ota_is_busy(void);
#include <stdbool.h>
#include <stdint.h>

typedef struct
{
  bool busy;         /* 升级请求已入队或正在执行。 */
  const char *phase; /* 静态阶段名称，不包含凭据。 */
  esp_err_t error;   /* 最近一次操作结果。 */
  int downloaded;    /* 已写入非运行槽位的字节数。 */
  int total;         /* HTTP 固件总长度，未知时为 -1。 */
} pillow_ota_status_t;

/**
 * @brief 在释放启动屏障前创建 Core0 OTA 工作任务。
 * @return ESP_OK 表示成功，其他值为初始化错误。
 */
esp_err_t pillow_ota_service_init(void);
/**
 * @brief 复制一致的升级进度快照。
 * @param[out] status 输出快照。
 * @return 无。
 */
void pillow_ota_get_status(pillow_ota_status_t *status);
/**
 * @brief 待验证固件启动失败时重启，使引导程序执行回滚。
 * @return 普通基线固件直接返回；待验证固件触发重启，不返回。
 */
void pillow_ota_startup_failed(void);
