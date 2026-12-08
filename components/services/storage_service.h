/**
 * @file storage_service.h
 * @brief 存储 服务接口声明。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#pragma once
#include <stddef.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "pillow_types.h"

typedef struct
{
  uint32_t queued;          /* queued：已入队。 */
  uint32_t dropped;         /* dropped：丢弃数量。 */
  uint32_t write_failures;  /* write_failures：写入 failures。 */
  uint32_t persisted;       /* persisted：persisted。 */
  esp_err_t backend_status; /* backend_status：后端 状态。 */
} pillow_storage_stats_t;

/* ESP_OK initializes the RAM queue only; inspect backend_status separately. */
/**
 * @brief 创建日志队列及入队互斥锁，记录存储后端初始化结果，后端不可用时仍保留队列设施。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t storage_service_init(void);
/**
 * @brief 登记存储工作任务句柄，供日志成功入队后发送处理通知。
 * @param[in] task 任务。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void storage_service_bind_task(TaskHandle_t task);
/**
 * @brief 补齐日志时间戳和序号，非阻塞入队并通知存储任务，记录争锁或队列满导致的丢弃。
 * @param[in] record 记录。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t storage_service_enqueue_log(const pillow_log_record_t *record);
/**
 * @brief 在后端可用时按批次写入日志，成功后移出队列；写入失败时保留记录并更新故障统计。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void storage_service_process_pending(void);
/**
 * @brief 复制存储写入及丢弃统计，并查询当前日志队列中的待处理记录数。
 * @param[in,out] stats 统计。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void storage_service_get_stats(pillow_storage_stats_t *stats);
/* Persistent history APIs remain unsupported until a Flash backend exists. */
/**
 * @brief 校验读取缓冲区并将记录数清零；当前持久化读取后端未实现，返回不支持。
 * @param[in] first_sequence 首个 序号。
 * @param[in,out] records records。
 * @param[in] capacity 容量。
 * @param[in,out] count 数量。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t storage_service_read_logs(
  uint32_t first_sequence, pillow_log_record_t *records, size_t capacity, size_t *count);
/**
 * @brief 保留持久化日志清除入口；当前为未实现的占位接口，返回 ESP_ERR_NOT_SUPPORTED，不操作硬件。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t storage_service_clear_logs(void);
/**
 * @brief 校验配置缓冲区和长度；当前配置加载后端未实现，返回不支持。
 * @param[in,out] config 配置。
 * @param[in] size 大小。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t storage_service_load_config(void *config, size_t size);
/**
 * @brief 校验配置数据和长度；当前配置持久化后端未实现，返回不支持。
 * @param[in] config 配置。
 * @param[in] size 大小。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t storage_service_save_config(const void *config, size_t size);
