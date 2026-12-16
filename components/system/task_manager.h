/**
 * @file task_manager.h
 * @brief 任务 管理器接口声明。
 * @author zhang
 * @date 2026-12-08
 */
#pragma once
#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define CORE_COMM 0
#define CORE_CONTROL 1

typedef enum
{
  PILLOW_TASK_SAFETY,
  PILLOW_TASK_ACTUATOR,
  PILLOW_TASK_ADC,
  PILLOW_TASK_PRESSURE,
  PILLOW_TASK_CONTROL,
  PILLOW_TASK_IMU,
  PILLOW_TASK_UI,
  PILLOW_TASK_AI,
  PILLOW_TASK_PROTOCOL,
  PILLOW_TASK_NETWORK,
  PILLOW_TASK_STORAGE,
  PILLOW_TASK_OTA,
  PILLOW_TASK_DIAGNOSTICS,
  PILLOW_TASK_BLE,
  PILLOW_TASK_HOST_UART,
  PILLOW_TASK_OTA_REPORT, /* HTTP 升级结果上报。 */
  PILLOW_TASK_COUNT
} pillow_task_id_t;

typedef struct
{
  const char *name;                /* name：名称。 */
  int core;                        /* core：核。 */
  UBaseType_t priority;            /* priority：优先级。 */
  uint32_t stack_bytes, period_ms; /* stack_bytes：stack 字节；period_ms：周期 毫秒。 */
} pillow_task_spec_t;

typedef struct
{
  pillow_task_spec_t spec;   /* spec：规格。 */
  esp_err_t creation_result; /* creation_result：creation 结果。 */
  int observed_core;         /* observed_core：observed 核。 */
  uint32_t iterations;       /* iterations：iterations。 */
  TaskHandle_t handle;       /* handle：句柄。 */
} pillow_task_info_t;

/**
 * @brief 创建任务注册互斥锁，复制静态任务规格并初始化实际核心和创建结果记录。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t task_manager_init(void);
/**
 * @brief 校验并独占任务注册项，按规格创建绑核任务，记录任务句柄和创建结果。
 * @param[in] id 标识。
 * @param[in] function 任务函数。
 * @param[in,out] arg 参数。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t task_manager_create(pillow_task_id_t id, TaskFunction_t function, void *arg);
/**
 * @brief 释放统一启动屏障，使已创建的框架任务开始执行各自工作函数。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void task_manager_release(void);
/**
 * @brief 删除任务注册表中已创建的任务并清空句柄，清理启动失败后的任务资源。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void task_manager_abort_startup(void);
/**
 * @brief 累计指定任务的迭代次数并记录实际运行核心，供任务存活诊断使用。
 * @param[in] id 标识。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void task_manager_heartbeat(pillow_task_id_t id);
/**
 * @brief 读取指定任务句柄，任务已创建时发送计数通知以唤醒处理。
 * @param[in] id 标识。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void task_manager_notify(pillow_task_id_t id);
/**
 * @brief 检查任务编号及输出指针，在临界区内复制任务规格、句柄、创建及运行统计。
 * @param[in] id 标识。
 * @param[out] out 输出。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool task_manager_get_info(pillow_task_id_t id, pillow_task_info_t *out);
/**
 * @brief 校验任务编号并返回静态任务规格，包括绑核、优先级、栈大小和调度周期。
 * @param[in] id 标识。
 * @return 返回 pillow_task_spec_t 类型的计算或查询结果，具体取值见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
const pillow_task_spec_t *task_manager_get_spec(pillow_task_id_t id);
