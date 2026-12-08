/**
 * @file event_manager.h
 * @brief 事件 管理器接口声明。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"

#define PILLOW_START_READY BIT0
#define PILLOW_FAULT_LATCHED BIT1

/* Framework transport events are distinct from pillow_types.h business events. */
typedef enum
{
  PILLOW_EVENT_FRAMEWORK_PING = 1
} pillow_system_event_kind_t;

typedef struct
{
  pillow_system_event_kind_t kind; /* kind：种类。 */
  uint32_t sequence;               /* sequence：序号。 */
  int source_core;                 /* source_core：source 核。 */
} pillow_system_event_t;

/**
 * @brief 创建系统事件队列和启动事件组，供跨任务通信及统一启动同步使用。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t event_manager_init(void);
/**
 * @brief 阻塞等待启动屏障释放，保证任务在系统初始化完成后才进入工作循环。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void event_manager_wait_start(void);
/**
 * @brief 设置启动事件位，唤醒所有等待系统初始化完成的任务。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void event_manager_release_start(void);
/**
 * @brief 非阻塞向系统事件队列投递事件，队列满时累计丢弃计数并返回错误。
 * @param[in] event 事件。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t event_manager_post(const pillow_system_event_t *event);
/**
 * @brief 按指定等待时间从系统事件队列取出一个事件，返回是否成功收到。
 * @param[in,out] event 事件。
 * @param[in] wait 等待。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool event_manager_receive(pillow_system_event_t *event, TickType_t wait);
/**
 * @brief 设置系统事件组的故障标志，向依赖该事件组的任务发布故障状态。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void event_manager_set_fault(void);
/**
 * @brief 读取事件投递失败累计值，供诊断观察系统事件队列拥塞情况。
 * @return 返回 uint32_t 类型的计算或查询结果，具体取值见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
uint32_t event_manager_dropped(void);
