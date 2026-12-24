/**
 * @file drv_valve.h
 * @brief 阀接口声明。
 * @author zhang
 * @date 2026-12-08
 */
#pragma once

/* Matrix Airbag Pillow V0.0.4 schematic. Edit physical pins here. */
#define DRV_VALVE_ZV01_GPIO 10
#define DRV_VALVE_ZV02_GPIO 12
#define DRV_VALVE_ZV03_GPIO 9
#define DRV_VALVE_ZV04_GPIO 13
#define DRV_VALVE_ZV05_GPIO 14
#define DRV_VALVE_ZV06_GPIO 21
#define DRV_VALVE_ZV07_GPIO 15
#define DRV_VALVE_ZV08_GPIO 16
#define DRV_VALVE_VENT_GPIO 17
#define DRV_VALVE_GV01_GPIO 8
#define DRV_VALVE_GV02_GPIO 18

#include "esp_err.h"
#include <stdbool.h>
#include <stdint.h>

/* User-confirmed electrical command polarity: HI opens, LOW closes. */
#define DRV_VALVE_OPEN_LEVEL 1
#define DRV_VALVE_CLOSED_LEVEL 0
#define DRV_VALVE_CHANNEL_COUNT 8
#define DRV_VALVE_GV01_MASK (1U << 8)
#define DRV_VALVE_GV02_MASK (1U << 9)
#define DRV_VALVE_VENT_MASK (1U << 10)

typedef enum
{
  DRV_VALVE_ROUTE_INFLATE,
  DRV_VALVE_ROUTE_EXTRACT,
  DRV_VALVE_ROUTE_VENT,
} drv_valve_route_t;

/**
 * @brief 先关闭全部阀，再按板级配置打开目标气路所需的阀。
 * @param[in] channel 逻辑通道0..7。
 * @param[in] route 充气、抽气放气或自然放气路由。
 * @return ESP_OK成功，其他值为参数或输出错误。
 * @note 只由Core1所有者调用，换路前必须停泵。
 */
esp_err_t drv_valve_select_route(uint8_t channel, drv_valve_route_t route);
/**
 * @brief 保持测压支路不变，启泵前打开充气 B 阀。
 * @param[in] channel 已接通的气囊编号，从零开始。
 * @return ESP_OK 表示命令写入成功，其他值表示禁止启泵。
 * @note 仅限共享主路的阀所有者调用。
 */
esp_err_t drv_valve_enable_fill_b(uint8_t channel);

/**
 * @brief 保持当前气囊支路，单独开关充气或泄气公共阀。
 * @param[in] channel 当前选通的零基气囊编号。
 * @param[in] route 充气或自然泄气方向。
 * @param[in] open 是否打开指定公共阀。
 * @return 命令写入成功返回 ESP_OK，否则返回错误码。
 * @note 仅由执行器所有者停泵后调用，拒绝交叉导通。
 */
esp_err_t drv_valve_set_common(uint8_t channel, drv_valve_route_t route, bool open);

typedef struct
{
  bool initialized, inhibited,
    faulted;               /* initialized：初始化标志；inhibited：禁能标志；faulted：故障标志。 */
  uint16_t commanded_mask; /* 开阀命令位图，按驱动阀表索引置位。 */
  uint64_t commanded_gpio_mask; /* 同一开阀命令按实际 GPIO 编号置位。 */
  esp_err_t last_error;         /* last_error：上次 错误。 */
} drv_valve_status_t;

/* Mutating APIs belong to the Core1 actuator owner; get_status is read-only.
 * A bitmap is a software command, never physical valve feedback.
 * Route changes require the caller to stop the pump first. */
/**
 * @brief 初始化真实阀后端并建立全关命令状态，硬件资格不足时保持禁能。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_valve_init(void);

/**
 * @brief 先关闭全部阀，复核功率资格后仅打开 GV01 与指定分区阀，失败时回退全关。
 * @param[in] channel 通道。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_valve_select_inflate(uint8_t channel);
/**
 * @brief 检查阀资源所有者及禁能状态，尝试关闭全部阀并记录输出命令结果。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_valve_all_off(void);
/**
 * @brief 在临界区内复制阀驱动已发布的初始化、禁能、故障及命令位图状态。
 * @param[out] out 输出。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_valve_get_status(drv_valve_status_t *out);
