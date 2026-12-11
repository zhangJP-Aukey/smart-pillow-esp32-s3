/**
 * @file drv_rgb.h
 * @brief 单颗 RGB 状态灯接口。
 * @author zhang
 * @date 2026-12-11
 */
#pragma once

/* 本驱动统一维护的硬件映射与参数；保留原有参数名及验证状态。 */
#include "board_init.h"
#include <stdbool.h>
#include "esp_err.h"

#define BOARD_RGB_DATA_GPIO 4
#define BOARD_RGB_VALIDATION BOARD_SCHEMATIC
/* 20 MHz 分辨率：每 tick 50 ns，单 bit 25 ticks。 */
#define BOARD_RGB_RESOLUTION_HZ 20000000
#define BOARD_RGB_T0H_TICKS 5
#define BOARD_RGB_T0L_TICKS 20
#define BOARD_RGB_T1H_TICKS 17
#define BOARD_RGB_T1L_TICKS 8
/* 两段各50us，合计100us，大于规格书80us复位要求。 */
#define BOARD_RGB_RESET_HALF_TICKS 1000
#define BOARD_RGB_BRIGHTNESS 32

#define DRV_RGB_DATA_GPIO BOARD_RGB_DATA_GPIO
/**
 * @brief 初始化并发送灭灯帧。
 * @return ESP_OK成功，其他为资源或发送错误。
 * @note 仅由ui_owner调用。
 */
esp_err_t drv_rgb_init(void);
/**
 * @brief 更新 Wi-Fi 关联状态。
 * @param[in] connected 已关联AP为true。
 * @return 无。
 * @note 可由通信任务调用，不执行RMT发送。
 */
void drv_rgb_set_wifi_connected(bool connected);
/**
 * @brief 读取连接及故障状态并刷新灯色。
 * @return 无。
 * @note 仅由Core1 ui_owner调用；红大于绿大于蓝，否则灭。
 */
void drv_rgb_poll(void);
