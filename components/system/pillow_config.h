/**
 * @file pillow_config.h
 * @brief 配置接口声明。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#pragma once

/* 固定执行上电八路顺序充气。传感器/泵阀走 GPIO4/5 I2C；按键仅控制LED。 */
#define PILLOW_PRESSURE_CHANNEL_COUNT 8
#define PILLOW_BOOT_FILL_TARGET_PA 3000 // 2000
/* Temporary dynamic-pressure compensation; static target stays unchanged. */
#define PILLOW_BOOT_FILL_OFFSET_PA 1500
#define PILLOW_BOOT_FILL_STOP_PA (PILLOW_BOOT_FILL_TARGET_PA + PILLOW_BOOT_FILL_OFFSET_PA)
/* Collect newly triggered samples after this pump-OFF delay for tuning. */
#define PILLOW_BOOT_FILL_POST_STOP_MS 1000
#define PILLOW_BOOT_FILL_TIMEOUT_MS 60000
#define PILLOW_BOOT_FILL_STARTUP_TIMEOUT_MS 5000
#define PILLOW_BOOT_FILL_DATA_MAX_AGE_MS 1000
#define PILLOW_BOOT_FILL_SETTLE_MS 300 // 100

/* PC targets remain static pressures; inflation shares the startup compensation. */
#define PILLOW_TARGET_INFLATE_OFFSET_PA PILLOW_BOOT_FILL_OFFSET_PA
/* S3统一放气开关：1为ZV+GV02并启泵，0为ZV+VENT且停泵，HI开阀。 */
#include "pressure_mode.h"
#define PILLOW_TARGET_MIN_PA 1000
#define PILLOW_TARGET_MAX_PA 10000
#define PILLOW_TARGET_TOLERANCE_PA 100
#define PILLOW_TARGET_TIMEOUT_MS 120000 /* 每路调节总时限，含停机复测。 */
#define PILLOW_TARGET_SETTLE_MS 1000
#define PILLOW_TARGET_FINE_PULSE_MS 100
#define PILLOW_TARGET_COARSE_PULSE_MS 1000
#define PILLOW_TARGET_FINE_RANGE_PA 1000
