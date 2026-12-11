/**
 * @file pressure_data.h
 * @brief 压力 数据接口声明。
 * @author zhang
 * @date 2026-12-08
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

/* 当前硬件和通信协议统一使用八路压力，通道数仅在此定义。 */
#define PILLOW_PRESSURE_COUNT 8
/* 兼容协议和目标调压使用的名称，避免各模块重复定义数值。 */
#define PILLOW_PRESSURE_CHANNEL_COUNT PILLOW_PRESSURE_COUNT

/* 1：ZV+GV02开、GV01和VENT关、泵开；0：ZV+VENT开、GV01/GV02关、泵关。 */
#ifndef PILLOW_ENABLE_ACTIVE_DEFLATE
#define PILLOW_ENABLE_ACTIVE_DEFLATE 1 // 1: 抽气放气， 0：自然放气
#endif
#if PILLOW_ENABLE_ACTIVE_DEFLATE != 0 && PILLOW_ENABLE_ACTIVE_DEFLATE != 1
#error "PILLOW_ENABLE_ACTIVE_DEFLATE must be 0 (vent) or 1 (extract)"
#endif

typedef enum
{
  PRESSURE_OK,
  PRESSURE_NOT_READY,
  PRESSURE_IO_ERROR,
  PRESSURE_ID_ERROR,
  PRESSURE_MODE_ERROR,
  PRESSURE_RANGE_ERROR,
  PRESSURE_SATURATED,
  PRESSURE_STALE
} pressure_error_t;

typedef struct
{
  uint32_t raw_u24;        /* raw_u24：原始值 u24。 */
  int32_t raw_s24;         /* raw_s24：原始值 s24。 */
  int16_t raw_temperature; /* No unverified temperature coefficients applied. */
  int32_t unfiltered_pa, pressure_pa, zero_offset_pa; /* unfiltered_pa：未滤波 帕；pressure_pa：压力
                                                         帕；zero_offset_pa：零点 偏移 帕。 */
  int64_t acquired_us; /* Host read-start time; ASIC conversion time is not exposed. */
  uint32_t sequence;   /* sequence：序号。 */
  uint8_t logical_channel, mux_channel, chip_id,
    mode_register; /* logical_channel：逻辑 通道；mux_channel：mux 通道；chip_id：芯片
                      标识；mode_register：模式 注册。 */
  bool valid, zero_calibrated, unchanged_warning; /* valid：有效标志；zero_calibrated：零点
                                                     已校准；unchanged_warning：unchanged 警告。 */
  pressure_error_t error;                         /* error：错误。 */
  esp_err_t io_error;                             /* io_error：io 错误。 */
} pillow_pressure_sample_t;

typedef struct
{
  pillow_pressure_sample_t channel[PILLOW_PRESSURE_COUNT]; /* channel：通道。 */
  uint32_t sequence;                                       /* sequence：序号。 */
  int64_t published_us;                                    /* published_us：已发布快照 微秒。 */
  uint8_t valid_mask;                                      /* valid_mask：有效标志 位掩码。 */
} pillow_pressure_frame_t;

typedef struct
{
  uint8_t pending_mask, completed_mask,
    failed_mask; /* pending_mask：待处理 位掩码；completed_mask：completed
                    位掩码；failed_mask：失败标志 位掩码。 */
} pillow_zero_status_t;
