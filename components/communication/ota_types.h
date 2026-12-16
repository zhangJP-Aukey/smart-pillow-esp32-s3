/**
 * @file ota_types.h
 * @brief 云端升级协议状态及恢复记录
 * @author zhang
 * @date 2026-12-16
 */
#pragma once
#include "ota_service.h"

typedef enum
{
  CLOUD_IDLE,
  CLOUD_ACCEPTED,
  CLOUD_DOWNLOADING,
  CLOUD_VERIFYING,
  CLOUD_INSTALLING,
  CLOUD_REBOOTING,
  CLOUD_SELF_TEST,
  CLOUD_SUCCESS,
  CLOUD_FAILED,
  CLOUD_ROLLBACK
} cloud_phase_t;

typedef enum
{
  CLOUD_OK,
  CLOUD_PARAMETER,
  CLOUD_WIFI,
  CLOUD_CONNECT,
  CLOUD_TRANSFER,
  CLOUD_LENGTH,
  CLOUD_HASH,
  CLOUD_SPACE,
  CLOUD_WRITE,
  CLOUD_IMAGE,
  CLOUD_VERSION,
  CLOUD_BOOT,
  CLOUD_TEST,
  CLOUD_REVERTED,
  CLOUD_BUSY,
  CLOUD_INTERRUPTED,
  CLOUD_INTERNAL
} cloud_error_t;

typedef struct
{
  uint32_t seq;     /* 设备级报告序号。 */
  uint32_t total;   /* 总字节。 */
  uint32_t written; /* 写入完成字节。 */
  uint16_t http;    /* 下载响应码。 */
  uint8_t state;    /* 协议阶段。 */
  uint8_t error;    /* 业务错误。 */
  char sha[65];     /* 下发摘要。 */
} cloud_snapshot_t;

typedef struct
{
  uint32_t schema;       /* 持久化格式版本。 */
  cloud_snapshot_t data; /* 最新检查点。 */
  uint32_t original;     /* 升级前分区。 */
  uint32_t target;       /* 目标分区。 */
  char previous[32];     /* 原版本。 */
  char candidate[32];    /* 新版本。 */
  uint8_t elf[32];       /* 候选应用身份。 */
  char terminal[448];    /* 未确认终态原文。 */
} cloud_record_t;
