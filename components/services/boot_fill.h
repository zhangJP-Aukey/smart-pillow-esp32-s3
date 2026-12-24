/**
 * @file boot_fill.h
 * @brief 启动 充气接口声明。
 * @author zhang
 * @date 2026-12-08
 */
#pragma once

#include "esp_err.h"
#include "pressure_data.h"
#include <stdbool.h>
#include <stdint.h>

/**
 * @brief 供算法读取八气囊分时压力、逐路时间戳和有效位。
 * @param[out] out 输出压力帧。
 * @param[in] max_age_ms 算法允许的最大龄期，必须大于零。
 * @return ESP_OK 八路均有效，ESP_ERR_NOT_FINISHED 不完整或过期，其他为错误码。
 * @note 仅复制缓存，不切阀；各路非同时测量，首次完整扫描前不能按完整帧使用。
 */
esp_err_t pillow_bag_pressures_get(pillow_pressure_frame_t *out, uint32_t max_age_ms);

/* Application pressures in Pa: skip >= target at boot/selection,
 * otherwise keep the current channel inflating until target + offset. */
#define PILLOW_BOOT_FILL_TARGET_PA 3000
#define PILLOW_BOOT_FILL_OFFSET_PA 500
#define PILLOW_BOOT_FILL_STOP_PA (PILLOW_BOOT_FILL_TARGET_PA + PILLOW_BOOT_FILL_OFFSET_PA)

/* C3 application sequencing defaults, not electrical safety qualifications.
 * Actual pump run is also bounded by its characterized maximum runtime. */
/* 每路运行上限与本次用户要求一致，避免在服务层被截短为 50 s。 */
#define PILLOW_BOOT_FILL_TIMEOUT_MS 60000
#define PILLOW_BOOT_FILL_STARTUP_TIMEOUT_MS 5000
#define PILLOW_BOOT_FILL_SETTLE_MS 300
#define PILLOW_BOOT_FILL_POST_STOP_MS 1000

typedef enum
{
  BOOT_FILL_UNINITIALIZED,
  BOOT_FILL_INHIBITED,
  BOOT_FILL_WAIT,
  BOOT_FILL_SELECT,
  BOOT_FILL_VALVE_WAIT,
  BOOT_FILL_ACTIVE,
  BOOT_FILL_SETTLE,
  BOOT_FILL_FINAL_SAMPLE,
  BOOT_FILL_DONE,
  BOOT_FILL_FAULT,
  BOOT_FILL_MAIN_TRACE /* 全关后只观测主干残压。 */
} boot_fill_state_t;

typedef struct
{
  boot_fill_state_t state; /* state：状态。 */
  uint8_t channel;         /* 0..7 => ZV01..ZV08; 8 => all channels processed. */
  uint8_t skipped_mask,
    filled_mask; /* skipped_mask：skipped 位掩码；filled_mask：filled 位掩码。 */
  int32_t initial_pa[8], final_pa[8]; /* initial_pa：initial 帕；final_pa：final 帕。 */
  esp_err_t error, shutdown_error;    /* error：错误；shutdown_error：关断 错误。 */
} boot_fill_status_t;

/* Core1唯一所有者运行一轮上电充气，串口目标可抢占并接管充放气。 */
/**
 * @brief 在 Core1 登记启动充气所有者，初始化并校验泵阀资格，建立等待压力数据的启动状态。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t boot_fill_init(void);
/**
 * @brief 优先处理串口目标充放气，否则推进八路上电充气、停泵复测及故障关断重试。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void boot_fill_poll(void);
/**
 * @brief 在临界区内复制启动充气状态快照，返回通道进度、压力记录及故障信息。
 * @param[out] out 输出。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t boot_fill_get_status(boot_fill_status_t *out);
/**
 * @brief 检查启动充气阶段，仅在未初始化、禁能或已完成时允许零点校准。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool boot_fill_allows_zero_calibration(void);

/**
 * @brief 查询目标调压或启动充气的就绪状态，供P1串口采样会话使用。
 * @return 1就绪，0忙，-1故障或禁能。
 * @note 只读查询，不访问泵阀硬件。
 */
int boot_fill_sampling_state(void);

/**
 * @brief Latch maintenance; only the Core1 owner stops pump and valves.
 * @return None.
 * @note Remains latched after OTA failure; this is not physical feedback.
 */
void boot_fill_request_maintenance(void);
/**
 * @brief Read the owner shutdown acknowledgement.
 * @return ESP_OK, ESP_ERR_NOT_FINISHED, or shutdown error.
 */
esp_err_t boot_fill_maintenance_status(void);
/**
 * @brief Read maintenance latch for rejecting new control requests.
 * @return True while maintenance is requested.
 */
bool boot_fill_maintenance_requested(void);
/**
 * @brief Allow new targets after successful first-boot verification.
 * @return None.
 * @note Does not restart automatic startup inflation.
 */
void boot_fill_release_maintenance(void);
