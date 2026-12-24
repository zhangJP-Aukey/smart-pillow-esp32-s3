/**
 * @file posture_service.h
 * @brief 八路睡姿识别帧交接接口。
 * @author zhang
 * @date 2026-12-22
 */
#pragma once

/* 注释下一行关闭睡姿算法，重新编译后生效。 */
#define PILLOW_ENABLE_ALGORITHM

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "sleep_algo.h"

typedef struct
{
  int32_t pa[8];                                        /* 本轮 G1 至 G8 的校零压力，单位 Pa。 */
  int64_t acquired_us[8];                               /* 每路最后一次有效转换的触发时间。 */
  float accel_g[SA_IMU_SAMPLES_PER_FRAME][SA_IMU_AXES]; /* 从早到晚排列的本轮三轴加速度。 */
  uint16_t imu_count;                                   /* 本轮实际有效样本数。 */
  int64_t imu_us;                                       /* 三轴采样时间。 */
  int64_t end_us;                                       /* 轮询结束时间。 */
  uint32_t round;                                       /* 包含丢弃轮次的序号。 */
  uint32_t air_epoch;                                   /* 启动充气或外部调压接管的代次。 */
} posture_frame_t;

/**
 * @brief 在任务启动前创建单帧交接队列。
 * @return 成功返回 ESP_OK，失败时停用识别。
 */
esp_err_t posture_service_init(void);

/**
 * @brief 由执行器任务提交完整轮次，无阻塞覆盖未处理的旧帧。
 * @param[in] frame 完整快照。
 */
void posture_service_submit(const posture_frame_t *frame);

/**
 * @brief 由 Core 1 识别任务串行处理最新快照。
 */
void posture_service_poll(void);

/**
 * @brief 切换采集暂停状态，等待正在处理的旧帧自然结束。
 * @param[in] pause 采集或手动接管时为真。
 * @return 已完成切换返回真，旧帧处理未结束时由所有者下轮再试。
 */
bool posture_service_pause(bool pause);

typedef struct
{
  sa_out_t result; /* 保存原始目标、增量、当前压力、基准、顺序及受载掩码。 */
  uint32_t round;  /* 请求对应的完整轮次。 */
  int64_t end_us;  /* 请求对应的轮末时间。 */
} posture_request_t;

/**
 * @brief 由执行器所有者领取一次待执行建议。
 * @param[out] out 建议快照，实际执行增量须由后续执行器另行确认。
 * @return 成功返回 ESP_OK，暂无建议时返回 ESP_ERR_NOT_FOUND。
 */
esp_err_t posture_request_get(posture_request_t *out);

/**
 * @brief 执行器提交实测增量，由识别任务串行回写。
 * @param[in] applied 八路已确认的压力变化，未动作的通道为零。
 */
void posture_adjust_complete(const int32_t applied[SA_N_ZONE]);

/**
 * @brief 维护、故障或外部接管时终止自动调压，不回写未经确认的增量。
 */
void posture_adjust_abort(void);
