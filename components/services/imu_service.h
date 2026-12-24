/**
 * @file imu_service.h
 * @brief imu 服务接口声明。
 * @author zhang
 * @date 2026-12-08
 */
#pragma once
#include "drv_qma6100.h"

/* These run only on the existing Core1 imu_acquire task. */
/**
 * @brief 按重试期限初始化 IMU，采集并发布最新三轴样本，遇故障安排重建并周期输出诊断。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void imu_service_poll(void);
/**
 * @brief 调用 IMU 驱动的等待接口，按中断通知或轮询周期等待下一次采样机会。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void imu_service_wait(void);
/* Consumers copy the cache; this function never performs I2C. */
/**
 * @brief 复制最新 IMU 样本并检查采集时刻，未采集或已超龄时返回相应错误和无效标记。
 * @param[out] out 输出。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t imu_service_get_sample(qma6100_sample_t *out);

#define IMU_HISTORY_CAPACITY 128U /* 连续三轴样本缓存容量。 */

/**
 * @brief 按时间升序复制扫描窗口内的有效三轴样本。
 * @param[in] start_us 本轮起点，包含该时刻。
 * @param[out] batch 独立的三轴样本数组。
 * @param[in] capacity 数组容量。
 * @param[out] count 实际复制数量。
 * @param[out] latest_us 最后一笔采集时间。
 * @return 无数据、采集断档或窗口溢出时返回错误码。
 */
// clang-format off
esp_err_t imu_service_get_batch(int64_t start_us, float batch[][3], uint16_t capacity, uint16_t *count, int64_t *latest_us);
// clang-format on
