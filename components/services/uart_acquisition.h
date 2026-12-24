/**
 * @file uart_acquisition.h
 * @brief uart 采集接口声明。
 * @author zhang
 * @date 2026-12-08
 */
#pragma once

#include "pillow_types.h"

/**
 * @brief 创建压力快照队列和BSP串口后端，通过任务管理器注册Core0协议任务。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t uart_acquisition_init(void);
/**
 * @brief 读取串口任务已确认的采集请求。
 * @return 活动会话编号，零表示停止扫描。
 */
uint32_t uart_acquisition_session(void);
/* 复制完整快照，不在采集任务中等待串口发送。
 * boot_state: -1=fault, 0=boot filling, 1=boot filling complete. */
/**
 * @brief 将最新压力快照与充气阶段覆盖写入单槽队列，供串口采样任务使用。
 * @param[in] snapshot 快照。
 * @param[in] boot_state 启动 状态。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void uart_acquisition_publish(const pillow_sensor_snapshot_t *snapshot, int boot_state);
