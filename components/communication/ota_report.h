/**
 * @file ota_report.h
 * @brief 云端升级进度和恢复接口
 * @author zhang
 * @date 2026-12-16
 */
#pragma once
#include "ota_storage.h"
/** @brief 创建上报任务并加载未完成记录。 */
esp_err_t ota_report_init(void);
/** @brief 查询是否存在未确认的云端升级。 */
bool ota_report_pending(void);
/** @brief 检查测试配置及持久化能力。 */
bool ota_report_ready(void);
/** @brief 为已接受的请求建立持久化记录。 */
bool ota_report_begin(const char *sha);
/** @brief 发布阶段变化或保存终态。 */
bool ota_report_phase(cloud_phase_t state, cloud_error_t error);
/** @brief 累计成功写入字节，更新下载进度。 */
void ota_report_progress(int http, int total, int written);
/** @brief 切换前保存候选镜像。 */
bool ota_report_candidate(uint32_t target, const char *version, const uint8_t *elf);
/** @brief 根据当前镜像与启动状态恢复任务。 */
bool ota_report_restore(bool pending);
/** @brief 限时等待重启阶段应答。 */
void ota_report_wait(void);
