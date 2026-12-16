/**
 * @file ota_storage.h
 * @brief 云端升级持久化接口
 * @author zhang
 * @date 2026-12-16
 */
#pragma once
#include "ota_types.h"
/** @brief 初始化独立命名空间，恢复上次升级记录。 */
esp_err_t ota_storage_init(cloud_record_t *record);
/** @brief 原子提交升级检查点。 */
bool ota_storage_save(const cloud_record_t *record);
/** @brief 后台确认后移除当前记录，保留序号。 */
bool ota_storage_clear(void);
/** @brief 分配单调递增的报告序号，失败返回零。 */
uint32_t ota_storage_next(void);
/** @brief 从设备 NVS 获取测试令牌，未配置时返回空字符串。 */
const char *ota_storage_token(void);
