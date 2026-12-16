/**
 * @file drv_xs142_sensor.h
 * @brief XS142D020八路压力采集接口。
 * @author zhang
 * @date 2026-12-15
 */
#pragma once

#include "pressure_data.h"
#include <stdint.h>
#include <stddef.h>

/* V1.1 第 5 页，系统配置、单次温压测量、忙标志与数据起始地址。 */
#define XS142_CONFIG 0xA5U
#define XS142_CONFIG_MASK 0xFDU
#define XS142_COMMAND 0x30U
#define XS142_MEASURE_ONCE 0x0AU
#define XS142_BUSY 0x08U
#define XS142_DATA 0x06U


/**
 * @brief 加载压力配置并校验八路复用器映射无重复，初始化 TCA9548A 并清空通道采样状态。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_xs142_init(void);
/* Single acquisition owner; callers must serialize reads and calibration with a service mutex. */
/**
 * @brief 轮询八路压力，完成原始值解码、零点修正、范围检查和滤波，生成逐通道有效性及错误信息。
 * @param[out] out 输出。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_xs142_read_all(pillow_pressure_frame_t *out);
/**
 * @brief 检查环境确认、通道掩码和样本数，启动所选通道的异步零点累计校准。
 * @param[in] mask 位掩码。
 * @param[in] samples samples。
 * @param[in] ambient_confirmed ambient 确认标志。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_xs142_zero_request(uint8_t mask, uint16_t samples, bool ambient_confirmed);
/**
 * @brief 复制当前零点校准的待处理、完成和失败状态，供上层查询校准进度。
 * @param[out] out 输出。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void drv_xs142_zero_status(pillow_zero_status_t *out);
