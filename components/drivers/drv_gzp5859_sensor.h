/**
 * @file drv_gzp5859_sensor.h
 * @brief GZP5859D八路压力采集接口。
 * @author zhang
 * @date 2026-12-08
 */
#pragma once
#include "pressure_data.h"
#include <stdint.h>
#include <stddef.h>

#define GZP5859D_C_ADD  0x58

/* GZP5859D-C V1.2 p18: exact 24-bit sign extension, including 0x800000. */
/**
 * @brief 截取原始值低 24 位并进行二进制补码符号扩展，返回有符号压力码。
 * @param[in] raw 原始值。
 * @return 返回 int32_t 类型的计算或查询结果，具体取值见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
int32_t gzp5859d_signed24(uint32_t raw);

/**
 * @brief 按配置量程跨度将有符号原始压力码换算为帕，并进行正负对称舍入。
 * @param[in] raw 原始值。
 * @param[in] min_pa 最小 帕。
 * @param[in] max_pa 最大 帕。
 * @return 返回 int32_t 类型的计算或查询结果，具体取值见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
int32_t gzp5859d_pressure_pa(int32_t raw, int32_t min_pa, int32_t max_pa);

/**
 * @brief 比较并交换三个压力样本，返回中间值以抑制单点尖峰。
 * @param[in] a 临时值。
 * @param[in] b 字节。
 * @param[in] c 临时数据。
 * @return 返回 int32_t 类型的计算或查询结果，具体取值见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
int32_t gzp5859d_median3(int32_t a, int32_t b, int32_t c);

/**
 * @brief 加载压力配置并校验八路复用器映射无重复，初始化 TCA9548A 并清空通道采样状态。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_pressure_init(void);
/* Single acquisition owner; callers must serialize reads and calibration with a service mutex. */
/**
 * @brief 轮询八路压力，完成原始值解码、零点修正、范围检查和滤波，生成逐通道有效性及错误信息。
 * @param[out] out 输出。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_pressure_read_all(pillow_pressure_frame_t *out);
/**
 * @brief 检查环境确认、通道掩码和样本数，启动所选通道的异步零点累计校准。
 * @param[in] mask 位掩码。
 * @param[in] samples samples。
 * @param[in] ambient_confirmed ambient 确认标志。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_pressure_zero_request(uint8_t mask, uint16_t samples, bool ambient_confirmed);
/**
 * @brief 复制当前零点校准的待处理、完成和失败状态，供上层查询校准进度。
 * @param[out] out 输出。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void drv_pressure_zero_status(pillow_zero_status_t *out);
