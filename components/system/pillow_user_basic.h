/**
 * @file pillow_user_basic.h
 * @brief APP 与算法共用的基础资料默认值及有效范围。
 * @author zhang
 * @date 2026-12-22
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "pillow_protocol_defs.h"

/**
 * @brief 无已保存资料时使用默认男用户，不写入闪存。
 * @param[out] data 协议性别、身高厘米和体重千克。
 */
static inline void pillow_basic_default(uint8_t *data)
{
  data[0] = PILLOW_WIRE_SEX_MALE;
  data[1] = 170;
  data[2] = 65;
}

/**
 * @brief 按睡姿算法允许的身高和体重范围检查协议资料。
 * @param[in] data 已检查长度的三字节资料。
 * @return 资料可用于算法初始化时返回真。
 */
static inline bool pillow_basic_valid(const uint8_t *data)
{
  return (data[0] == PILLOW_WIRE_SEX_MALE || data[0] == PILLOW_WIRE_SEX_FEMALE) && data[1] >= 100 &&
    data[1] <= 230 && data[2] >= 20 && data[2] <= 200;
}
