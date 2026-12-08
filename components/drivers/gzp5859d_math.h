/**
 * @file gzp5859d_math.h
 * @brief gzp5859d math接口声明。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#pragma once
#include <stdint.h>
#include <stddef.h>

/* GZP5859D-C V1.2 p18: exact 24-bit sign extension, including 0x800000. */
/**
 * @brief 截取原始值低 24 位并进行二进制补码符号扩展，返回有符号压力码。
 * @param[in] raw 原始值。
 * @return 返回 int32_t 类型的计算或查询结果，具体取值见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static inline int32_t gzp5859d_signed24(uint32_t raw)
{
  raw &= 0xffffffU;
  if (raw & 0x800000U)
  {
    return (int32_t)raw - 16777216;
  }
  else
  {
    return (int32_t)raw;
  }
}

/**
 * @brief 按配置量程跨度将有符号原始压力码换算为帕，并进行正负对称舍入。
 * @param[in] raw 原始值。
 * @param[in] min_pa 最小 帕。
 * @param[in] max_pa 最大 帕。
 * @return 返回 int32_t 类型的计算或查询结果，具体取值见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static inline int32_t gzp5859d_pressure_pa(int32_t raw, int32_t min_pa, int32_t max_pa)
{
  int64_t value = (int64_t)raw * ((int64_t)max_pa - min_pa); /* value：数值。 */
  if (value >= 0)
  {
    return (int32_t)((value + 1048576) / 2097152);
  }
  return (int32_t)((value - 1048576) / 2097152);
}

/**
 * @brief 比较并交换三个压力样本，返回中间值以抑制单点尖峰。
 * @param[in] a 临时值。
 * @param[in] b 字节。
 * @param[in] c 临时数据。
 * @return 返回 int32_t 类型的计算或查询结果，具体取值见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static inline int32_t gzp5859d_median3(int32_t a, int32_t b, int32_t c)
{
  if (a > b)
  {
    int32_t t = a; /* t：临时量。 */
    a = b;
    b = t;
  }
  if (b > c)
  {
    int32_t t = b; /* t：临时量。 */
    b = c;
    c = t;
  }
  if (a > b)
  {
    return a;
  }
  else
  {
    return b;
  }
}
