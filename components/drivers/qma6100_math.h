/**
 * @file qma6100_math.h
 * @brief qma6100 math接口声明。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#pragma once
#include <stdint.h>

/* Rev E p29: MSB = bits13:6; LSB bits7:2 = bits5:0; bit0 = NEWDATA. */
/**
 * @brief 合并高低字节中的 14 位轴数据并执行符号扩展，返回原始加速度码。
 * @param[in] lsb lsb。
 * @param[in] msb msb。
 * @return 返回 int16_t 类型的计算或查询结果，具体取值见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static inline int16_t qma6100_decode_axis(uint8_t lsb, uint8_t msb)
{
  int32_t value = ((uint32_t)msb << 6) | (lsb >> 2); /* value：数值。 */
  if (value & 0x2000)
  {
    value -= 16384;
  }
  return (int16_t)value;
}

/**
 * @brief 根据当前满量程将原始轴数据线性换算为 g 单位加速度。
 * @param[in] raw 原始值。
 * @param[in] range_g 量程。
 * @return 返回 float 类型的计算或查询结果，具体取值见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static inline float qma6100_raw_to_g(int16_t raw, uint8_t range_g)
{
  return (float)raw * range_g / 8192.0f;
}

/* Rev E p33: table applies only at MCLK=51.2kHz. */
/**
 * @brief 将支持的毫赫兹采样率映射为 QMA6100 带宽寄存器编码，不支持时返回负值。
 * @param[in] millihz 毫赫兹。
 * @return 返回 int 类型的计算或查询结果，具体取值见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static inline int qma6100_odr_code(uint32_t millihz)
{
  switch (millihz)
  {
  case 100000:
    return 0;
  case 200000:
    return 1;
  case 400000:
    return 2;
  case 800000:
    return 3;
  case 1600000:
    return 4;
  case 50000:
    return 5;
  case 25000:
    return 6;
  case 12500:
    return 7;
  default:
    return -1;
  }
}
