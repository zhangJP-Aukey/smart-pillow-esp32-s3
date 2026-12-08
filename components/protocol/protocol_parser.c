/**
 * @file protocol_parser.c
 * @brief 协议 parser实现。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#include "protocol_parser.h"
#include <string.h>

/**
 * @brief 将连续两个字节按大端顺序组合为 16 位无符号整数。
 * @param[in] p 指针。
 * @return 返回 uint16_t 类型的计算或查询结果，具体取值见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static uint16_t read_be16(const uint8_t *p)
{
  return ((uint16_t)p[0] << 8) | p[1];
}

/**
 * @brief 按协议规定的 CRC16 算法逐字节累计校验值，供通信帧生成和验证使用。
 * @param[in] data 数据。
 * @param[in] length 长度。
 * @return 返回 uint16_t 类型的计算或查询结果，具体取值见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
uint16_t pillow_protocol_crc16(const uint8_t *data, size_t length)
{
  uint16_t crc = 0xffff; /* crc：CRC。 */
  for (size_t i = 0; i < length; ++i)
  {
    crc ^= (uint16_t)data[i] << 8;
    for (unsigned bit = 0; bit < 8; ++bit)
    {
      crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0));
    }
  }
  return crc;
}

/**
 * @brief 逐字节校验 UTF-8 编码，拒绝无效续字节、非法码点及不允许的文本内容。
 * @param[in] bytes 字节。
 * @param[in] length 长度。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static bool valid_utf8(const char *bytes, size_t length)
{
  const unsigned char *p = (const unsigned char *)bytes; /* p：指针。 */
  const unsigned char *end = p + length;                 /* end：结束。 */
  while (p < end)
  {
    unsigned lead = *p++; /* lead：lead。 */
    if (lead < 0x80)
    {
      continue;
    }
    if (lead < 0xc2 || lead > 0xf4)
    {
      return false;
    }
    unsigned extra = lead < 0xe0 ? 1 : lead < 0xf0 ? 2 : 3; /* extra：附加。 */
    if ((size_t)(end - p) < extra)
    {
      return false;
    }
    if ((lead == 0xe0 && *p < 0xa0) || (lead == 0xed && *p >= 0xa0) ||
      (lead == 0xf0 && *p < 0x90) || (lead == 0xf4 && *p >= 0x90))
    {
      return false;
    }
    for (unsigned i = 0; i < extra; ++i)
    {
      if ((*p++ & 0xc0) != 0x80)
      {
        return false;
      }
    }
  }
  return true;
}

/* Length-prefixed strings are copied only after their bounds and UTF-8
 * have been checked. */
/**
 * @brief 读取带长度的协议字符串，检查缓冲区容量及 UTF-8 合法性并补齐字符串结束符。
 * @param[in] cursor cursor。
 * @param[in] end 结束。
 * @param[out] out 输出。
 * @param[in] maximum maximum。
 * @param[in] allow_empty allow empty。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static bool read_string(
  const uint8_t **cursor, const uint8_t *end, char *out, size_t maximum, bool allow_empty)
{
  if (*cursor == end)
  {
    return false;
  }
  size_t length = *(*cursor)++; /* length：长度。 */
  if (length > maximum || (!allow_empty && length == 0) || (size_t)(end - *cursor) < length ||
    memchr(*cursor, 0, length) || !valid_utf8((const char *)*cursor, length))
  {
    return false;
  }
  memcpy(out, *cursor, length);
  out[length] = 0;
  *cursor += length;
  return true;
}

/**
 * @brief 按命令码校验载荷长度和字段范围，将二进制载荷解析为结构化业务命令。
 * @param[in] cmd 命令。
 * @param[in] data 数据。
 * @param[in] length 长度。
 * @param[out] out 输出。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool pillow_protocol_decode(
  uint8_t cmd, const uint8_t *data, size_t length, pillow_ble_command_t *out)
{
  out->cmd = cmd;
  switch (cmd)
  {
  case 0x01:
    if (length != 3 || data[0] < 1 || data[0] > 2 || !data[1] || !data[2])
    {
      return false;
    }
    out->basic.sex = data[0];
    out->basic.height_cm = data[1];
    out->basic.weight_kg = data[2];
    return true;
  case 0x02:
    if (length != 3 || !data[0] || data[1] < 1 || data[1] > 3 || data[2] < 1 || data[2] > 2)
    {
      return false;
    }
    out->sleep.shoulder_width_cm = data[0];
    out->sleep.mattress_firmness = data[1];
    out->sleep.preferred_posture = data[2];
    return true;
  case 0x03:
    return length == 0;
  case 0x04:
    if (length != 4)
    {
      return false;
    }
    out->unix_time_seconds =
      ((uint32_t)data[0] << 24) | ((uint32_t)data[1] << 16) | ((uint32_t)data[2] << 8) | data[3];
    return true;
  case 0x05:
  {
    const uint8_t *cursor = data, *end = data + length; /* cursor：cursor；end：结束。 */
    if (!read_string(&cursor, end, out->network.ssid, 32, false) ||
      !read_string(&cursor, end, out->network.password, 64, true) ||
      !read_string(&cursor, end, out->network.server, 255, false) || end - cursor < 2)
    {
      return false;
    }
    out->network.port = read_be16(cursor);
    cursor += 2;
    return out->network.port != 0 &&
      read_string(&cursor, end, out->network.mqtt_username, 64, true) &&
      read_string(&cursor, end, out->network.mqtt_password, 64, true) && cursor == end;
  }
  case 0x06:
    if (length != 2 * PILLOW_PRESSURE_CHANNEL_COUNT)
    {
      return false;
    }
    for (unsigned i = 0; i < PILLOW_PRESSURE_CHANNEL_COUNT; ++i)
    {
      out->pressure_pa[i] = read_be16(data + 2 * i);
    }
    return true;
  case 0x07:
  case 0x0b:
  case 0x0c:
  case 0x0e:
    return length == 0;
  case 0x08:
    if (length != 1 || data[0] < 1 || data[0] > 2)
    {
      return false;
    }
    out->work_mode = data[0];
    return true;
  case 0x09:
    if (length != 1 || (data[0] != 1 && data[0] != 2 && data[0] != 3 && data[0] != 0xff))
    {
      return false;
    }
    out->query_type = data[0];
    return true;
  case 0x0a:
    if (length != 3 || data[0] > 1)
    {
      return false;
    }
    out->reporting.enabled = data[0];
    out->reporting.period_ms = read_be16(data + 1);
    if (data[0])
    {
      return out->reporting.period_ms >= 1000 && out->reporting.period_ms <= 60000;
    }
    else
    {
      return out->reporting.period_ms == 0;
    }
  default:
    return false;
  }
}
