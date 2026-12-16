/**
 * @file protocol_parser.c
 * @brief 协议 parser实现。
 * @author zhang
 * @date 2026-12-08
 */
#include "protocol_parser.h"
#include <string.h>

/**
 * @brief 检查 BLE HEX V2 帧的保留序号和分片控制字段。
 * @param[in] seq 请求或主动上报序号。
 * @param[in] ctrl 分片控制字段。
 * @param[in] length 本片数据长度。
 * @return 序号和分片字段合法时返回 true。
 */
static bool ble_v2_fields_valid(uint8_t seq, uint8_t ctrl, size_t length)
{
  return seq != 0 && seq != UINT8_MAX && (ctrl == 0 || length != 0) && ctrl != UINT8_MAX;
}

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
  uint16_t crc = PILLOW_WIRE_CRC_INITIAL; /* crc：CRC。 */
  for (size_t i = 0; i < length; ++i)
  {
    crc ^= (uint16_t)data[i] << 8;
    for (unsigned bit = 0; bit < 8; ++bit)
    {
      crc =
        (uint16_t)((crc << 1) ^ ((crc & PILLOW_WIRE_CRC_TOP_BIT) ? PILLOW_WIRE_CRC_POLYNOMIAL : 0));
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
  case PILLOW_WIRE_CMD_SET_BASIC:
    if (length != PILLOW_WIRE_BASIC_BYTES || data[0] < PILLOW_WIRE_SEX_MALE ||
      data[0] > PILLOW_WIRE_SEX_FEMALE || !data[1] || !data[2])
    {
      return false;
    }
    out->basic.sex = data[0];
    out->basic.height_cm = data[1];
    out->basic.weight_kg = data[2];
    return true;
  case PILLOW_WIRE_CMD_SET_SLEEP:
    if (length != PILLOW_WIRE_SLEEP_BYTES || !data[0] || data[1] < PILLOW_WIRE_MATTRESS_SOFT ||
      data[1] > PILLOW_WIRE_MATTRESS_HARD || data[2] < PILLOW_WIRE_POSTURE_SUPINE ||
      data[2] > PILLOW_WIRE_POSTURE_SIDE)
    {
      return false;
    }
    out->sleep.shoulder_width_cm = data[0];
    out->sleep.mattress_firmness = data[1];
    out->sleep.preferred_posture = data[2];
    return true;
  case PILLOW_WIRE_CMD_QUERY_PRESSURE:
    return length == 0;
  case PILLOW_WIRE_CMD_SET_TIME:
    if (length != PILLOW_WIRE_TIME_BYTES)
    {
      return false;
    }
    out->unix_time_seconds =
      ((uint32_t)data[0] << 24) | ((uint32_t)data[1] << 16) | ((uint32_t)data[2] << 8) | data[3];
    return true;
  case PILLOW_WIRE_CMD_SET_NETWORK:
  {
    const uint8_t *cursor = data, *end = data + length; /* cursor：cursor；end：结束。 */
    if (!read_string(&cursor, end, out->network.ssid, PILLOW_WIRE_SSID_MAX_BYTES, false) ||
      !read_string(&cursor, end, out->network.password, PILLOW_WIRE_CREDENTIAL_MAX_BYTES, true) ||
      !read_string(&cursor, end, out->network.server, PILLOW_WIRE_SERVER_MAX_BYTES, false) ||
      end - cursor < 2)
    {
      return false;
    }
    out->network.port = read_be16(cursor);
    cursor += 2;
    return out->network.port != 0 &&
      read_string(
        &cursor, end, out->network.mqtt_username, PILLOW_WIRE_CREDENTIAL_MAX_BYTES, true) &&
      read_string(
        &cursor, end, out->network.mqtt_password, PILLOW_WIRE_CREDENTIAL_MAX_BYTES, true) &&
      cursor == end;
  }
  case PILLOW_WIRE_CMD_SET_PRESSURE:
    if (length != PILLOW_WIRE_PRESSURE_VALUE_BYTES * PILLOW_PRESSURE_CHANNEL_COUNT)
    {
      return false;
    }
    for (unsigned i = 0; i < PILLOW_PRESSURE_CHANNEL_COUNT; ++i)
    {
      out->pressure_pa[i] = read_be16(data + 2 * i);
    }
    return true;
  case PILLOW_WIRE_CMD_STOP:
  case PILLOW_WIRE_CMD_QUERY_DEVICE:
  case PILLOW_WIRE_CMD_QUERY_NETWORK:
  case PILLOW_WIRE_CMD_QUERY_FAULTS:
    return length == 0;
  case PILLOW_WIRE_CMD_SET_MODE:
    if (length != PILLOW_WIRE_MODE_BYTES || data[0] < PILLOW_WIRE_MODE_MANUAL ||
      data[0] > PILLOW_WIRE_MODE_AUTO)
    {
      return false;
    }
    out->work_mode = data[0];
    return true;
  case PILLOW_WIRE_CMD_QUERY_SETTINGS:
    if (length != PILLOW_WIRE_QUERY_TYPE_BYTES ||
      (data[0] != PILLOW_WIRE_QUERY_BASIC && data[0] != PILLOW_WIRE_QUERY_SLEEP &&
        data[0] != PILLOW_WIRE_QUERY_PRESSURE && data[0] != PILLOW_WIRE_QUERY_ALL))
    {
      return false;
    }
    out->query_type = data[0];
    return true;
  case PILLOW_WIRE_CMD_SET_REPORTING:
    if (length != PILLOW_WIRE_REPORT_CONFIG_BYTES || data[0] > PILLOW_WIRE_REPORT_ENABLED)
    {
      return false;
    }
    out->reporting.enabled = data[0];
    out->reporting.period_ms = read_be16(data + 1);
    if (data[0])
    {
      return out->reporting.period_ms >= PILLOW_WIRE_REPORT_MIN_MS &&
        out->reporting.period_ms <= PILLOW_WIRE_REPORT_MAX_MS;
    }
    else
    {
      return out->reporting.period_ms == PILLOW_WIRE_REPORT_DISABLED_PERIOD_MS;
    }
  default:
    return false;
  }
}

/**
 * @brief 将共用HEX协议载荷编码为完整帧。
 * @param[in] cmd 命令字。
 * @param[in] data DATA载荷。
 * @param[in] length 载荷长度。
 * @param[out] frame 输出缓冲区。
 * @param[in] capacity 缓冲区容量。
 * @return 帧长度，失败返回零。
 * @note BLE及MQTT使用完全一致的帧布局和CRC。
 */
size_t pillow_protocol_encode(
  uint8_t cmd, const uint8_t *data, size_t length, uint8_t *frame, size_t capacity)
{
  if (!frame || (length && !data) ||
    length > PILLOW_WIRE_FRAME_MAX_BYTES - PILLOW_WIRE_FRAME_OVERHEAD ||
    capacity < length + PILLOW_WIRE_FRAME_OVERHEAD)
  {
    return 0;
  }
  size_t total = length + PILLOW_WIRE_FRAME_OVERHEAD; /* 完整帧长度。 */
  frame[0] = PILLOW_WIRE_FRAME_MAGIC;
  frame[1] = PILLOW_WIRE_FRAME_MAGIC;
  frame[PILLOW_WIRE_FRAME_LENGTH_OFFSET] = (uint8_t)(total >> 8);
  frame[PILLOW_WIRE_FRAME_LENGTH_OFFSET + 1] = (uint8_t)total;
  frame[PILLOW_WIRE_FRAME_VERSION_OFFSET] = PILLOW_WIRE_FRAME_VERSION;
  frame[PILLOW_WIRE_FRAME_CMD_OFFSET] = cmd;
  if (length)
  {
    memcpy(frame + PILLOW_WIRE_FRAME_DATA_OFFSET, data, length);
  }
  uint16_t crc = pillow_protocol_crc16(frame, total - PILLOW_WIRE_FRAME_CRC_BYTES); /* 帧校验。 */
  frame[total - PILLOW_WIRE_FRAME_CRC_BYTES] = (uint8_t)(crc >> 8);
  frame[total - 1] = (uint8_t)crc;
  return total;
}

/**
 * @brief 编码 BLE HEX V2 物理帧并计算 CRC。
 * @param[in] part 本片字段及数据。
 * @param[out] frame 帧缓冲区。
 * @param[in] capacity 输出容量。
 * @return 帧长，参数无效时为零。
 */
size_t pillow_protocol_ble_v2_encode(
  const pillow_ble_v2_frame_t *part, uint8_t *frame, size_t capacity)
{
  if (!part || !frame || part->length > PILLOW_BLE_V2_DATA_MAX ||
    capacity < PILLOW_BLE_V2_OVERHEAD + part->length || (part->length && !part->data) ||
    !ble_v2_fields_valid(part->seq, part->ctrl, part->length))
  {
    return 0;
  }
  size_t total = PILLOW_BLE_V2_OVERHEAD + part->length; /* 本片帧长。 */
  frame[0] = PILLOW_WIRE_FRAME_MAGIC;
  frame[1] = PILLOW_WIRE_FRAME_MAGIC;
  frame[2] = (uint8_t)(total >> 8);
  frame[3] = (uint8_t)total;
  frame[4] = PILLOW_BLE_V2_VERSION;
  frame[5] = part->seq;
  frame[6] = part->ctrl;
  frame[7] = part->cmd;
  if (part->length)
  {
    memcpy(frame + 8, part->data, part->length);
  }
  uint16_t crc = pillow_protocol_crc16(frame, total - 2); /* 本片 CRC。 */
  frame[total - 2] = (uint8_t)(crc >> 8);
  frame[total - 1] = (uint8_t)crc;
  return total;
}

/**
 * @brief 校验并解析 BLE HEX V2 物理帧。
 * @param[in] frame 输入帧缓冲区。
 * @param[in] length 实际帧长。
 * @param[out] part 校验通过后的数据视图。
 * @return 校验成功时返回 true。
 */
bool pillow_protocol_ble_v2_decode(const uint8_t *frame, size_t length, pillow_ble_v2_frame_t *part)
{
  if (!frame || !part || length < PILLOW_BLE_V2_OVERHEAD || length > PILLOW_BLE_V2_FRAME_MAX ||
    frame[0] != PILLOW_WIRE_FRAME_MAGIC || frame[1] != PILLOW_WIRE_FRAME_MAGIC ||
    read_be16(frame + 2) != length || frame[4] != PILLOW_BLE_V2_VERSION ||
    !ble_v2_fields_valid(frame[5], frame[6], length - PILLOW_BLE_V2_OVERHEAD) ||
    pillow_protocol_crc16(frame, length - 2) != read_be16(frame + length - 2))
  {
    return false;
  }
  *part = (pillow_ble_v2_frame_t){ .seq = frame[5],
    .ctrl = frame[6],
    .cmd = frame[7],
    .data = frame + 8,
    .length = length - PILLOW_BLE_V2_OVERHEAD };
  return true;
}

/**
 * @brief 校验 MQTT OTA 开始指令的两个变长字段。
 * @param[in] data 摘要长度、摘要、URL 长度和 URL。
 * @param[in] length 数据总长度。
 * @return 两个字段均符合协议时返回 true。
 */
bool pillow_protocol_mqtt_ota_valid(const uint8_t *data, size_t length)
{
  if (!data || length <= 67 || length > PILLOW_BLE_V2_DATA_MAX || data[0] != 64 ||
    read_be16(data + 65) != length - 67)
  {
    return false;
  }
  for (size_t i = 1; i <= 64; ++i)
  {
    uint8_t c = data[i]; /* 摘要中的十六进制字符。 */
    if (!(('0' <= c && c <= '9') || ('a' <= c && c <= 'f') || ('A' <= c && c <= 'F')))
    {
      return false;
    }
  }
  const char *url = (const char *)(data + 67); /* 不带终止符的 URL。 */
  return !memchr(url, 0, length - 67) && valid_utf8(url, length - 67);
}

/**
 * @brief 将已验证的十六进制摘要同时转换成文本和二进制。
 * @param[in] data 业务数据。
 * @param[in] length 数据长度。
 * @param[out] out 下载参数。
 * @return 解析成功时为真。
 */
bool pillow_protocol_mqtt_ota_decode(const uint8_t *data, size_t length, pillow_ota_command_t *out)
{
  if (!out || !pillow_protocol_mqtt_ota_valid(data, length))
  {
    return false;
  }
  memset(out, 0, sizeof(*out));
  for (size_t i = 0; i < 64; i++)
  {
    uint8_t ch = data[1 + i];                                /* 已校验的 ASCII 字符。 */
    uint8_t v = ch <= '9' ? ch - '0' : (ch | 32) - 'a' + 10; /* 半字节。 */
    out->sha[i] = "0123456789abcdef"[v];
    out->digest[i / 2] = (out->digest[i / 2] << 4) | v;
  }
  memcpy(out->url, data + 67, length - 67);
  return true;
}
