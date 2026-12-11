/**
 * @file fault_report.c
 * @brief 跨核活动故障集合及双链路独立事件游标。
 * @author zhang
 * @date 2026-12-10
 */
#include "fault_report.h"
#include "pillow_protocol_defs.h"
#include "freertos/FreeRTOS.h"

/* 有界RAM历史；不写Flash，不积累无限离线消息。 */
#define FAULT_HISTORY_COUNT 128
static bool s_active[26][9];                               /* 当前活动状态，零初始化为无故障。 */
static uint8_t s_history[FAULT_HISTORY_COUNT][4];          /* 按序保存状态变化。 */
static uint64_t s_sequence;                                /* 单调事件序号，跨核更新受锁保护。 */
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED; /* 集合及历史锁。 */

/**
 * @brief 判断故障键是否符合现有通道语义。
 * @param[in] code 协议码。
 * @param[in] channel 协议通道。
 * @return true有效，false拒绝。
 * @note 电气公共回路不能伪装成某个气囊通道。
 */
static bool valid_key(unsigned code, unsigned channel)
{
  if (code < 1 || code > 25 || channel > 8)
  {
    return false;
  }
  return channel == 0 || code == REPORT_PRESSURE_SENSOR || code == REPORT_PRESSURE_STALE ||
    code == REPORT_OVERPRESSURE || code == REPORT_ACTION_TIMEOUT || code == REPORT_VALVE;
}

/**
 * @brief 更新一个故障键，仅状态改变时记录发生或恢复事件。
 * @param[in] code 协议故障码。
 * @param[in] channel 00设备级，01～08气囊；其余拒绝。
 * @param[in] active 当前故障条件是否成立。
 * @return 无返回值。
 * @note 可跨核调用；不清除驱动锁存、不启动或关闭执行器。
 */
/**
 * @brief 原子更新活动集合并记录状态变化。
 * @param[in] code 协议故障码。
 * @param[in] channel 协议通道。
 * @param[in] active 故障条件成立标志。
 * @return 无返回值。
 * @note 不触发硬件动作；只对合法键记录变化。
 */
void fault_report_set(fault_report_code_t code, uint8_t channel, bool active)
{
  if (!valid_key(code, channel))
  {
    return;
  }
  portENTER_CRITICAL(&s_lock);
  if (s_active[code][channel] != active)
  {
    s_active[code][channel] = active;
    uint8_t *event = s_history[s_sequence % FAULT_HISTORY_COUNT]; /* 当前环形槽。 */
    event[0] = (uint8_t)((unsigned)code >> 8);
    event[1] = (uint8_t)code;
    event[2] = channel;
    event[3] = active;
    ++s_sequence;
  }
  portEXIT_CRITICAL(&s_lock);
}

/**
 * @brief 构造0x0E查询的0x84完整DATA，含完成结果前缀及活动集合。
 * @param[out] data 至少FAULT_REPORT_QUERY_BYTES字节的缓冲区。
 * @return 实际DATA长度。
 * @note 所有字段来自同一临界区快照，故障码为大端。
 */
/**
 * @brief 编码同一时刻的0x0E活动故障查询结果。
 * @param[out] data 至少FAULT_REPORT_QUERY_BYTES字节。
 * @return 包含0x84结果前缀的有效长度。
 * @note 调用者提供有效缓冲区；不改变故障或发送游标。
 */
size_t fault_report_query(uint8_t *data)
{
  size_t length = PILLOW_WIRE_FAULT_QUERY_PREFIX_BYTES; /* 查询完成前缀及数量字节。 */
  data[0] = PILLOW_WIRE_CMD_QUERY_FAULTS;
  data[1] = PILLOW_WIRE_STAGE_COMPLETE;
  data[2] = (uint8_t)(PILLOW_WIRE_RESULT_OK >> 8);
  data[3] = (uint8_t)PILLOW_WIRE_RESULT_OK;
  data[4] = 0;
  portENTER_CRITICAL(&s_lock);
  for (unsigned code = 1; code <= 25; ++code)
  {
    for (unsigned channel = 0; channel <= 8; ++channel)
    {
      if (s_active[code][channel])
      {
        data[length++] = (uint8_t)(code >> 8);
        data[length++] = (uint8_t)code;
        data[length++] = channel;
        ++data[4];
      }
    }
  }
  portEXIT_CRITICAL(&s_lock);
  return length;
}

/**
 * @brief 取得某链路的下一条0x85 DATA并推进传入的游标副本。
 * @param[in,out] stream 链路独有游标；发送成功后才能提交此副本。
 * @param[out] data 四字节故障码、通道及发生/恢复状态。
 * @return true存在待发事件，false暂无变化。
 * @note 初连及环形历史溢出时重同步当前集合；不保证掉线历史逐条重放。
 */
/**
 * @brief 读取有界历史或重同步当前状态，推进链路游标副本。
 * @param[in,out] stream 链路独有且有效的游标副本。
 * @param[out] data 四字节0x85 DATA。
 * @return true有待发事件，false暂无变化。
 * @note 调用者仅在发送成功后提交副本；掉线历史不保证重放。
 */
bool fault_report_next(fault_report_stream_t *stream, uint8_t data[PILLOW_WIRE_FAULT_EVENT_BYTES])
{
  bool found = false; /* 是否取得一条变化。 */
  portENTER_CRITICAL(&s_lock);
  if (stream->next_sequence == 0 || s_sequence + 1 - stream->next_sequence > FAULT_HISTORY_COUNT)
  {
    stream->next_sequence = 0;
    for (unsigned code = 1; code <= 25 && !found; ++code)
    {
      for (unsigned channel = 0; channel <= 8 && !found; ++channel)
      {
        if (stream->known[code][channel] != s_active[code][channel])
        {
          data[0] = (uint8_t)(code >> 8);
          data[1] = code;
          data[2] = channel;
          data[3] = s_active[code][channel];
          stream->known[code][channel] = data[3];
          found = true;
        }
      }
    }
    if (!found)
    {
      stream->next_sequence = s_sequence + 1;
    }
  }
  else if (stream->next_sequence <= s_sequence)
  {
    const uint8_t *event =
      s_history[(stream->next_sequence - 1) % FAULT_HISTORY_COUNT]; /* 对应历史槽。 */
    for (unsigned i = 0; i < 4; ++i)
    {
      data[i] = event[i];
    }
    stream->known[event[1]][event[2]] = event[3];
    ++stream->next_sequence;
    found = true;
  }
  portEXIT_CRITICAL(&s_lock);
  return found;
}

/** @brief 查询活动故障集合。 @return true至少一个活动故障；不清除状态。 */
bool fault_report_any_active(void)
{
  bool active = false; /* 同一临界区内的集合快照。 */
  portENTER_CRITICAL(&s_lock);
  for (unsigned code = 1; code <= 25; ++code)
  {
    for (unsigned channel = 0; channel <= 8; ++channel)
    {
      active |= s_active[code][channel];
    }
  }
  portEXIT_CRITICAL(&s_lock);
  return active;
}
