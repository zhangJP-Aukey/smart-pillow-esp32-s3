/**
 * @file uart_acquisition.c
 * @brief uart 采集实现。
 * @author zhang
 * @date 2026-12-08
 */
#include "uart_acquisition.h"

#include <stdatomic.h>
#include <stdarg.h>
#include "board_pressure.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "drv_host_uart.h"
#include "task_manager.h"
#include "pressure_target.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "boot_fill.h"

#define FRAME_SIZE 320
#define MAX_N 100000U
#define MIN_PERIOD_MS (CONFIG_PILLOW_SENSOR_PERIOD_MS > 100 ? CONFIG_PILLOW_SENSOR_PERIOD_MS : 100)
#define ALL_ZONES ((1U << PILLOW_PRESSURE_CHANNEL_COUNT) - 1U)
_Static_assert(PILLOW_PRESSURE_CHANNEL_COUNT == 8, "Protocol P1 has eight pressures");

typedef struct
{
  pillow_sensor_snapshot_t snapshot; /* snapshot：快照。 */
  int boot_state;                    /* boot_state：启动 状态。 */
} acquisition_snapshot_t;

static QueueHandle_t s_snapshots; /* s_snapshots：snapshots。 */

/* Session state and RX framing are exclusively owned by uart_task. */
static struct
{
  bool active; /* active：活动标志。 */
  uint32_t id, count, n, period_ms,
    last_snapshot; /* id：标识；count：数量；n：元素数量；period_ms：周期
                      毫秒；last_snapshot：上次 快照。 */
  int64_t started_us, next_us, deadline_us,
    last_timestamp_us; /* started_us：已启动 微秒；next_us：下次 微秒；deadline_us：截止时间
                          微秒；last_timestamp_us：上次 时间戳 微秒。 */
} s_session;           /* s_session：会话。 */

static _Atomic uint32_t s_scan_session; /* Core0 发布，Core1 只读，零表示无采集请求。 */
static int64_t s_last_hello_us;         /* 采集期间依赖上位机既有的每秒握手。 */

/**
 * @brief 获取当前已确认的上位机采样请求。
 * @return 活动会话编号，零表示无请求。
 */
uint32_t uart_acquisition_session(void)
{
  return atomic_load(&s_scan_session);
}

/**
 * @brief 检查七类训练标签，兼容旧版定量采样的两种未细分标签。
 * @param[in] label 上位机发送的睡姿编码。
 * @return 标签受支持时返回真。
 */
static bool valid_posture(const char *label)
{
  static const char *const labels[] = { "empty", "left-side", "mid-side", "right-side", "left-up",
    "mid-up", "right-up", "side", "up" }; /* 可接受的串口标签。 */
  for (size_t i = 0; i < sizeof(labels) / sizeof(labels[0]); ++i)
  {
    if (strcmp(label, labels[i]) == 0)
    {
      return true;
    }
  }
  return false;
}

static char s_rx[FRAME_SIZE];                /* s_rx：接收。 */
static size_t s_rx_used;                     /* s_rx_used：接收 已使用。 */
static bool s_regulating;                    /* s_regulating：regulating。 */
static uint32_t s_target_id;                 /* s_target_id：目标 标识。 */
static bool s_target_fault;                  /* s_target_fault：目标 故障。 */
static const char *TAG = "uart_acquisition"; /* TAG：日志标签。 */

/**
 * @brief 按初值 0xFFFF 和多项式 0x1021 计算串口文本内容的 CRC16 校验值。
 * @param[in] data 数据。
 * @param[in] length 长度。
 * @return 返回 uint16_t 类型的计算或查询结果，具体取值见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static uint16_t crc16(const char *data, size_t length)
{
  uint16_t crc = 0xffff; /* crc：CRC。 */
  for (size_t i = 0; i < length; ++i)
  {
    crc ^= (uint16_t)(uint8_t)data[i] << 8;
    for (int b = 0; b < 8; ++b)
    {
      crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
    }
  }
  return crc;
}

/**
 * @brief 格式化串口响应文本，添加帧起始符和十六进制 CRC 尾部，并检查完整发送长度。
 * @param[in] format format。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static bool send_frame(const char *format, ...)
{
  char frame[FRAME_SIZE]; /* frame：帧。 */
  frame[0] = '@';
  va_list args; /* args：args。 */
  va_start(args, format);
  int size = vsnprintf(frame + 1, sizeof(frame) - 8, format, args); /* size：大小。 */
  va_end(args);
  if (size < 0 || size >= (int)sizeof(frame) - 8)
  {
    return false;
  }
  uint16_t crc = crc16(frame + 1, size); /* crc：CRC。 */
  int tail = snprintf(
    frame + 1 + size, sizeof(frame) - 1 - size, "*%04X\n", (unsigned)crc); /* tail：tail。 */
  int total = 1 + size + tail;                                             /* total：总量。 */
  return drv_host_uart_write(frame, total) == total;
}

/**
 * @brief 记录协议错误并发送包含请求编号和错误码的 P1 串口错误帧。
 * @param[in] id 标识。
 * @param[in] code 代码。
 * @return 无返回值。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static void error_frame(uint32_t id, const char *code)
{
  ESP_LOGW(TAG, "Protocol error: id=%lu code=%s", (unsigned long)id, code);
  (void)send_frame("P1,ERROR,%lu,%s", (unsigned long)id, code);
}

/**
 * @brief 将十进制文本转换为无符号整数，逐位检查格式及上下限，拒绝溢出和越界数值。
 * @param[in] s 。
 * @param[in] low 低侧。
 * @param[in] high 高侧。
 * @param[in,out] value 数值。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static bool number(const char *s, uint32_t low, uint32_t high, uint32_t *value)
{
  if (!s || !*s)
  {
    return false;
  }
  uint64_t n = 0; /* n：元素数量。 */
  for (; *s; ++s)
  {
    if (*s < '0' || *s > '9')
    {
      return false;
    }
    n = n * 10 + (*s - '0');
    if (n > high)
    {
      return false;
    }
  }
  if (n < low)
  {
    return false;
  }
  *value = (uint32_t)n;
  return true;
}

/**
 * @brief 校验 P1 文本帧和 CRC，解析命令参数，处理采样会话及目标压力请求并返回协议响应。
 * @param[in,out] line line。
 * @return 无返回值。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static void command(char *line)
{
  char *star = strchr(line, '*'); /* star：star。 */
  if (line[0] != '@' || !star || strlen(star + 1) != 4)
  {
    error_frame(0, "BAD_FRAME");
    return;
  }
  unsigned expected = 0; /* expected：预期值。 */
  for (int i = 1; i <= 4; ++i)
  {
    char c = star[i]; /* c：临时数据。 */
    unsigned digit;   /* digit：digit。 */
    if (c >= '0' && c <= '9')
    {
      digit = c - '0';
    }
    else if (c >= 'A' && c <= 'F')
    {
      digit = c - 'A' + 10;
    }
    else if (c >= 'a' && c <= 'f')
    {
      digit = c - 'a' + 10;
    }
    else
    {
      error_frame(0, "BAD_FRAME");
      return;
    }
    expected = (expected << 4) | digit;
  }
  if (crc16(line + 1, star - line - 1) != expected)
  {
    error_frame(0, "BAD_CRC");
    return;
  }
  *star = 0;
  char *fields[12];        /* fields：字段。 */
  size_t count = 0;        /* count：数量。 */
  char *cursor = line + 1; /* cursor：cursor。 */
  for (;;)
  {
    if (count == sizeof(fields) / sizeof(fields[0]))
    {
      error_frame(0, "BAD_ARGS");
      return;
    }
    fields[count++] = cursor;
    char *comma = strchr(cursor, ','); /* comma：comma。 */
    if (!comma)
    {
      break;
    }
    *comma = 0;
    cursor = comma + 1;
  }
  uint32_t id = 0; /* id：标识。 */
  if (count < 3 || strcmp(fields[0], "P1") || !number(fields[2], 1, UINT32_MAX, &id))
  {
    error_frame(0, "BAD_ARGS");
    return;
  }
  int ready = boot_fill_sampling_state(); /* 查询实时控制状态。 */
  if (s_regulating)
  {
    ready = 0;
  }
  else if (s_target_fault)
  {
    ready = -1;
  }
  if (!strcmp(fields[1], "HELLO") && count == 3)
  {
    s_last_hello_us = esp_timer_get_time();
    send_frame(
      "P1,INFO,%lu,%d,%d,%d,%u", (unsigned long)id, ready, s_session.active, MIN_PERIOD_MS, MAX_N);
  }
  else if (!strcmp(fields[1], "CANCEL") && count == 3)
  {
    if (!s_session.active || s_session.id != id)
    {
      error_frame(id, "NO_SESSION");
      return;
    }
    s_session.active = false;
    send_frame("P1,CANCELLED,%lu,%lu", (unsigned long)id, (unsigned long)s_session.count);
  }
  else if (!strcmp(fields[1], "TARGET") || !strcmp(fields[1], "TARGETS"))
  {
    ESP_LOGI(
      TAG, "RX %s: id=%lu fields=%u (CRC OK)", fields[1], (unsigned long)id, (unsigned)count);
    pressure_target_request_t request = { .source = TARGET_UART, .id = id }; /* 上位机调压请求。 */
    uint32_t channel, value; /* channel：通道；value：数值。 */
    if (!strcmp(fields[1], "TARGET"))
    {
      if (count != 5 || !number(fields[3], 1, PILLOW_PRESSURE_CHANNEL_COUNT, &channel) ||
        !number(fields[4], PILLOW_TARGET_MIN_PA, PILLOW_TARGET_MAX_PA, &value))
      {
        error_frame(id, "BAD_ARGS");
        return;
      }
      request.mask = 1U << (channel - 1);
      request.target_pa[channel - 1] = value;
    }
    else
    {
      if (count != 3 + PILLOW_PRESSURE_CHANNEL_COUNT)
      {
        error_frame(id, "BAD_ARGS");
        return;
      }
      request.mask = ALL_ZONES;
      for (int i = 0; i < PILLOW_PRESSURE_CHANNEL_COUNT; ++i)
      {
        if (!number(fields[3 + i], PILLOW_TARGET_MIN_PA, PILLOW_TARGET_MAX_PA, &value))
        {
          error_frame(id, "BAD_ARGS");
          return;
        }
        request.target_pa[i] = value;
      }
    }
    for (int i = 0; i < PILLOW_PRESSURE_CHANNEL_COUNT; ++i)
    {
      if (request.mask & (1U << i))
      {
        ESP_LOGI(TAG, "RX target: id=%lu G%u=%ld Pa", (unsigned long)id, (unsigned)i + 1,
          (long)request.target_pa[i]);
      }
    }
    esp_err_t target_err = boot_fill_set_targets(&request); /* target_err：目标 错误码。 */
    if (target_err != ESP_OK)
    {
      ESP_LOGE(TAG, "Target submission failed: id=%lu error=%s", (unsigned long)id,
        esp_err_to_name(target_err));
      error_frame(id, "CONTROL_UNAVAILABLE");
      return;
    }
    ESP_LOGI(TAG, "Target accepted: id=%lu mask=0x%02X; queued for Core1 actuator owner",
      (unsigned long)id, (unsigned)request.mask);
    s_regulating = true;
    s_target_fault = false;
    s_target_id = id;
    if (s_session.active)
    {
      s_session.active = false;
      error_frame(s_session.id, "PREEMPTED");
    }
    if (!send_frame("P1,TARGET_ACK,%lu", (unsigned long)id))
    {
      ESP_LOGE(
        TAG, "TARGET_ACK TX failed: id=%lu; accepted target remains queued", (unsigned long)id);
    }
  }
  else if (!strcmp(fields[1], "START"))
  {
    uint32_t height, weight, n,
      period; /* height：高度；weight：weight；n：元素数量；period：周期。 */
    if (count != 9 || !valid_posture(fields[3]) ||
      (strcmp(fields[4], "male") && strcmp(fields[4], "female")) ||
      !number(fields[5], 300, 2500, &height) || !number(fields[6], 1000, 300000, &weight) ||
      !number(fields[7], 0, MAX_N, &n) || !number(fields[8], MIN_PERIOD_MS, 60000, &period))
    {
      error_frame(id, "BAD_ARGS");
      return;
    }
    if (s_session.active)
    {
      error_frame(id, "BUSY");
      return;
    }
    if (ready != 1)
    {
      error_frame(id, "NOT_READY");
      return;
    }
    memset(&s_session, 0, sizeof(s_session));
    s_session.id = id;
    s_session.n = n;
    s_session.period_ms = period;
    s_session.started_us = esp_timer_get_time();
    s_last_hello_us = s_session.started_us;
    s_session.next_us = s_session.started_us;
    s_session.deadline_us = s_session.started_us + 10000000;
    s_session.active =
      send_frame("P1,ACK,%lu,START,%s,%s,%lu,%lu,%lu,%lu", (unsigned long)id, fields[3], fields[4],
        (unsigned long)height, (unsigned long)weight, (unsigned long)n, (unsigned long)period);
  }
  else
  {
    error_frame(id, "BAD_COMMAND");
  }
}

/**
 * @brief 按起始符和换行符组装串口命令，处理 CRLF，遇缓冲区溢出或无效字节时丢弃并报错。
 * @param[in] c 临时数据。
 * @return 无返回值。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static void receive_byte(char c)
{
  if (c == '@')
  {
    s_rx_used = 0;
    s_rx[s_rx_used++] = c;
    return;
  }
  if (!s_rx_used)
  {
    return;
  }
  if (c == '\n')
  {
    if (s_rx_used && s_rx[s_rx_used - 1] == '\r')
    {
      --s_rx_used;
    }
    s_rx[s_rx_used] = 0;
    command(s_rx);
    s_rx_used = 0;
  }
  else if ((unsigned char)c == 0 || s_rx_used >= sizeof(s_rx) - 1)
  {
    s_rx_used = 0;
    error_frame(0, "BAD_FRAME");
  }
  else
  {
    s_rx[s_rx_used++] = c;
  }
}

/**
 * @brief 按采样会话期限和周期选取新鲜完整压力快照，发送数据帧并推进采样序号及完成状态。
 * @return 无返回值。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static void sample_if_due(void)
{
  if (s_regulating)
  {
    return;
  }
  if (!s_session.active)
  {
    return;
  }
  int64_t now = esp_timer_get_time(); /* now：当前时间。 */
  if (boot_fill_sampling_state() != 1)
  {
    s_session.active = false;
    error_frame(s_session.id, "NOT_READY");
    return;
  }
  if (now - s_last_hello_us >= 10000000)
  {
    s_session.active = false;
    error_frame(s_session.id, "HOST_TIMEOUT");
    return;
  }
  if (now >= s_session.deadline_us)
  {
    s_session.active = false;
    error_frame(s_session.id, "DATA_TIMEOUT");
    return;
  }
  if (now < s_session.next_us)
  {
    return;
  }
  acquisition_snapshot_t latest; /* latest：最新。 */
  if (xQueuePeek(s_snapshots, &latest, 0) != pdPASS)
  {
    return;
  }
  const pillow_sensor_snapshot_t *p = &latest.snapshot; /* p：指针。 */
  if (latest.boot_state != 1 || (p->valid_mask & ALL_ZONES) != ALL_ZONES ||
    p->snapshot_id == s_session.last_snapshot || p->timestamp_us <= s_session.last_timestamp_us ||
    p->timestamp_us < s_session.next_us || p->timestamp_us > now)
  {
    return;
  }
  /* 整轮发布后仍执行原有新鲜度检查，分时读取的 G1 允许早于 G8。 */
  const int64_t max_age = (int64_t)CONFIG_PILLOW_SNAPSHOT_MAX_AGE_MS * 1000; /* 发布后最大延迟。 */
  if (now - p->timestamp_us > max_age)
  {
    return;
  }
  for (int i = 0; i < PILLOW_PRESSURE_CHANNEL_COUNT; ++i)
  {
    const pillow_pressure_reading_t *r = &p->zone[i]; /* r：r。 */
    if (r->quality != PILLOW_QUALITY_VALID || r->timestamp_us <= s_session.started_us ||
      r->timestamp_us > p->timestamp_us)
    {
      return;
    }
#ifdef BOARD_PRESSURE_SINGLE_SENSOR
    if (p->timestamp_us - r->timestamp_us >
        (int64_t)BOARD_BAG_COUNT * BOARD_SCAN_SLOT_MS * 1000 + max_age ||
      (i > 0 && r->timestamp_us <= p->zone[i - 1].timestamp_us))
#else
    if (now - r->timestamp_us > max_age)
#endif
    {
      return;
    }
  }
  bool sent = send_frame("P1,DATA,%lu,%lu,%lu,%lld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld",
    (unsigned long)s_session.id, (unsigned long)(s_session.count + 1),
    (unsigned long)p->snapshot_id, (long long)p->timestamp_us, (long)p->zone[0].pressure_pa,
    (long)p->zone[1].pressure_pa, (long)p->zone[2].pressure_pa, (long)p->zone[3].pressure_pa,
    (long)p->zone[4].pressure_pa, (long)p->zone[5].pressure_pa, (long)p->zone[6].pressure_pa,
    (long)p->zone[7].pressure_pa); /* sent：已发送。 */
  if (!sent)
  {
    s_session.active = false;
    error_frame(s_session.id, "UART_ERROR");
    return;
  }
  s_session.last_snapshot = p->snapshot_id;
  s_session.last_timestamp_us = p->timestamp_us;
  ++s_session.count;
  s_session.next_us = p->timestamp_us + (int64_t)s_session.period_ms * 1000;
  s_session.deadline_us = s_session.next_us + 10000000;
  if (s_session.n != 0 && s_session.count == s_session.n)
  {
    s_session.active = false;
    send_frame("P1,DONE,%lu,%lu", (unsigned long)s_session.id, (unsigned long)s_session.count);
  }
}

/**
 * @brief 消费串口事件并逐字节组帧，处理串口错误和目标调压结果，周期执行到期采样发送。
 * @param[in,out] arg 参数。
 * @return 无返回值。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static void uart_task(void *arg)
{
  (void)arg;
  char bytes[128]; /* bytes：字节。 */
  for (;;)
  {
    int count = drv_host_uart_read(bytes, sizeof(bytes)); /* 接收字节数，负值为线路错误。 */
    if (count < 0)
    {
      s_rx_used = 0;
      error_frame(s_session.active ? s_session.id : 0, "UART_ERROR");
      s_session.active = false;
    }
    for (int i = 0; i < count; ++i)
    {
      receive_byte(bytes[i]);
    }
    pressure_target_result_t result; /* result：结果。 */
    while (boot_fill_take_result(&result))
    {
      if (result.id == s_target_id && strcmp(result.status, "RUNNING") &&
        strcmp(result.status, "PREEMPTED"))
      {
        s_regulating = false;
        /* 目标未达仍上报 TIMEOUT，仅在所有者确认关断并恢复后开放采集。 */
        s_target_fault = strcmp(result.status, "DONE") != 0 &&
          (strcmp(result.status, "TIMEOUT") != 0 || pressure_target_sampling_state() != 1);
      }
      ESP_LOGI(TAG, "TX TARGET_STATUS: id=%lu status=%s", (unsigned long)result.id, result.status);
      if (!send_frame("P1,TARGET_STATUS,%lu,%s", (unsigned long)result.id, result.status))
      {
        ESP_LOGE(TAG, "TARGET_STATUS TX failed: id=%lu", (unsigned long)result.id);
      }
    }
    sample_if_due();
    atomic_store(&s_scan_session, s_session.active ? s_session.id : 0U);
  }
}

/**
 * @brief 创建压力快照队列和BSP串口后端，通过任务管理器注册Core0协议任务。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t uart_acquisition_init(void)
{
  if (s_snapshots)
  {
    return ESP_ERR_INVALID_STATE;
  }
  s_snapshots = xQueueCreate(1, sizeof(acquisition_snapshot_t));
  if (!s_snapshots)
  {
    return ESP_ERR_NO_MEM;
  }
  esp_err_t err = drv_host_uart_init(); /* BSP串口初始化结果。 */
  if (err == ESP_OK)
  {
    err = task_manager_create(PILLOW_TASK_HOST_UART, uart_task, NULL);
  }
  if (err != ESP_OK)
  {
    vQueueDelete(s_snapshots);
    s_snapshots = NULL;
  }
  else
  {
    ESP_LOGI(TAG, "S3 host UART ready: BSP TX43/RX44 115200 8N1; protocol P1");
  }
  return err;
}

/**
 * @brief 将最新压力快照与充气阶段覆盖写入单槽队列，供串口采样任务使用。
 * @param[in] snapshot 快照。
 * @param[in] boot_state 启动 状态。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void uart_acquisition_publish(const pillow_sensor_snapshot_t *snapshot, int boot_state)
{
  if (!s_snapshots || !snapshot)
  {
    return;
  }
  acquisition_snapshot_t latest = { .snapshot = *snapshot,
    .boot_state = boot_state }; /* latest：最新。 */
  (void)xQueueOverwrite(s_snapshots, &latest);
}
