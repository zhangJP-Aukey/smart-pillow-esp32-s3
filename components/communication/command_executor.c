/**
 * @file command_executor.c
 * @brief BLE 与 MQTT 共用的指令执行入口
 * @author zhang
 * @date 2026-12-17
 */
#include "command_executor.h"
#include "pillow_user_basic.h"
#include "fault_report.h"
#include "mqtt_service.h"
#include "board_pressure.h"
#include "sensor_service.h"
#include "boot_fill.h"
#include "pillow_version.h"
#include "esp_mac.h"
#include <stdio.h>
#include <string.h>
#include "nvs.h"
#include "esp_log.h"
#include <sys/time.h>

/**
 * @brief 读取当前实测压力并编码固定长度状态。
 * @param[out] data 状态数据。
 * @return 所有已装通道可编码时返回 true。
 */
bool pillow_read_status(uint8_t data[PILLOW_STATUS_BYTES])
{
  pillow_pressure_frame_t snapshot; /* 已检查采样龄期的压力快照。 */
  _Static_assert(BOARD_BAG_COUNT == PILLOW_PRESSURE_CHANNEL_COUNT, "Pressure frame mismatch");
#ifdef BOARD_PRESSURE_SINGLE_SENSOR
  /* 最老样本覆盖采集轮及下一轮，沿用算法的两轮时效限制。 */
  const uint32_t max_age_ms = 2U * BOARD_BAG_COUNT * BOARD_SCAN_SLOT_MS; /* 单位毫秒。 */
  if (pillow_bag_pressures_get(&snapshot, max_age_ms) != ESP_OK)
#else
  /* 独立测压板直接取同一帧的八路有效样本。 */
  if (sensor_service_get_pressure_frame(&snapshot) != ESP_OK ||
    (snapshot.valid_mask & BOARD_BAG_ALL_MASK) != BOARD_BAG_ALL_MASK)
#endif
  {
    return false;
  }
  memset(data, 0, PILLOW_STATUS_BYTES);
  data[0] = 0x04; /* 姿态分类未就绪，编码为未知。 */
  for (unsigned i = 0; i < BOARD_BAG_COUNT; ++i)
  {
    int32_t pa = snapshot.channel[i].pressure_pa; /* 实测压力，单位 Pa。 */
    if (pa < 0 || pa > UINT16_MAX)
    {
      return false;
    }
    data[1 + 2 * i] = (uint8_t)(pa >> 8);
    data[2 + 2 * i] = (uint8_t)pa;
  }
  return true;
}

/**
 * @brief 存取已校验的三字节用户参数。
 * @param[in] type 设置类型。
 * @param[in] input 写入数据，读取时为空。
 * @param[out] output 读取缓冲，写入时为空。
 * @return 协议结果码。
 * @note 不擦除 NVS，不将未保存的值作为有效设置返回。
 */
static uint8_t settings_io(uint8_t type, const uint8_t *input, uint8_t *output)
{
  const char *key = "basic"; /* 独立的用户参数键。 */
  if (type == PILLOW_WIRE_QUERY_SLEEP)
  {
    key = "sleep";
  }
  else if (type != PILLOW_WIRE_QUERY_BASIC)
  {
    return PILLOW_WIRE_RESULT_NOT_READY;
  }
  nvs_handle_t handle;                    /* 每次调用独立打开。 */
  size_t bytes = PILLOW_WIRE_BASIC_BYTES; /* 两类设置载荷等长。 */
  esp_err_t err =
    nvs_open("pillow_user", input ? NVS_READWRITE : NVS_READONLY, &handle); /* 存取结果。 */
  if (err == ESP_OK)
  {
    if (input)
    {
      err = nvs_set_blob(handle, key, input, bytes);
      if (err == ESP_OK)
      {
        err = nvs_commit(handle);
      }
    }
    else
    {
      err = nvs_get_blob(handle, key, output, &bytes);
    }
    nvs_close(handle);
  }
  /* 首次查询或旧资料超出算法范围时，与识别服务使用相同的默认值。 */
  if (!input && type == PILLOW_WIRE_QUERY_BASIC &&
    (err == ESP_ERR_NVS_NOT_FOUND ||
      (err == ESP_OK && (bytes != PILLOW_WIRE_BASIC_BYTES || !pillow_basic_valid(output)))))
  {
    pillow_basic_default(output);
    return PILLOW_WIRE_RESULT_OK;
  }
  if (!input && err == ESP_ERR_NVS_NOT_FOUND)
  {
    return PILLOW_WIRE_RESULT_NOT_READY;
  }
  if (err != ESP_OK || bytes != PILLOW_WIRE_BASIC_BYTES)
  {
    return PILLOW_WIRE_RESULT_STORAGE;
  }
  return PILLOW_WIRE_RESULT_OK;
}

/**
 * @brief 按请求序号返回同步动作的完成或失败结果。
 * @param[in] ctx 应答链路。
 * @param[in] cmd 原始命令。
 * @param[in] code 结果码。
 * @param[in] buf 附加数据。
 * @param[in] len 附加数据长度。
 * @return 无。
 */
static void finish(const cmd_link_t *ctx, uint8_t cmd, uint8_t code, const uint8_t *buf, size_t len)
{
  uint8_t payload[PILLOW_WIRE_RESULT_PREFIX_BYTES + 4 * (1 + 32)] = { cmd,
    PILLOW_WIRE_STAGE_COMPLETE, code, 0 }; /* 同步应答。 */
  if (code != PILLOW_WIRE_RESULT_OK)
  {
    payload[1] = PILLOW_WIRE_STAGE_FAILED;
  }
  if (len > sizeof(payload) - PILLOW_WIRE_RESULT_PREFIX_BYTES)
  {
    return;
  }
  if (len)
  {
    memcpy(payload + PILLOW_WIRE_RESULT_PREFIX_BYTES, buf, len);
  }
  ESP_LOGI("command", "seq=%02X cmd=%02X result=%u", ctx->seq, cmd, code);
  ctx->send(
    ctx->conn, ctx->seq, PILLOW_WIRE_CMD_RESULT, payload, PILLOW_WIRE_RESULT_PREFIX_BYTES + len);
}

/**
 * @brief 将 V2 目标或停止命令转换为统一请求。
 * @param[in] link 原链路及会话。
 * @param[in] cmd 解析后的命令。
 * @return 受理结果，实际完成由控制任务回报。
 */
static uint8_t submit_target(const cmd_link_t *link, const pillow_ble_command_t *cmd)
{
  pressure_target_request_t request = { .source = link->source,
    .session = link->session,
    .id = link->seq,
    .stop = cmd->cmd == PILLOW_WIRE_CMD_STOP }; /* 跨核副本。 */
  if (!request.stop)
  {
    for (unsigned i = 0; i < PILLOW_PRESSURE_CHANNEL_COUNT; ++i)
    {
      if (cmd->pressure_pa[i])
      {
        request.mask |= 1U << i;
        request.target_pa[i] = cmd->pressure_pa[i];
      }
    }
  }
  switch (boot_fill_set_targets(&request))
  {
  case ESP_OK:
    return PILLOW_WIRE_RESULT_OK;
  case ESP_ERR_INVALID_ARG:
    return PILLOW_WIRE_RESULT_INVALID_PARAMETER;
  case ESP_ERR_NO_MEM:
    return PILLOW_WIRE_RESULT_BUSY;
  default:
    return PILLOW_WIRE_RESULT_NOT_READY;
  }
}

/** @brief 各通信任务独立回收对应会话的结果，参数见头文件。 */
void command_poll_targets(const cmd_link_t *link)
{
  pressure_target_result_t result; /* 来源专属结果副本。 */
  for (unsigned i = 0; i < 16 && target_take_result(link->source, &result); ++i)
  {
    if (!link->send || result.session != link->session)
    {
      continue;
    }
    uint8_t data[PILLOW_WIRE_RESULT_PREFIX_BYTES] = { PILLOW_WIRE_CMD_SET_PRESSURE,
      PILLOW_WIRE_STAGE_FAILED, PILLOW_WIRE_RESULT_HARDWARE, 0 }; /* 未知异常保守返回失败。 */
    if (result.stop)
    {
      data[0] = PILLOW_WIRE_CMD_STOP;
    }
    if (!strcmp(result.status, "RUNNING") || !strcmp(result.status, "DONE"))
    {
      data[1] =
        !strcmp(result.status, "DONE") ? PILLOW_WIRE_STAGE_COMPLETE : PILLOW_WIRE_STAGE_RUNNING;
      data[2] = PILLOW_WIRE_RESULT_OK;
    }
    else if (!strcmp(result.status, "PREEMPTED"))
    {
      data[2] = PILLOW_WIRE_RESULT_CANCELLED;
    }
    else if (!strcmp(result.status, "TIMEOUT"))
    {
      data[2] = PILLOW_WIRE_RESULT_TIMEOUT;
    }
    else if (!strcmp(result.status, "STALE_DATA"))
    {
      data[2] = PILLOW_WIRE_RESULT_NOT_READY;
    }
    if (link->send(link->conn, result.id, PILLOW_WIRE_CMD_RESULT, data, sizeof(data)) != 0)
    {
      ESP_LOGW("command", "target reply failed source=%u seq=%u", (unsigned)link->source,
        (unsigned)result.id);
    }
  }
}

/** @brief 按命令分派动作，参数和调用约束见头文件。 */
void pillow_command_execute(const cmd_link_t *link, const pillow_ble_command_t *command)
{
  const uint8_t *data = link->data;     /* 原始业务数据。 */
  const size_t length = link->length;   /* 业务数据长度。 */
  const uint8_t cmd = command->cmd;     /* 已解码命令。 */
  uint8_t code = PILLOW_WIRE_RESULT_OK; /* 本次执行结果。 */
  if (cmd == PILLOW_WIRE_CMD_SET_NETWORK)
  {
    link->network(link->conn, link->seq, command);
    return;
  }
  if (cmd == PILLOW_WIRE_CMD_OTA_START && link->ota)
  {
    link->ota(link->seq, data, length);
    return;
  }
  link->send(link->conn, link->seq, PILLOW_WIRE_CMD_ACK, &cmd, PILLOW_WIRE_ACK_BYTES);
  switch (cmd)
  {
  case PILLOW_WIRE_CMD_SET_BASIC:
  case PILLOW_WIRE_CMD_SET_SLEEP:
    if (length != PILLOW_WIRE_BASIC_BYTES || !data ||
      (cmd == PILLOW_WIRE_CMD_SET_BASIC && !pillow_basic_valid(data)))
    {
      code = PILLOW_WIRE_RESULT_INVALID_PARAMETER;
      break;
    }
    code = settings_io(
      cmd == PILLOW_WIRE_CMD_SET_BASIC ? PILLOW_WIRE_QUERY_BASIC : PILLOW_WIRE_QUERY_SLEEP, data,
      NULL);
    break;
  case PILLOW_WIRE_CMD_SET_TIME:
  {
    struct timeval now = { .tv_sec = command->unix_time_seconds }; /* UTC 秒。 */
    if (settimeofday(&now, NULL) != 0)
    {
      code = PILLOW_WIRE_RESULT_HARDWARE;
    }
    break;
  }
  case PILLOW_WIRE_CMD_QUERY_SETTINGS:
  {
    uint8_t type = command->query_type; /* 起始类型。 */
    uint8_t last = type;                /* 结束类型。 */
    if (type == PILLOW_WIRE_QUERY_ALL)
    {
      type = PILLOW_WIRE_QUERY_BASIC;
      last = PILLOW_WIRE_QUERY_PRESSURE;
    }
    for (; type <= last; ++type)
    {
      uint8_t value[1 + PILLOW_WIRE_BASIC_BYTES] = { type }; /* 类型及已保存的设置。 */
      code = settings_io(type, NULL, value + 1);
      finish(link, cmd, code, value, code == PILLOW_WIRE_RESULT_OK ? sizeof(value) : 1);
    }
    return;
  }
  case PILLOW_WIRE_CMD_QUERY_PRESSURE:
  {
    uint8_t status[PILLOW_STATUS_BYTES]; /* 实测压力。 */
    if (pillow_read_status(status))
    {
      link->send(link->conn, link->seq, PILLOW_WIRE_CMD_PRESSURE, status, sizeof(status));
      return;
    }
    code = PILLOW_WIRE_RESULT_NOT_READY;
    break;
  }
  case PILLOW_WIRE_CMD_SET_REPORTING:
    link->report(command);
    break;
  case PILLOW_WIRE_CMD_QUERY_NETWORK:
  {
    uint8_t status[2]; /* Wi-Fi 和 MQTT 状态。 */
    pillow_mqtt_get_network_status(status);
    finish(link, cmd, code, status, sizeof(status));
    return;
  }
  case PILLOW_WIRE_CMD_QUERY_FAULTS:
  {
    uint8_t faults[FAULT_REPORT_QUERY_BYTES];  /* 当前调用独占故障快照。 */
    size_t bytes = fault_report_query(faults); /* 实际长度。 */
    if (bytes <= PILLOW_BLE_V2_DATA_MAX)
    {
      link->send(link->conn, link->seq, PILLOW_WIRE_CMD_RESULT, faults, bytes);
      return;
    }
    code = PILLOW_WIRE_RESULT_STORAGE;
    break;
  }
  case PILLOW_WIRE_CMD_QUERY_DEVICE:
  {
    uint8_t mac[6]; /* 与 MQTT 订阅主题使用相同的蓝牙接口 MAC。 */
    if (esp_read_mac(mac, ESP_MAC_BT) != ESP_OK)
    {
      code = PILLOW_WIRE_RESULT_HARDWARE;
      break;
    }
    char device_id[13]; /* 不含分隔符的十二位大写设备标识。 */
    snprintf(device_id, sizeof(device_id), "%02X%02X%02X%02X%02X%02X", (unsigned)mac[0],
      (unsigned)mac[1], (unsigned)mac[2], (unsigned)mac[3], (unsigned)mac[4], (unsigned)mac[5]);
    const char *fields[] = { device_id, PILLOW_DEVICE_MODEL, PILLOW_HW_VERSION_STRING,
      PILLOW_FW_VERSION_STRING }; /* 协议规定的四项 UTF-8 字符串，按查询字段顺序排列。 */
    uint8_t data[4 * (1 + 32)];   /* 每项最多三十二字节，前置一字节长度。 */
    size_t bytes = 0;             /* 已编码的数据字节数。 */
    for (unsigned i = 0; i < sizeof(fields) / sizeof(fields[0]); ++i)
    {
      size_t length = strlen(fields[i]); /* 当前字段长度，不包含字符串结束符。 */
      if (length == 0 || length > 32)
      {
        code = PILLOW_WIRE_RESULT_STORAGE;
        break;
      }
      data[bytes++] = (uint8_t)length;
      memcpy(data + bytes, fields[i], length);
      bytes += length;
    }
    if (code != PILLOW_WIRE_RESULT_OK)
    {
      break;
    }
    finish(link, cmd, code, data, bytes);
    return;
  }
  case PILLOW_WIRE_CMD_SET_PRESSURE:
  case PILLOW_WIRE_CMD_STOP:
    code = submit_target(link, command);
    if (code == PILLOW_WIRE_RESULT_OK)
    {
      const uint8_t accepted[] = { cmd, PILLOW_WIRE_STAGE_ACCEPTED, PILLOW_WIRE_RESULT_OK,
        0 }; /* 仅表示已入队。 */
      link->send(link->conn, link->seq, PILLOW_WIRE_CMD_RESULT, accepted, sizeof(accepted));
      return;
    }
    break;
  case PILLOW_WIRE_CMD_SET_MODE:
    /* 自动适应算法未接入，不能确认模式生效。 */
  default:
    code = PILLOW_WIRE_RESULT_UNSUPPORTED;
    break;
  }
  finish(link, cmd, code, NULL, 0);
}
