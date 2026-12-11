/**
 * @file protocol_parser.h
 * @brief 协议 parser接口声明。
 * @author zhang
 * @date 2026-12-08
 */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "pressure_data.h"
#include "pillow_protocol_defs.h"

typedef struct
{
  uint8_t cmd; /* cmd：命令。 */

  union
  {
    struct
    {
      uint8_t sex, height_cm, weight_kg; /* sex：sex；height_cm：高度 cm；weight_kg：weight kg。 */
    } basic;                             /* basic：basic。 */

    struct
    {
      uint8_t shoulder_width_cm, mattress_firmness,
        preferred_posture; /* shoulder_width_cm：shoulder 宽度 cm；mattress_firmness：mattress
                              firmness；preferred_posture：preferred 姿态。 */
    } sleep;               /* sleep：sleep。 */

    uint32_t unix_time_seconds; /* unix_time_seconds：unix 时间 seconds。 */
    uint8_t work_mode;          /* work_mode：work 模式。 */
    uint8_t query_type;         /* query_type：查询 类型。 */

    struct
    {
      uint8_t enabled;    /* enabled：启用标志。 */
      uint16_t period_ms; /* period_ms：周期 毫秒。 */
    } reporting;          /* reporting：报告。 */

    struct
    {
      char ssid[33];     /* ssid：ssid。 */
      char password[65]; /* password：密码。 */
      char server[256];  /* server：server。 */
      uint16_t port;     /* port：端口。 */
      /* Empty credentials explicitly configure empty values. */
      char mqtt_username[65]; /* mqtt_username：MQTT username。 */
      char mqtt_password[65]; /* mqtt_password：MQTT 密码。 */
    } network;                /* network：网络。 */

    uint16_t pressure_pa[PILLOW_PRESSURE_CHANNEL_COUNT]; /* pressure_pa：压力 帕。 */
  };
} pillow_ble_command_t;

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
  uint8_t cmd, const uint8_t *data, size_t length, pillow_ble_command_t *out);
/**
 * @brief 按协议规定的 CRC16 算法逐字节累计校验值，供通信帧生成和验证使用。
 * @param[in] data 数据。
 * @param[in] length 长度。
 * @return 返回 uint16_t 类型的计算或查询结果，具体取值见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
uint16_t pillow_protocol_crc16(const uint8_t *data, size_t length);

/**
 * @brief 生成BLE/MQTT共用HEX帧，包含大端长度及CRC。
 * @param[in] cmd 协议命令宏。
 * @param[in] data DATA载荷，长度为零时可为空。
 * @param[in] length DATA字节数。
 * @param[out] frame 输出帧缓冲区。
 * @param[in] capacity 输出容量。
 * @return 完整帧字节数；参数或容量无效返回零。
 * @note 仅封帧，不执行发送或改变链路状态。
 */
size_t pillow_protocol_encode(
  uint8_t cmd, const uint8_t *data, size_t length, uint8_t *frame, size_t capacity);
