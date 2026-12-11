/**
 * @file fault_report.h
 * @brief BLE/MQTT共用活动故障及变化事件，不执行硬件保护。
 * @author zhang
 * @date 2026-12-10
 */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "pillow_protocol_defs.h"

/* 协议uint16大端编码；预留项无生产者，不自行推断故障。 */
typedef enum
{
  REPORT_PRESSURE_SENSOR = 0x0001,       /* 气压传感器异常。 */
  REPORT_PRESSURE_STALE = 0x0002,        /* 气压数据过期。 */
  REPORT_OVERPRESSURE = 0x0003,          /* 气压超过安全上限（预留，阈值及保护待实现）。 */
  REPORT_ACTION_TIMEOUT = 0x0004,        /* 调节超时。 */
  REPORT_PUMP = 0x0005,                  /* 泵异常。 */
  REPORT_VALVE = 0x0006,                 /* 阀异常。 */
  REPORT_STORAGE = 0x0007,               /* 内部存储异常。 */
  REPORT_PUMP_HOT = 0x0008,              /* 泵过温。 */
  REPORT_VALVE_HOT = 0x0009,             /* 公共阀温度监测点过温，不能定位单阀。 */
  REPORT_PUMP_NTC_OPEN = 0x000a,         /* 泵NTC回路疑似开路。 */
  REPORT_PUMP_NTC_SHORT = 0x000b,        /* 泵NTC回路疑似短路。 */
  REPORT_VALVE_NTC_OPEN = 0x000c,        /* 公共阀NTC回路疑似开路。 */
  REPORT_VALVE_NTC_SHORT = 0x000d,       /* 公共阀NTC回路疑似短路。 */
  REPORT_PUMP_TEMP_RANGE = 0x000e,       /* 泵温度超出换算范围。 */
  REPORT_VALVE_TEMP_RANGE = 0x000f,      /* 阀温度超出换算范围。 */
  REPORT_PUMP_OVERCURRENT = 0x0010,      /* 泵过流。 */
  REPORT_VALVE_OVERCURRENT = 0x0011,     /* 阀过流（预留，检测及阈值待实现）。 */
  REPORT_PUMP_CURRENT_INVALID = 0x0012,  /* 泵电流采集无效。 */
  REPORT_VALVE_CURRENT_INVALID = 0x0013, /* 阀电流采集无效。 */
  REPORT_PUMP_TEMP_INVALID = 0x0014,     /* 泵温度采集无效。 */
  REPORT_VALVE_TEMP_INVALID = 0x0015,    /* 阀温度采集无效。 */
  REPORT_IMU = 0x0016,                   /* IMU异常。 */
  REPORT_NOT_READY = 0x0017,             /* 执行器未就绪或禁能。 */
  REPORT_QUEUE_OVERFLOW = 0x0018,        /* 队列溢出。 */
  REPORT_PUMP_FEEDBACK = 0x0019          /* 泵反馈异常或超时。 */
} fault_report_code_t;

/* 25个设备级键，另有5类故障各8个气囊键。 */
#define FAULT_REPORT_MAX_ACTIVE 65
/* 0x84固定前缀4字节、数量1字节、每条3字节。 */
#define FAULT_REPORT_QUERY_BYTES \
  (PILLOW_WIRE_FAULT_QUERY_PREFIX_BYTES + PILLOW_WIRE_FAULT_ENTRY_BYTES * FAULT_REPORT_MAX_ACTIVE)

typedef struct
{
  uint64_t next_sequence; /* 下一事件序号；0表示需要当前状态重同步。 */
  bool known[26][9];      /* 此链路已成功提交发送的故障状态，索引为码及协议通道。 */
} fault_report_stream_t;

/**
 * @brief 更新一个故障键，仅状态改变时记录发生或恢复事件。
 * @param[in] code 协议故障码。
 * @param[in] channel 00设备级，01～08气囊；其余拒绝。
 * @param[in] active 当前故障条件是否成立。
 * @return 无返回值。
 * @note 可跨核调用；不清除驱动锁存、不启动或关闭执行器。
 */
void fault_report_set(fault_report_code_t code, uint8_t channel, bool active);

/**
 * @brief 构造0x0E查询的0x84完整DATA，含完成结果前缀及活动集合。
 * @param[out] data 至少FAULT_REPORT_QUERY_BYTES字节的缓冲区。
 * @return 实际DATA长度。
 * @note 所有字段来自同一临界区快照，故障码为大端。
 */
size_t fault_report_query(uint8_t *data);

/**
 * @brief 取得某链路的下一条0x85 DATA并推进传入的游标副本。
 * @param[in,out] stream 链路独有游标；发送成功后才能提交此副本。
 * @param[out] data 四字节故障码、通道及发生/恢复状态。
 * @return true存在待发事件，false暂无变化。
 * @note 初连及环形历史溢出时重同步当前集合；不保证掉线历史逐条重放。
 */
bool fault_report_next(fault_report_stream_t *stream, uint8_t data[4]);

/** @brief 原子查询活动故障集合。 @return true表示至少一个故障。 */
bool fault_report_any_active(void);
