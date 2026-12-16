/**
 * @file pillow_protocol_defs.h
 * @brief BLE/MQTT共用线协议常量，数值与现有协议保持一致。
 * @author zhang
 * @date 2026-12-10
 */
#pragma once

/* 置于system公共层，避免system故障报告反向依赖protocol产生组件循环。 */
#define PILLOW_WIRE_FRAME_MAGIC 0xA5           /* FRAME_MAGIC：协议固定值。 */
#define PILLOW_WIRE_FRAME_VERSION 0x01         /* FRAME_VERSION：协议固定值。 */
#define PILLOW_WIRE_FRAME_OVERHEAD 8           /* FRAME_OVERHEAD：协议固定值。 */
#define PILLOW_WIRE_FRAME_DATA_OFFSET 6        /* FRAME_DATA_OFFSET：协议固定值。 */
#define PILLOW_WIRE_FRAME_LENGTH_OFFSET 2      /* FRAME_LENGTH_OFFSET：协议固定值。 */
#define PILLOW_WIRE_FRAME_VERSION_OFFSET 4     /* FRAME_VERSION_OFFSET：协议固定值。 */
#define PILLOW_WIRE_FRAME_CMD_OFFSET 5         /* FRAME_CMD_OFFSET：协议固定值。 */
#define PILLOW_WIRE_FRAME_CRC_BYTES 2          /* FRAME_CRC_BYTES：协议固定值。 */
#define PILLOW_WIRE_FRAME_MAX_BYTES 494        /* FRAME_MAX_BYTES：协议固定值。 */
#define PILLOW_WIRE_RESULT_PREFIX_BYTES 4      /* RESULT_PREFIX_BYTES：协议固定值。 */
#define PILLOW_WIRE_FAULT_EVENT_BYTES 4        /* FAULT_EVENT_BYTES：协议固定值。 */
#define PILLOW_WIRE_FAULT_ENTRY_BYTES 3        /* FAULT_ENTRY_BYTES：协议固定值。 */
#define PILLOW_WIRE_FAULT_QUERY_PREFIX_BYTES 5 /* FAULT_QUERY_PREFIX_BYTES：协议固定值。 */
#define PILLOW_WIRE_CRC_INITIAL 0xFFFF         /* CRC_INITIAL：协议固定值。 */
#define PILLOW_WIRE_CRC_TOP_BIT 0x8000         /* CRC_TOP_BIT：协议固定值。 */
#define PILLOW_WIRE_CRC_POLYNOMIAL 0x1021      /* CRC_POLYNOMIAL：协议固定值。 */
#define PILLOW_WIRE_CMD_SET_BASIC 0x01         /* CMD_SET_BASIC：协议固定值。 */
#define PILLOW_WIRE_CMD_SET_SLEEP 0x02         /* CMD_SET_SLEEP：协议固定值。 */
#define PILLOW_WIRE_CMD_QUERY_PRESSURE 0x03    /* CMD_QUERY_PRESSURE：协议固定值。 */
#define PILLOW_WIRE_CMD_SET_TIME 0x04          /* CMD_SET_TIME：协议固定值。 */
#define PILLOW_WIRE_CMD_SET_NETWORK 0x05       /* CMD_SET_NETWORK：协议固定值。 */
#define PILLOW_WIRE_CMD_SET_PRESSURE 0x06      /* CMD_SET_PRESSURE：协议固定值。 */
#define PILLOW_WIRE_CMD_STOP 0x07              /* CMD_STOP：协议固定值。 */
#define PILLOW_WIRE_CMD_SET_MODE 0x08          /* CMD_SET_MODE：协议固定值。 */
#define PILLOW_WIRE_CMD_QUERY_SETTINGS 0x09    /* CMD_QUERY_SETTINGS：协议固定值。 */
#define PILLOW_WIRE_CMD_SET_REPORTING 0x0A     /* CMD_SET_REPORTING：协议固定值。 */
#define PILLOW_WIRE_CMD_QUERY_DEVICE 0x0B      /* CMD_QUERY_DEVICE：协议固定值。 */
#define PILLOW_WIRE_CMD_QUERY_NETWORK 0x0C     /* CMD_QUERY_NETWORK：协议固定值。 */
#define PILLOW_WIRE_CMD_RESERVED 0x0D          /* CMD_RESERVED：协议固定值。 */
#define PILLOW_WIRE_CMD_OTA_START 0x10         /* MQTT 云端升级。 */
#define PILLOW_WIRE_CMD_QUERY_FAULTS 0x0E      /* CMD_QUERY_FAULTS：协议固定值。 */
#define PILLOW_WIRE_CMD_ACK 0x80               /* CMD_ACK：协议固定值。 */
#define PILLOW_WIRE_CMD_PRESSURE 0x81          /* CMD_PRESSURE：协议固定值。 */
#define PILLOW_WIRE_CMD_REALTIME_PRESSURE 0x82 /* CMD_REALTIME_PRESSURE：协议固定值。 */
#define PILLOW_WIRE_CMD_ADJUSTMENT_STATUS 0x83 /* CMD_ADJUSTMENT_STATUS：协议固定值。 */
#define PILLOW_WIRE_CMD_RESULT 0x84            /* CMD_RESULT：协议固定值。 */
#define PILLOW_WIRE_CMD_FAULT_EVENT 0x85       /* CMD_FAULT_EVENT：协议固定值。 */
#define PILLOW_WIRE_STAGE_ACCEPTED 1           /* STAGE_ACCEPTED：协议固定值。 */
#define PILLOW_WIRE_STAGE_RUNNING 2            /* STAGE_RUNNING：协议固定值。 */
#define PILLOW_WIRE_STAGE_COMPLETE 3           /* STAGE_COMPLETE：协议固定值。 */
#define PILLOW_WIRE_STAGE_FAILED 4             /* STAGE_FAILED：协议固定值。 */
#define PILLOW_WIRE_RESULT_OK 0                /* RESULT_OK：协议固定值。 */
#define PILLOW_WIRE_RESULT_INVALID_PARAMETER 1 /* RESULT_INVALID_PARAMETER：协议固定值。 */
#define PILLOW_WIRE_RESULT_UNSUPPORTED 2       /* RESULT_UNSUPPORTED：协议固定值。 */
#define PILLOW_WIRE_RESULT_BUSY 3              /* RESULT_BUSY：协议固定值。 */
#define PILLOW_WIRE_RESULT_NOT_READY 4         /* RESULT_NOT_READY：协议固定值。 */
#define PILLOW_WIRE_RESULT_TIMEOUT 5           /* RESULT_TIMEOUT：协议固定值。 */
#define PILLOW_WIRE_RESULT_HARDWARE 6          /* RESULT_HARDWARE：协议固定值。 */
#define PILLOW_WIRE_RESULT_CANCELLED 7         /* RESULT_CANCELLED：协议固定值。 */
#define PILLOW_WIRE_RESULT_STORAGE 8           /* RESULT_STORAGE：协议固定值。 */
#define PILLOW_WIRE_QUERY_BASIC 1              /* QUERY_BASIC：协议固定值。 */
#define PILLOW_WIRE_QUERY_SLEEP 2              /* QUERY_SLEEP：协议固定值。 */
#define PILLOW_WIRE_QUERY_PRESSURE 3           /* QUERY_PRESSURE：协议固定值。 */
#define PILLOW_WIRE_NETWORK_DISCONNECTED 0     /* NETWORK_DISCONNECTED：协议固定值。 */
#define PILLOW_WIRE_NETWORK_CONNECTING 1       /* NETWORK_CONNECTING：协议固定值。 */
#define PILLOW_WIRE_NETWORK_CONNECTED 2        /* NETWORK_CONNECTED：协议固定值。 */
#define PILLOW_WIRE_NETWORK_FAILED 3           /* NETWORK_FAILED：协议固定值。 */
#define PILLOW_WIRE_QUERY_ALL 0xFF             /* QUERY_ALL：协议固定值。 */
#define PILLOW_WIRE_MODE_MANUAL 1              /* MODE_MANUAL：协议固定值。 */
#define PILLOW_WIRE_MODE_AUTO 2                /* MODE_AUTO：协议固定值。 */
#define PILLOW_WIRE_REPORT_DISABLED 0          /* REPORT_DISABLED：协议固定值。 */
#define PILLOW_WIRE_REPORT_ENABLED 1           /* REPORT_ENABLED：协议固定值。 */
#define PILLOW_WIRE_REPORT_MIN_MS 1000         /* REPORT_MIN_MS：协议固定值。 */
#define PILLOW_WIRE_REPORT_MAX_MS 60000        /* REPORT_MAX_MS：协议固定值。 */
#define PILLOW_WIRE_SEX_MALE 1                 /* SEX_MALE：协议固定值。 */
#define PILLOW_WIRE_SEX_FEMALE 2               /* SEX_FEMALE：协议固定值。 */
#define PILLOW_WIRE_MATTRESS_SOFT 1            /* MATTRESS_SOFT：协议固定值。 */
#define PILLOW_WIRE_MATTRESS_MEDIUM 2          /* MATTRESS_MEDIUM：协议固定值。 */
#define PILLOW_WIRE_MATTRESS_HARD 3            /* MATTRESS_HARD：协议固定值。 */
#define PILLOW_WIRE_POSTURE_SUPINE 1           /* POSTURE_SUPINE：协议固定值。 */
#define PILLOW_WIRE_POSTURE_SIDE 2             /* POSTURE_SIDE：协议固定值。 */

#define PILLOW_WIRE_ACK_BYTES 1                    /* 收到确认载荷长度。 */
#define PILLOW_WIRE_ADJUSTMENT_STATUS_BYTES 3      /* 当前调节状态载荷长度。 */
#define PILLOW_WIRE_PRESSURE_VALUE_BYTES 2         /* 单路压力值字节数。 */
#define PILLOW_WIRE_PRESSURE_STATUS_PREFIX_BYTES 1 /* 压力状态前缀。 */

#define PILLOW_WIRE_BASIC_BYTES 3               /* 用户基础信息载荷长度。 */
#define PILLOW_WIRE_SLEEP_BYTES 3               /* 睡眠参数载荷长度。 */
#define PILLOW_WIRE_TIME_BYTES 4                /* UNIX时间载荷长度。 */
#define PILLOW_WIRE_MODE_BYTES 1                /* 模式载荷长度。 */
#define PILLOW_WIRE_QUERY_TYPE_BYTES 1          /* 设置查询类型载荷长度。 */
#define PILLOW_WIRE_REPORT_CONFIG_BYTES 3       /* 实时上报配置长度。 */
#define PILLOW_WIRE_SSID_MAX_BYTES 32           /* SSID最大字节数。 */
#define PILLOW_WIRE_CREDENTIAL_MAX_BYTES 64     /* 密码和MQTT凭据最大字节数。 */
#define PILLOW_WIRE_SERVER_MAX_BYTES 255        /* 服务器地址最大字节数。 */
#define PILLOW_WIRE_REPORT_DISABLED_PERIOD_MS 0 /* 关闭上报时周期字段。 */
