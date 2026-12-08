/**
 * @file pillow_types.h
 * @brief types接口声明。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "sdkconfig.h"

#define PILLOW_MAX_ZONES 9 // 18
#define PILLOW_ZONE_COUNT CONFIG_PILLOW_ZONE_COUNT
#define PILLOW_ZONE_ALL UINT8_MAX

typedef enum
{
  PILLOW_QUALITY_INVALID = 0,
  PILLOW_QUALITY_VALID,
  PILLOW_QUALITY_STALE,
} pillow_quality_t;

typedef struct
{
  int32_t pressure_pa;      /* pressure_pa：压力 帕。 */
  int64_t timestamp_us;     /* timestamp_us：时间戳 微秒。 */
  pillow_quality_t quality; /* quality：质量。 */
  uint16_t error_code;      /* error_code：错误 代码。 */
} pillow_pressure_reading_t;

typedef struct
{
  uint32_t snapshot_id;                             /* snapshot_id：快照 标识。 */
  pillow_pressure_reading_t zone[PILLOW_MAX_ZONES]; /* zone：分区。 */
  uint32_t valid_mask;                              /* valid_mask：有效标志 位掩码。 */
  int64_t timestamp_us;                             /* timestamp_us：时间戳 微秒。 */
} pillow_sensor_snapshot_t;

typedef enum
{
  PILLOW_POSTURE_UNKNOWN = 0,
  PILLOW_POSTURE_SUPINE,
  PILLOW_POSTURE_LEFT_SIDE,
  PILLOW_POSTURE_RIGHT_SIDE,
  PILLOW_POSTURE_TRANSITION,
} pillow_posture_kind_t;

typedef struct
{
  pillow_posture_kind_t kind; /* kind：种类。 */
  uint8_t confidence_percent; /* confidence_percent：置信度 百分比。 */
  bool stable;                /* stable：稳定标志。 */
  int64_t timestamp_us;       /* timestamp_us：时间戳 微秒。 */
} pillow_posture_estimate_t;

typedef enum
{
  PILLOW_ACTUATOR_STOP = 0,
  PILLOW_ACTUATOR_INFLATE,
  PILLOW_ACTUATOR_DEFLATE,
  PILLOW_ACTUATOR_HOLD,
} pillow_actuator_action_t;

typedef struct
{
  uint32_t request_id;             /* request_id：请求 标识。 */
  uint8_t zone;                    /* zone：分区。 */
  pillow_actuator_action_t action; /* action：动作。 */
  int32_t target_pressure_pa;      /* Inflate >= target; deflate <= target. */
  uint32_t max_duration_ms;        /* Runtime limit, never successful completion. */
  int64_t deadline_us;             /* Absolute esp_timer deadline, includes queue wait. */
  uint8_t origin;                  /* origin：来源。 */
} pillow_actuator_request_t;

typedef enum
{
  PILLOW_ORIGIN_LOCAL = 0,
  PILLOW_ORIGIN_BLE,
  PILLOW_ORIGIN_WIFI,
  PILLOW_ORIGIN_AUTO,
} pillow_command_origin_t;

typedef enum
{
  PILLOW_MODE_MANUAL = 0,
  PILLOW_MODE_AUTO,
} pillow_control_mode_t;

typedef enum
{
  PILLOW_CONTROL_IDLE = 0,
  PILLOW_CONTROL_WAIT_RESULT,
  PILLOW_CONTROL_SETTLING,
  PILLOW_CONTROL_FAULT,
} pillow_control_state_t;

typedef enum
{
  PILLOW_COMMAND_ACTUATE = 0,
  PILLOW_COMMAND_SET_MODE,
} pillow_command_kind_t;

typedef struct
{
  pillow_command_kind_t kind;        /* kind：种类。 */
  pillow_command_origin_t origin;    /* origin：来源。 */
  uint32_t session_id;               /* session_id：会话 标识。 */
  uint32_t sequence;                 /* sequence：序号。 */
  int64_t expires_at_us;             /* expires_at_us：expires 时刻 微秒。 */
  pillow_control_mode_t mode;        /* mode：模式。 */
  pillow_actuator_request_t request; /* request：请求。 */
} pillow_app_command_t;

typedef enum
{
  PILLOW_RESULT_STARTED = 0,
  PILLOW_RESULT_COMPLETED,
  PILLOW_RESULT_REJECTED,
  PILLOW_RESULT_FAILED,
  PILLOW_RESULT_ABORTED,
} pillow_actuator_result_kind_t;

typedef struct
{
  pillow_actuator_request_t request;  /* request：请求。 */
  pillow_actuator_result_kind_t kind; /* kind：种类。 */
  esp_err_t error;                    /* error：错误。 */
  int64_t timestamp_us;               /* timestamp_us：时间戳 微秒。 */
} pillow_actuator_result_t;

typedef struct
{
  bool active;                       /* Software action state, not proof of pump motion. */
  bool feedback_valid;               /* feedback_valid：反馈 有效标志。 */
  bool pump_running;                 /* Meaningful only when feedback_valid is true. */
  uint32_t valve_bitmap;             /* valve_bitmap：阀 位图。 */
  pillow_actuator_request_t request; /* request：请求。 */
  int64_t started_at_us;             /* started_at_us：已启动 时刻 微秒。 */
  int64_t timeout_at_us;             /* timeout_at_us：超时 时刻 微秒。 */
  int64_t updated_at_us;             /* updated_at_us：updated 时刻 微秒。 */
} pillow_actuator_status_t;

typedef enum
{
  PILLOW_SAFETY_REJECT = 0,
  PILLOW_SAFETY_ALLOW,
} pillow_safety_decision_t;

typedef enum
{
  PILLOW_ERR_OK = 0x0000,
  PILLOW_ERR_I2C_TIMEOUT = 0x1001,
  PILLOW_ERR_SENSOR_MISSING = 0x1002,
  PILLOW_ERR_PRESSURE_RANGE = 0x1003,
  PILLOW_ERR_IMU_INVALID = 0x2000,
  PILLOW_ERR_ACTUATOR_COMM = 0x2001,
  PILLOW_ERR_VALVE_TIMEOUT = 0x2002,
  PILLOW_ERR_PUMP_TIMEOUT = 0x2003,
  PILLOW_ERR_OVERPRESSURE = 0x3001,
  PILLOW_ERR_NOT_READY = 0x3002,
  PILLOW_ERR_STALE_DATA = 0x3003,
  PILLOW_ERR_ACTION_DEADLINE = 0x3004,
  PILLOW_ERR_QUEUE_OVERFLOW = 0x4001,
  PILLOW_ERR_STARTUP = 0x4002,
  PILLOW_ERR_STORAGE = 0x5001,
} pillow_error_code_t;

typedef struct
{
  pillow_error_code_t code; /* code：代码。 */
  uint8_t zone;             /* zone：分区。 */
  int64_t timestamp_us;     /* timestamp_us：时间戳 微秒。 */
} pillow_fault_t;

typedef enum
{
  PILLOW_EVENT_APP_COMMAND = 0,
  PILLOW_EVENT_ACTUATOR_RESULT,
  PILLOW_EVENT_FAULT,
} pillow_event_kind_t;

typedef struct
{
  pillow_event_kind_t kind; /* kind：种类。 */
  int64_t timestamp_us;     /* timestamp_us：时间戳 微秒。 */

  union
  {
    pillow_app_command_t command;      /* command：命令。 */
    pillow_actuator_result_t actuator; /* actuator：执行器。 */
    pillow_fault_t fault;              /* fault：故障。 */
  } data;                              /* data：数据。 */
} pillow_control_event_t;

typedef enum
{
  PILLOW_LOG_BOOT = 0,
  PILLOW_LOG_SERVICE_INIT,
  PILLOW_LOG_SENSOR_STATUS,
  PILLOW_LOG_POSTURE,
  PILLOW_LOG_COMMAND,
  PILLOW_LOG_ACTION_REQUEST,
  PILLOW_LOG_ACTION_RESULT,
  PILLOW_LOG_FAULT,
  PILLOW_LOG_STOP,
  PILLOW_LOG_ALGORITHM,
} pillow_log_kind_t;

typedef struct
{
  uint32_t sequence;      /* sequence：序号。 */
  int64_t timestamp_us;   /* timestamp_us：时间戳 微秒。 */
  pillow_log_kind_t kind; /* kind：种类。 */
  int32_t code;           /* code：代码。 */
  uint32_t request_id;    /* request_id：请求 标识。 */
  uint32_t snapshot_id;   /* snapshot_id：快照 标识。 */
  uint32_t valid_mask;    /* valid_mask：有效标志 位掩码。 */
  uint8_t zone;           /* zone：分区。 */
  uint8_t action;         /* action：动作。 */
  uint8_t origin;         /* origin：来源。 */
  int32_t value;          /* Event-specific value; see producer. */
} pillow_log_record_t;
