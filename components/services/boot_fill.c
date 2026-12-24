/**
 * @file boot_fill.c
 * @brief 启动 充气实现。
 * @author zhang
 * @date 2026-12-08
 */
#include "boot_fill.h"
#include "uart_acquisition.h"
#include "posture_service.h"
#ifdef PILLOW_ENABLE_ALGORITHM
#include "imu_service.h"

#include <string.h>
#endif
#include "fault_report.h"
#include "pressure_target.h"
#include "drv_pump.h"
#include "drv_valve.h"
#include "board_pressure.h"
#include "sensor_service.h"
#include "pressure_data.h"
#include "sdkconfig.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <inttypes.h>
#include <limits.h>
#include <stdio.h>

_Static_assert(PILLOW_PRESSURE_COUNT == 8, "Boot fill requires eight pressure channels");
_Static_assert(DRV_VALVE_CHANNEL_COUNT == 8, "Boot fill requires eight zone valves");
_Static_assert(PILLOW_BOOT_FILL_TARGET_PA > 0, "Positive pressure target required");
_Static_assert(PILLOW_BOOT_FILL_OFFSET_PA >= 0, "Inflation offset must not be negative");
_Static_assert(PILLOW_BOOT_FILL_OFFSET_PA <= INT32_MAX - PILLOW_BOOT_FILL_TARGET_PA,
  "Pressure target plus offset overflows");

static boot_fill_status_t s_status, s_published; /* s_status：状态；s_published：已发布快照。 */
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED; /* s_lock：锁。 */
static bool s_maintenance;          /* Cross-core maintenance latch, protected by s_lock. */
static esp_log_level_t s_adc_level; /* 维护结束时恢复进入维护前的ADC日志等级。 */
static esp_err_t s_maintenance_result = ESP_ERR_NOT_FINISHED; /* Owner acknowledgement. */
static TaskHandle_t s_owner;                                  /* s_owner：所有者。 */
static int64_t s_deadline_us, s_next_us,
  s_retry_us; /* s_deadline_us：截止时间 微秒；s_next_us：下次 微秒；s_retry_us：重试 微秒。 */
#if defined(PILLOW_ENABLE_ALGORITHM) && defined(BOARD_SHARED_BOOT_TEST)
static bool s_trace_active;    /* 当前支路正在调压。 */
static bool s_trace_ready;     /* 已取得首份稳定压力。 */
static int64_t s_trace_start;  /* 选通时间，单位微秒。 */
static int32_t s_trace_last;   /* 最近有效读数，可能处于脉冲中。 */
static int32_t s_trace_stable; /* 最近稳定复测压力。 */
static unsigned s_fill_count;  /* 成功下发的充气次数。 */
static unsigned s_vent_count;  /* 成功下发的泄气次数。 */
static int s_trace_ms;         /* 脉冲指令时长，单位毫秒。 */

/**
 * @brief 汇总当前支路的调压结果。
 * @param[in] result 完成状态或中止原因。
 */
static void log_auto_result(const char *result);
static uint32_t s_power_settle_ms; /* 启动供电等待不计入有效充气脉冲。 */
#endif
static uint32_t s_run_limit_ms; /* s_run_limit_ms：运行 限制 毫秒。 */
static bool s_pump_ready,
  s_valves_ready; /* s_pump_ready：泵 就绪标志；s_valves_ready：valves 就绪标志。 */

/**
 * @brief Latch maintenance without accessing hardware from another core.
 * @return None.
 */
void boot_fill_request_maintenance(void)
{
  /* 仅OTA服务串行请求维护，重复请求不得覆盖原日志等级。 */
  if (!boot_fill_maintenance_requested())
  {
    s_adc_level = esp_log_level_get("adc");
    esp_log_level_set("adc", ESP_LOG_NONE);
  }
  portENTER_CRITICAL(&s_lock);
  s_maintenance = true;
  s_maintenance_result = ESP_ERR_NOT_FINISHED;
  portEXIT_CRITICAL(&s_lock);
}

/**
 * @brief Copy maintenance state under the cross-core lock.
 * @return True while maintenance is requested.
 */
bool boot_fill_maintenance_requested(void)
{
  portENTER_CRITICAL(&s_lock);
  bool requested = s_maintenance; /* Consistent cross-core snapshot. */
  portEXIT_CRITICAL(&s_lock);
  return requested;
}

/**
 * @brief Copy shutdown acknowledgement.
 * @return Owner shutdown result or pending status.
 */
esp_err_t boot_fill_maintenance_status(void)
{
  portENTER_CRITICAL(&s_lock);
  esp_err_t result = s_maintenance_result; /* Shutdown result snapshot. */
  portEXIT_CRITICAL(&s_lock);
  return result;
}

/**
 * @brief Allow new requests after first-boot software self-test passes.
 * @return None.
 */
void boot_fill_release_maintenance(void)
{
  esp_log_level_set("adc", s_adc_level);
  portENTER_CRITICAL(&s_lock);
  s_maintenance = false;
  portEXIT_CRITICAL(&s_lock);
}

/**
 * @brief 在临界区内发布启动充气状态，供其他任务查询通道进度及故障结果。
 * @return 无返回值。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static void publish(void)
{
  portENTER_CRITICAL(&s_lock);
  s_published = s_status;
  portEXIT_CRITICAL(&s_lock);
}

/**
 * @brief 分别尝试停止已就绪的泵和关闭阀，保留关断错误，即使停泵失败仍尝试关阀。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t stop_outputs(void)
{
  /* Attempt BOTH even if the first operation fails. No expander readback
   * on S3: successful commands do not prove mechanical valve closure. */
  esp_err_t pump = ESP_OK;  /* pump：泵。 */
  esp_err_t valve = ESP_OK; /* valve：阀。 */
  if (s_pump_ready)
  {
    pump = drv_pump_stop();
  }
  if (s_valves_ready)
  {
    valve = drv_valve_all_off();
  }
  s_status.shutdown_error = pump;
  if (pump == ESP_OK)
  {
    s_status.shutdown_error = valve;
  }
  return s_status.shutdown_error;
}

/**
 * @brief 将启动充气置为故障并停止泵阀，安排后续关断重试，记录原因并发布状态。
 * @param[in] err 错误码。
 * @param[in] reason 原因。
 * @return 无返回值。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static void fail(esp_err_t err, const char *reason)
{
  if (err == ESP_ERR_TIMEOUT)
  {
    uint8_t channel = 0; /* 无法定位时报告设备级调节流程超时。 */
    if (s_status.channel < PILLOW_PRESSURE_COUNT)
    {
      channel = s_status.channel + 1;
    }
    fault_report_set(REPORT_ACTION_TIMEOUT, channel, true);
  }
#if defined(PILLOW_ENABLE_ALGORITHM) && defined(BOARD_SHARED_BOOT_TEST)
  posture_adjust_abort();
#endif
  s_status.state = BOOT_FILL_FAULT;
  s_status.error = err;
  (void)stop_outputs();
#if defined(PILLOW_ENABLE_ALGORITHM) && defined(BOARD_SHARED_BOOT_TEST)
  if (s_trace_active)
  {
    log_auto_result(reason);
  }
#endif
  s_retry_us = esp_timer_get_time() + 1000000;
  ESP_LOGE("boot_fill", "G%u aborted: %s error=%s shutdown=%s", (unsigned)s_status.channel + 1,
    reason, esp_err_to_name(err), esp_err_to_name(s_status.shutdown_error));
  publish();
}

/**
 * @brief 检查压力通道有效性、错误码和逻辑编号，校验采集与发布时刻均在允许龄期内。
 * @param[in] frame 帧。
 * @param[in] channel 通道。
 * @param[in] now 当前时间。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static bool fresh(const pillow_pressure_frame_t *frame, unsigned channel, int64_t now)
{
  const pillow_pressure_sample_t *sample = &frame->channel[channel];   /* sample：样本。 */
  int64_t max_age = (int64_t)CONFIG_PILLOW_SNAPSHOT_MAX_AGE_MS * 1000; /* max_age：最大 龄期。 */
  return (frame->valid_mask & (1U << channel)) && sample->valid && sample->error == PRESSURE_OK &&
    sample->logical_channel == channel && sample->acquired_us > 0 && sample->acquired_us <= now &&
    now - sample->acquired_us <= max_age && frame->published_us > 0 && frame->published_us <= now &&
    now - frame->published_us <= max_age;
}

/**
 * @brief 取零点修正后的未滤波压力与滤波压力的较大值，避免滤波滞后延迟停泵。
 * @param[in] sample 样本。
 * @return 返回 int32_t 类型的计算或查询结果，具体取值见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static int32_t control_pressure(const pillow_pressure_sample_t *sample)
{
  /* Use the larger of calibrated raw and filtered pressure so an IIR/median
   * lag does not keep the pump ON beyond the observed cutoff. */
  int64_t raw = (int64_t)sample->unfiltered_pa - sample->zero_offset_pa; /* raw：原始值。 */
  if (raw > INT32_MAX)
  {
    return INT32_MAX;
  }
  if (raw > sample->pressure_pa)
  {
    return (int32_t)raw;
  }
  return sample->pressure_pa;
}

/**
 * @brief 记录当前通道已跳过，推进通道索引并发布重新选路状态。
 * @return 无返回值。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static void advance_after_skip(void)
{
  s_status.skipped_mask |= 1U << s_status.channel;
  ++s_status.channel;
  s_status.state = BOOT_FILL_SELECT;
  publish();
}

/**
 * @brief 在 Core1 登记启动充气所有者，初始化并校验泵阀资格，建立等待压力数据的启动状态。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t boot_fill_init(void)
{
  if (s_owner || xPortGetCoreID() != 1)
  {
    return ESP_ERR_INVALID_STATE;
  }
  s_owner = xTaskGetCurrentTaskHandle();
  s_status = (boot_fill_status_t){ .state = BOOT_FILL_UNINITIALIZED };
  esp_err_t err = drv_pump_init(); /* err：错误码。 */
  drv_pump_status_t pump;          /* pump：泵。 */
  (void)drv_pump_get_status(&pump);
  if (err != ESP_OK)
  {
    /* Even partial real init may have acquired outputs; attempt shutdown. */
    s_pump_ready = pump.state == DRV_PUMP_FAULT;
    fail(err, "pump initialization");
    return err;
  }
  if (pump.state == DRV_PUMP_INHIBITED)
  {
    s_status.state = BOOT_FILL_INHIBITED;
    s_status.error = ESP_ERR_INVALID_STATE;
    publish();
    ESP_LOGW("boot_fill", "startup fill INHIBITED: hardware pump qualification missing");
    return ESP_OK;
  }
  s_pump_ready = pump.state == DRV_PUMP_STOPPED;
  if (!s_pump_ready)
  {
    fail(ESP_ERR_INVALID_STATE, "pump is not stopped");
    return ESP_ERR_INVALID_STATE;
  }
  err = drv_valve_init();
  drv_valve_status_t valve; /* valve：阀。 */
  (void)drv_valve_get_status(&valve);
  s_valves_ready = !valve.inhibited;
  if (err != ESP_OK || !valve.initialized || valve.inhibited)
  {
    fail(ESP_ERR_INVALID_STATE, "valve initialization or qualification");
    return ESP_ERR_INVALID_STATE;
  }
  drv_pump_config_t config; /* config：配置。 */
  err = drv_pump_get_config(&config);
  if (err != ESP_OK)
  {
    fail(err, "pump configuration");
    return err;
  }
  s_run_limit_ms = config.max_run_ms;
#if defined(PILLOW_ENABLE_ALGORITHM) && defined(BOARD_SHARED_BOOT_TEST)
  s_power_settle_ms = config.power_settle_ms;
#endif
  if (config.allow_unverified_test)
  {
    ESP_LOGW("boot_fill",
      "BRINGUP: unverified pump/valve enabled; PWM=%luHz deadtime=%luns ADC_skip=%d settle=%lums max_run=%lums; Boost_EN also enables auxiliary pump",
      (unsigned long)config.frequency_hz, (unsigned long)config.deadtime_ns,
      config.skip_adc_monitoring, (unsigned long)config.power_settle_ms,
      (unsigned long)config.max_run_ms);
  }
  if (s_run_limit_ms > PILLOW_BOOT_FILL_TIMEOUT_MS)
  {
    s_run_limit_ms = PILLOW_BOOT_FILL_TIMEOUT_MS;
  }
  if (s_run_limit_ms <= config.power_settle_ms)
  {
    fail(ESP_ERR_INVALID_ARG, "pump runtime limit");
    return ESP_ERR_INVALID_ARG;
  }
  err = stop_outputs();
  if (err != ESP_OK)
  {
    fail(err, "initial OFF");
    return err;
  }
  s_status.state = BOOT_FILL_WAIT;
#ifndef PILLOW_G1_CYCLE_TEST
  err = pressure_target_bind_owner();
  if (err != ESP_OK)
  {
    fail(err, "target owner binding");
    return err;
  }
#endif
  s_deadline_us = esp_timer_get_time() + (int64_t)PILLOW_BOOT_FILL_STARTUP_TIMEOUT_MS * 1000;
  publish();
#ifdef BOARD_SHARED_BOOT_TEST
  ESP_LOGI("boot_fill", "XS142 startup offset=%dPa settle=%dms", BOARD_BOOT_OFFSET_PA,
    BOARD_BAG_SETTLE_MS);
#elif defined(PILLOW_G1_CYCLE_TEST)
  ESP_LOGI("boot_fill", "G1 cycle 5000/1000/5000/500Pa, OFF 10s");
#else
  ESP_LOGI("boot_fill", "enabled zones target=%dPa offset=%dPa cutoff=%dPa; wait initial pressures",
    PILLOW_BOOT_FILL_TARGET_PA, PILLOW_BOOT_FILL_OFFSET_PA, PILLOW_BOOT_FILL_STOP_PA);
#endif
  return ESP_OK;
}

#ifdef PILLOW_G1_CYCLE_TEST
/**
 * @brief 在原执行器任务内循环充气、自然放气、充气和抽气。
 * @param[in] pump 当前泵状态。
 * @return 无返回值。
 * @note 每次关断后等待十秒，阀切换后仅使用新样本。
 */
static void cycle_poll(const drv_pump_status_t *pump)
{
  static unsigned step; /* 四个动作的循环序号。 */
  static const drv_valve_route_t routes[] = { DRV_VALVE_ROUTE_INFLATE, DRV_VALVE_ROUTE_VENT,
    DRV_VALVE_ROUTE_INFLATE, DRV_VALVE_ROUTE_EXTRACT };      /* 按测试顺序选择气路。 */
  const int32_t fill_pa = 5000;                              /* 两次充气的截止压力，单位 Pa。 */
  const int32_t targets[] = { fill_pa, 1000, fill_pa, 500 }; /* 各动作截止压力，单位 Pa。 */
  static const char *const names[] = { "fill", "vent", "fill", "extract" }; /* 日志动作名。 */
  pillow_pressure_frame_t frame;                                            /* 当前压力帧。 */
  esp_err_t err = sensor_service_get_pressure_frame(&frame);                /* 采集或控制结果。 */
  int64_t now = esp_timer_get_time();                                       /* 当前微秒时间。 */
  bool waiting = s_status.state == BOOT_FILL_WAIT;                          /* 首次等待有效采样。 */
  if (now >= s_deadline_us)
  {
    fail(ESP_ERR_TIMEOUT, "cycle phase timeout");
    return;
  }
  if (err != ESP_OK || !fresh(&frame, 0, now))
  {
    if (!waiting)
    {
      fail(ESP_ERR_INVALID_STATE, "cycle G1 stale");
    }
    return;
  }
  const pillow_pressure_sample_t *sample = &frame.channel[0]; /* U3 新鲜样本。 */
  bool active = s_status.state == BOOT_FILL_ACTIVE;           /* 当前泵已请求运行。 */
  if (active ? (pump->state != DRV_PUMP_STARTING && pump->state != DRV_PUMP_RUNNING) :
              (pump->state != DRV_PUMP_STOPPED || !pump->outputs_commanded_off))
  {
    fail(ESP_ERR_INVALID_STATE, "cycle pump mismatch");
    return;
  }
  if (waiting || s_status.state == BOOT_FILL_SETTLE)
  {
    if (waiting)
    {
      pillow_zero_status_t zero; /* 启动时等待调零完成。 */
      if (sensor_service_zero_status(&zero) != ESP_OK || zero.pending_mask)
      {
        return;
      }
    }
    else if (now < s_next_us || sample->acquired_us < s_next_us)
    {
      return;
    }
    err = drv_valve_select_route\(0, routes[step]);
    if (err != ESP_OK)
    {
      fail(err, "cycle route unavailable");
      return;
    }
    s_status.state = BOOT_FILL_VALVE_WAIT;
    s_next_us = esp_timer_get_time();
    s_deadline_us = s_next_us + (int64_t)(s_run_limit_ms + PILLOW_BOOT_FILL_SETTLE_MS) * 1000;
    ESP_LOGI("boot_fill", "G1 %s target=%ldPa", names[step], (long)targets[step]);
    publish();
    return;
  }
  drv_valve_status_t valve;               /* 核对当前物理阀命令。 */
  uint16_t expected = BOARD_INFLATE_MASK; /* 充气阀位图。 */
  if (routes[step] == DRV_VALVE_ROUTE_VENT)
  {
    expected = BOARD_VENT_MASK;
  }
  else if (routes[step] == DRV_VALVE_ROUTE_EXTRACT)
  {
    expected = BOARD_EXTRACT_MASK;
  }
  if (drv_valve_get_status(&valve) != ESP_OK || valve.faulted || valve.inhibited ||
    !valve.initialized || valve.commanded_mask != expected)
  {
    fail(ESP_ERR_INVALID_STATE, "cycle valve mismatch");
    return;
  }
  if (now < s_next_us || sample->acquired_us < s_next_us)
  {
    return;
  }
  int32_t pa = sample->unfiltered_pa - sample->zero_offset_pa; /* 放气使用实时校零压力。 */
  bool inflate = routes[step] == DRV_VALVE_ROUTE_INFLATE;      /* 充气按较大压力截止。 */
  if (inflate)
  {
    pa = control_pressure(sample);
  }
  /* 按当前调试要求移除抽气升压及充气上限检查，仍按抽气目标压力截止。 */
  if (inflate ? pa >= targets[step] : pa <= targets[step])
  {
    err = stop_outputs();
    if (err != ESP_OK)
    {
      fail(err, "cycle OFF failed");
      return;
    }
    s_next_us = esp_timer_get_time() + 10000000LL;
    s_deadline_us = s_next_us + (int64_t)PILLOW_BOOT_FILL_STARTUP_TIMEOUT_MS * 1000;
    s_status.state = BOOT_FILL_SETTLE;
    ESP_LOGI("boot_fill", "G1 %s stop=%ldPa OFF 10s", names[step], (long)pa);
    step = (step + 1U) % 4U;
    publish();
    return;
  }
  /* 放气开阀即检查截止值，仅启动泵需要等待阀稳定。 */
  if (!active && routes[step] != DRV_VALVE_ROUTE_VENT &&
    sample->acquired_us >= s_next_us + (int64_t)PILLOW_BOOT_FILL_SETTLE_MS * 1000)
  {
    err = drv_pump_run(s_run_limit_ms);
    if (err != ESP_OK)
    {
      fail(err, "cycle pump start");
      return;
    }
    s_status.state = BOOT_FILL_ACTIVE;
    ESP_LOGI("boot_fill",
      "G1 %s pump start requested, valve_mask=0x%03x, gpio_cmd_mask=0x%" PRIx64 ", pressure=%ldPa",
      names[step], (unsigned)valve.commanded_mask, valve.commanded_gpio_mask, (long)pa);
    publish();
  }
}
#endif

#ifdef BOARD_SHARED_BOOT_TEST
_Static_assert(BOARD_BAG_COUNT == 8, "Eight bag test log layout");
static pillow_sensor_snapshot_t s_upload; /* 仅执行器所有者写入，同一轮的八路未滤波校零值。 */
static uint32_t s_host_session;           /* 非零表示上位机独占本轮八路数据。 */
static bool s_scanning;                   /* 启动充气结束，允许进入轮询。 */
static pillow_pressure_frame_t s_bags;    /* s_lock 保护的算法分时测压缓存。 */
static const int32_t s_targets[BOARD_BAG_COUNT] = BOARD_BOOT_TARGETS_PA; /* 用户指定各路目标。 */
static int64_t s_closed_us;      /* 全关命令返回时刻，非机械关断确认。 */
static bool s_bag_sample_valid;  /* 当前选通期间是否已取得可比较的压力。 */
static int64_t s_selected_us;    /* 选通命令成功返回的单调时间。 */
static int64_t s_last_sample_us; /* 上次处理的转换触发时间，避免重复更新缓存。 */

#ifdef PILLOW_ENABLE_ALGORITHM
_Static_assert(IMU_HISTORY_CAPACITY == SA_IMU_SAMPLES_PER_FRAME, "IMU capacity mismatch");
static int64_t s_scan_start_us; /* 本轮接收新样本的时间下界。 */
static posture_frame_t s_round; /* 仅由执行器任务写入的当前轮快照。 */
static uint32_t s_round_mask;   /* 本轮取得稳定样本的气囊位图。 */

/**
 * @brief 在 G8 残压观察结束时提交整轮，缺路或三轴失效时丢弃本轮。
 */
static void finish_scan_round(void)
{
  ++s_round.round;
  qma6100_sample_t imu;               /* 轮末最新有效的三轴加速度。 */
  const uint32_t mask = s_round_mask; /* 先清零，防止缺路时沿用上一轮。 */
  s_round_mask = 0;
  const int64_t start_us = s_scan_start_us; /* 连续扫描从上一轮末笔之后开始。 */
  s_scan_start_us = 0;
  /* 先记录完整测压轮次，避免三轴数据失效时遗漏气压。 */
  static bool have_previous; /* 上一轮是否采齐八路。 */
  static long previous_g2;   /* 上一轮 G2 压力，单位 Pa。 */
  if (mask == (1U << BOARD_BAG_COUNT) - 1U)
  {
    const long g2 = (long)s_round.pa[1]; /* 本轮 G2 压力，单位 Pa。 */
    ESP_LOGI("bag_scan",
      "round=%lu G1=%ld G2=%ld G3=%ld G4=%ld G5=%ld G6=%ld G7=%ld G8=%ld Pa dG2=%+ldPa delta_valid=%d",
      (unsigned long)s_round.round, (long)s_round.pa[0], g2, (long)s_round.pa[2],
      (long)s_round.pa[3], (long)s_round.pa[4], (long)s_round.pa[5], (long)s_round.pa[6],
      (long)s_round.pa[7], have_previous ? g2 - previous_g2 : 0L, (int)have_previous);
    previous_g2 = g2;
    have_previous = true;
  }
  else
  {
    have_previous = false;
  }
  if (mask != (1U << BOARD_BAG_COUNT) - 1U || imu_service_get_sample(&imu) != ESP_OK ||
    !imu.valid || imu.acquired_us < s_selected_us)
  {
    ESP_LOGW("posture", "drop round=%lu mask=0x%lx or IMU stale", (unsigned long)s_round.round,
      (unsigned long)mask);
    return;
  }
  esp_err_t err = imu_service_get_batch(start_us, s_round.accel_g, SA_IMU_SAMPLES_PER_FRAME,
    &s_round.imu_count, &s_round.imu_us); /* 只提交完整且没有覆盖的时间窗口。 */
  if (err != ESP_OK)
  {
    ESP_LOGW(
      "posture", "drop round=%lu IMU batch=%s", (unsigned long)s_round.round, esp_err_to_name(err));
    return;
  }
  s_scan_start_us = s_round.imu_us + 1;
  s_round.end_us = esp_timer_get_time();
  if (s_round.end_us - s_round.acquired_us[0] >= 2LL * BOARD_BAG_COUNT * BOARD_SCAN_SLOT_MS * 1000)
  {
    return;
  }
  posture_service_submit(&s_round);
}
#endif

#ifdef PILLOW_ENABLE_ALGORITHM
typedef enum
{
  AUTO_IDLE,       /* 正常轮询测压。 */
  AUTO_SELECT,     /* 开始测量当前支路。 */
  AUTO_MEASURE,    /* 等待选通稳定或停机复测。 */
  AUTO_FILL,       /* 充气脉冲。 */
  AUTO_VENT,       /* 泄气脉冲。 */
  AUTO_STOP_SETTLE /* 超时或采集抢占后，仅等待同路复测。 */
} auto_phase_t;

static bool s_capture_cut;               /* 采集抢占已开始，完成停机复测前不得恢复充气。 */
static bool s_switch_pending;            /* 抢占复测期间即使用户取消，仍须恢复识别任务。 */
static bool s_manual_takeover;           /* 外部调压完成后从全新一轮恢复。 */
static auto_phase_t s_phase;             /* 仅由执行器任务推进。 */
static posture_request_t s_auto;         /* 本次完整建议。 */
static unsigned s_step;                  /* 算法优先序下标。 */
static int32_t s_delta[BOARD_BAG_COUNT]; /* 已复测的各路增量。 */
static int32_t s_before;                 /* 当前支路首次动作前的实测压力。 */
static bool s_moved;                     /* 本路是否已经执行过动作。 */
static int64_t s_pulse_end;              /* 本次脉冲最晚关断时间。 */

/**
 * @brief 汇总本路数据，避免使用上一支路的压力。
 * @param[in] result 完成状态或中止原因。
 */
static void log_auto_result(const char *result)
{
  const unsigned i = s_status.channel;            /* 本次支路索引。 */
  const long target = s_auto.result.target_pa[i]; /* 绝对目标压力。 */
  s_trace_active = false;
  ESP_LOGI("AUTO", "round=%lu G%u RESULT %s elapsed_ms=%ld target=%ld fill_count=%u vent_count=%u",
    (unsigned long)s_auto.round, i + 1, result,
    (long)((esp_timer_get_time() - s_trace_start) / 1000), target, s_fill_count, s_vent_count);
  if (s_trace_ready)
  {
    ESP_LOGI("AUTO", "round=%lu G%u before=%ld last=%ld stable=%ld applied=%+ld remain=%+ld Pa",
      (unsigned long)s_auto.round, i + 1, (long)s_before, (long)s_trace_last, (long)s_trace_stable,
      (long)(s_trace_stable - s_before), target - s_trace_stable);
  }
}

/**
 * @brief 检查整批目标和零基执行顺序，拒绝过期、重复或越界请求。
 * @param[in] now 当前单调时钟，单位微秒。
 * @return 整批均可执行时返回真。
 */
static bool auto_request_valid(int64_t now)
{
  unsigned seen = 0; /* 已检查的气囊位图。 */
  if (s_auto.round != s_round.round || now < s_auto.end_us ||
    now - s_auto.end_us >= (int64_t)BOARD_SCAN_DWELL_MS * BOARD_BAG_COUNT * 1000)
  {
    return false;
  }
  for (unsigned k = 0; k < BOARD_BAG_COUNT; ++k)
  {
    const unsigned i = s_auto.result.order[k]; /* 实际气囊编号。 */
    if (i >= BOARD_BAG_COUNT || (seen & (1U << i)))
    {
      return false;
    }
    seen |= 1U << i;
    const int32_t target = s_auto.result.target_pa[i]; /* 绝对目标压力。 */
    if (s_auto.result.adjust_pa[i] != 0 &&
      (target < PILLOW_TARGET_MIN_PA || target > PILLOW_TARGET_MAX_PA))
    {
      return false;
    }
  }
  return true;
}

/**
 * @brief 通过唯一泵阀所有者执行分时调压，停机稳定后再确认实测增量。
 * @param[in] pump 已完成驱动轮询的泵状态。
 * @return 已接管本轮控制时返回真。
 */
static bool auto_adjust_poll(const drv_pump_status_t *pump)
{
  if (s_phase == AUTO_IDLE)
  {
    if (!s_scanning || posture_request_get(&s_auto) != ESP_OK)
    {
      return false;
    }
    memset(s_delta, 0, sizeof(s_delta));
    if (!auto_request_valid(esp_timer_get_time()))
    {
      ESP_LOGW("bag", "reject adjustment round=%lu", (unsigned long)s_auto.round);
      posture_adjust_complete(s_delta);
      return false;
    }
    if (stop_outputs() != ESP_OK)
    {
      fail(ESP_ERR_INVALID_STATE, "auto isolation");
      return true;
    }
    s_scan_start_us = 0;
    s_round_mask = 0;
    portENTER_CRITICAL(&s_lock);
    s_bags.valid_mask = 0;
    portEXIT_CRITICAL(&s_lock);
    s_step = 0;
    s_phase = AUTO_SELECT;
  }
  if (s_phase == AUTO_SELECT)
  {
    if (s_capture_cut)
    {
      s_step = BOARD_BAG_COUNT;
    }
    while (s_step < BOARD_BAG_COUNT && !s_auto.result.adjust_pa[s_auto.result.order[s_step]])
    {
      ++s_step;
    }
    if (s_step == BOARD_BAG_COUNT)
    {
      posture_adjust_complete(s_delta);
      ++s_round.air_epoch;
      s_phase = AUTO_IDLE;
      s_capture_cut = false;
      s_status.channel = 0;
      s_status.state = BOOT_FILL_SELECT;
      publish();
      return true;
    }
    s_status.channel = s_auto.result.order[s_step];
    if (pump->state != DRV_PUMP_STOPPED ||
      drv_valve_select_route(s_status.channel, DRV_VALVE_ROUTE_INFLATE) != ESP_OK)
    {
      fail(ESP_ERR_INVALID_STATE, "auto select");
      return true;
    }
    s_trace_active = true;
    s_trace_ready = false;
    s_trace_start = esp_timer_get_time();
    s_fill_count = 0;
    s_vent_count = 0;
    s_moved = false;
    s_phase = AUTO_MEASURE;
    s_status.state = BOOT_FILL_VALVE_WAIT;
    s_next_us = esp_timer_get_time() + (int64_t)BOARD_BAG_SETTLE_MS * 1000;
    s_deadline_us = s_next_us + (int64_t)PILLOW_TARGET_TIMEOUT_MS * 1000;
    publish();
    return true;
  }
  const unsigned i = s_status.channel;   /* 当前唯一接通的支路。 */
  drv_valve_status_t valve;              /* 驱动发布的命令状态。 */
  uint16_t expected = BOARD_BAG_MASK(i); /* 测量时仅开支路。 */
  if (s_phase == AUTO_FILL)
  {
    expected |= DRV_VALVE_GV02_MASK;
  }
  if (s_phase == AUTO_VENT)
  {
    expected |= BOARD_RELEASE_MASK;
  }
  /* 充气允许处于启动或运行状态。 */
  const bool pumping = pump->state == DRV_PUMP_STARTING || pump->state == DRV_PUMP_RUNNING;
  if (drv_valve_get_status(&valve) != ESP_OK || !valve.initialized || valve.faulted ||
    valve.inhibited || valve.commanded_mask != expected || (s_phase == AUTO_FILL && !pumping) ||
    (s_phase != AUTO_FILL && pump->state != DRV_PUMP_STOPPED))
  {
    fail(ESP_ERR_INVALID_STATE, "auto route or pump");
    return true;
  }
  pillow_pressure_frame_t frame;                                   /* 八路共用主路 CH0。 */
  const esp_err_t err = sensor_service_get_pressure_frame(&frame); /* 压力读取结果。 */
  const int64_t now = esp_timer_get_time();                        /* 读取后的单调时钟。 */
  if (err != ESP_OK || !fresh(&frame, 0, now))
  {
    fail(ESP_ERR_INVALID_STATE, "auto stale pressure");
    return true;
  }
  const pillow_pressure_sample_t *sample = &frame.channel[0];        /* 主路转换结果。 */
  const int32_t pa = sample->unfiltered_pa - sample->zero_offset_pa; /* 校零实测值。 */
  const int32_t target = s_auto.result.target_pa[i];                 /* 算法给出的绝对压力。 */
  if (pa < BOARD_PRESSURE_MIN_PA || pa > BOARD_PRESSURE_MAX_PA)
  {
    fail(ESP_ERR_INVALID_STATE, "auto invalid pressure");
    return true;
  }
  s_trace_last = pa;
  const bool expired = now >= s_deadline_us; /* 本路到期后禁止再启动任何脉冲。 */
  if (s_phase == AUTO_FILL || s_phase == AUTO_VENT)
  {
    if (!s_capture_cut && !expired && now < s_pulse_end &&
      ((s_phase == AUTO_FILL && pa < target) || (s_phase == AUTO_VENT && pa > target)))
    {
      return true;
    }
    const bool filling = s_phase == AUTO_FILL; /* 停机后只关闭当前方向的公共阀。 */
    const drv_valve_route_t route =
      filling ? DRV_VALVE_ROUTE_INFLATE : DRV_VALVE_ROUTE_VENT; /* 脉冲方向。 */
    if ((filling && drv_pump_stop() != ESP_OK) || drv_valve_set_common(i, route, false) != ESP_OK)
    {
      fail(ESP_ERR_INVALID_STATE, "auto stop");
      return true;
    }
    s_phase = AUTO_MEASURE;
    s_status.state = BOOT_FILL_VALVE_WAIT;
    s_next_us = esp_timer_get_time() + (int64_t)PILLOW_TARGET_SETTLE_MS * 1000;
    ESP_LOGI("AUTO", "round=%lu G%u %s %s pulse_ms=%d pressure=%ld diff=%+ld stop_pa=%ld",
      (unsigned long)s_auto.round, i + 1, filling ? "FILL" : "VENT",
      s_trace_ms == PILLOW_TARGET_COARSE_PULSE_MS ? "coarse" : "fine", s_trace_ms,
      (long)s_trace_stable, (long)(target - s_trace_stable), (long)pa);
    publish();
    return true;
  }
  if ((expired || s_capture_cut) && s_phase != AUTO_STOP_SETTLE)
  {
    ESP_LOGW("AUTO", "round=%lu G%u %s target=%ldPa, stop batch and recheck",
      (unsigned long)s_auto.round, i + 1U, s_capture_cut ? "capture" : "timeout", (long)target);
    s_phase = AUTO_STOP_SETTLE;
    s_next_us = now + (int64_t)PILLOW_TARGET_SETTLE_MS * 1000;
  }
  if (sample->acquired_us < s_next_us)
  {
    return true;
  }
  if (s_phase == AUTO_STOP_SETTLE)
  {
    /* 目标超时或采集抢占允许恢复。关断、测压或路由异常仍交由故障保护处理。 */
    if (!pump->outputs_commanded_off || stop_outputs() != ESP_OK ||
      drv_valve_get_status(&valve) != ESP_OK || valve.commanded_mask != 0 || valve.faulted ||
      valve.inhibited)
    {
      fail(ESP_ERR_INVALID_STATE, "auto stop shutdown");
      return true;
    }
    s_trace_stable = pa;
    s_status.final_pa[i] = pa;
    if (s_moved && s_trace_ready)
    {
      s_delta[i] = pa - s_before;
    }
    log_auto_result(s_capture_cut ? "CAPTURE" : "TIMEOUT");
    /* 复用正常批次完成路径，未执行支路保持零增量，下一轮从 G1 开始。 */
    s_step = BOARD_BAG_COUNT;
    s_phase = AUTO_SELECT;
    ESP_LOGI("AUTO", "%s: resume scan from G1", s_capture_cut ? "capture" : "timeout recovery");
    return true;
  }
  const int32_t diff = target - pa; /* 停机稳定后的压力误差。 */
  s_trace_stable = pa;
  if (!s_trace_ready)
  {
    s_trace_ready = true;
    s_before = pa;
  }
  ESP_LOGI("AUTO", "round=%lu G%u %s current=%ld target=%ld diff=%+ld Pa",
    (unsigned long)s_auto.round, i + 1, s_moved ? "CHECK" : "START", (long)pa, (long)target,
    (long)diff);
  if (diff >= -PILLOW_TARGET_TOLERANCE_PA && diff <= PILLOW_TARGET_TOLERANCE_PA)
  {
    if (stop_outputs() != ESP_OK)
    {
      fail(ESP_ERR_INVALID_STATE, "auto close");
      return true;
    }
    if (s_moved)
    {
      s_delta[i] = pa - s_before;
    }
    s_status.final_pa[i] = pa;
    ESP_LOGI("bag", "auto G%u target=%ld measured=%ld applied=%ld", i + 1, (long)target, (long)pa,
      (long)s_delta[i]);
    log_auto_result("DONE");
    ++s_step;
    s_phase = AUTO_SELECT;
    return true;
  }
  s_moved = true;
  if (diff > 0)
  {
    if (drv_valve_enable_fill_b(i) != ESP_OK || drv_pump_run(s_run_limit_ms) != ESP_OK)
    {
      fail(ESP_ERR_INVALID_STATE, "auto fill");
      return true;
    }
    ++s_fill_count;
    s_phase = AUTO_FILL;
  }
  else
  {
    if (drv_valve_set_common(i, DRV_VALVE_ROUTE_VENT, true) != ESP_OK)
    {
      fail(ESP_ERR_INVALID_STATE, "auto vent");
      return true;
    }
    ++s_vent_count;
    s_phase = AUTO_VENT;
  }
  const int32_t magnitude = diff > 0 ? diff : -diff; /* 压力误差绝对值。 */
  const int pulse_ms = magnitude > PILLOW_TARGET_FINE_RANGE_PA ?
    PILLOW_TARGET_COARSE_PULSE_MS :
    PILLOW_TARGET_FINE_PULSE_MS; /* 沿用现有调压脉冲。 */
  s_trace_ms = pulse_ms;
  s_pulse_end = esp_timer_get_time() + (int64_t)pulse_ms * 1000;
  if (s_phase == AUTO_FILL)
  {
    s_pulse_end += (int64_t)s_power_settle_ms * 1000;
  }
  s_status.state = BOOT_FILL_ACTIVE;
  publish();
  return true;
}
#endif

/**
 * @brief 记录全关后新触发的主干采样，禁止将残压写入气囊缓存。
 * @param[in] pump 当前泵状态。
 * @return 观察完成且允许选通下一路时返回真。
 * @note 日志时间为转换开始相对全关命令返回的时间，不能证明阀已机械关闭。
 */
static bool main_trace_poll(const drv_pump_status_t *pump)
{
  drv_valve_status_t valve; /* 阀驱动命令状态。 */
  if (pump->state != DRV_PUMP_STOPPED || drv_valve_get_status(&valve) != ESP_OK ||
    !valve.initialized || valve.faulted || valve.inhibited || valve.commanded_mask != 0)
  {
    fail(ESP_ERR_INVALID_STATE, "main trace isolation");
    return false;
  }
  pillow_pressure_frame_t frame; /* 主干最新压力，不使用跨通道滤波值。 */
  const esp_err_t err = sensor_service_get_pressure_frame(&frame); /* 读取状态。 */
  const int64_t now = esp_timer_get_time();                        /* 当前单调时间。 */
  if (err != ESP_OK || !fresh(&frame, 0, now))
  {
    fail(ESP_ERR_INVALID_STATE, "main trace sensor stale");
    return false;
  }
  const unsigned i = s_status.channel;                        /* 刚断开的气囊索引。 */
  const pillow_pressure_sample_t *sample = &frame.channel[0]; /* U3 转换结果。 */
  if (sample->acquired_us > s_closed_us && sample->acquired_us > s_last_sample_us)
  {
    s_last_sample_us = sample->acquired_us;
    const long pa = sample->unfiltered_pa - sample->zero_offset_pa; /* 校零后的主干压力。 */
    const long elapsed = (long)((sample->acquired_us - s_closed_us) / 1000); /* 转换相对时间。 */
    if (s_bag_sample_valid)
    {
      const long before = s_status.final_pa[i]; /* 关阀前本次选通的最后有效读数。 */
      ESP_LOGI("MAIN_PRESS", "G%u before=%ldPa t=%ldms main=%ldPa delta=%+ldPa next=G%u", i + 1U,
        before, elapsed, pa, pa - before, (i + 1U) % BOARD_BAG_COUNT + 1U);
    }
    else
    {
      ESP_LOGW("MAIN_PRESS", "G%u before=NA t=%ldms main=%ldPa", i + 1U, elapsed, pa);
    }
  }
  if (now - s_closed_us < (int64_t)BOARD_MAIN_TRACE_MS * 1000)
  {
    return false;
  }
  if (s_last_sample_us <= s_closed_us)
  {
    ESP_LOGW("MAIN_PRESS", "G%u no fresh sample after close", i + 1U);
  }
  return true;
}

/**
 * @brief 顺序充气后循环切换气囊，按整轮发布八路稳定压力。
 * @param[in] pump 所有者轮询后的泵状态。
 * @return 无。
 * @note 仅由 Core1 执行，测量使用零点修正值，避免跨气囊滤波残留。
 */
static void bag_poll(const drv_pump_status_t *pump)
{
  int64_t now = esp_timer_get_time(); /* 单调时钟。 */
  if (s_status.state == BOOT_FILL_SETTLE)
  {
    if (now < s_next_us)
    {
      return;
    }
    /* 全关等待结束后推进支路，最后一路充完转入持续测压。 */
    if (s_status.channel + 1 < BOARD_BAG_COUNT)
    {
      ++s_status.channel;
    }
    else
    {
      s_status.channel = 0;
      s_scanning = true;
#ifdef PILLOW_ENABLE_ALGORITHM
      ESP_LOGI("prior", "START pose=supine frames=%u 等待占枕，保持仰卧", (unsigned)SA_LIB_FRAMES);
      if (s_status.filled_mask)
      {
        ++s_round.air_epoch;
      }
#endif
    }
    s_status.state = BOOT_FILL_SELECT;
  }
  if (s_status.state == BOOT_FILL_MAIN_TRACE && !main_trace_poll(pump))
  {
    return;
  }
  /* 默认直接换路，只有 BSP 开启残压诊断时才停留观察。 */
  if (s_scanning && now - s_selected_us >= (int64_t)BOARD_SCAN_DWELL_MS * 1000 &&
    (s_status.state == BOOT_FILL_VALVE_WAIT || s_status.state == BOOT_FILL_MAIN_TRACE))
  {
    if (BOARD_MAIN_TRACE_MS > 0 && s_status.state == BOOT_FILL_VALVE_WAIT)
    {
      if (pump->state != DRV_PUMP_STOPPED || drv_valve_all_off() != ESP_OK)
      {
        fail(ESP_ERR_INVALID_STATE, "main trace close");
        return;
      }
      s_closed_us = esp_timer_get_time();
      s_status.state = BOOT_FILL_MAIN_TRACE;
      publish();
      return;
    }
    if (s_status.channel + 1U == BOARD_BAG_COUNT)
    {
      /* 只有同轮八路均有效，才给串口任务投递一次，禁止跨轮拼接。 */
      if (s_host_session && s_upload.valid_mask == (1U << BOARD_BAG_COUNT) - 1U)
      {
        ++s_upload.snapshot_id;
        s_upload.timestamp_us = esp_timer_get_time();
        uart_acquisition_publish(&s_upload, 1);
        ESP_LOGI("bag_scan", "round=%lu G1=%ld G2=%ld G3=%ld G4=%ld G5=%ld G6=%ld G7=%ld G8=%ld Pa",
          (unsigned long)s_upload.snapshot_id, (long)s_upload.zone[0].pressure_pa,
          (long)s_upload.zone[1].pressure_pa, (long)s_upload.zone[2].pressure_pa,
          (long)s_upload.zone[3].pressure_pa, (long)s_upload.zone[4].pressure_pa,
          (long)s_upload.zone[5].pressure_pa, (long)s_upload.zone[6].pressure_pa,
          (long)s_upload.zone[7].pressure_pa);
      }
      else if (s_host_session)
      {
        ESP_LOGW(
          "bag_scan", "skip incomplete round mask=0x%02lx", (unsigned long)s_upload.valid_mask);
      }
#ifdef PILLOW_ENABLE_ALGORITHM
      if (!s_host_session)
      {
        finish_scan_round();
      }
#endif
    }
    s_status.channel = (s_status.channel + 1U) % BOARD_BAG_COUNT;
    s_status.state = BOOT_FILL_SELECT;
  }
  const unsigned i = s_status.channel;                       /* 当前支路。 */
  pillow_pressure_frame_t frame;                             /* 只读取 CH0。 */
  esp_err_t err = sensor_service_get_pressure_frame(&frame); /* 快照状态。 */
  now = esp_timer_get_time();
  bool valid = err == ESP_OK && fresh(&frame, 0, now); /* 主路压力有效性。 */
  if (s_status.state == BOOT_FILL_WAIT)
  {
    if (!valid)
    {
      if (now >= s_deadline_us)
      {
        fail(ESP_ERR_TIMEOUT, "main sensor startup");
      }
      return;
    }
    s_status.state = BOOT_FILL_SELECT;
  }
  if (!valid)
  {
    fail(ESP_ERR_INVALID_STATE, "main sensor stale");
    return;
  }
  if (s_status.state == BOOT_FILL_SELECT)
  {
    if (pump->state != DRV_PUMP_STOPPED ||
      drv_valve_select_route(i, DRV_VALVE_ROUTE_INFLATE) != ESP_OK)
    {
      fail(ESP_ERR_INVALID_STATE, "bag isolation");
      return;
    }
    if (s_scanning && i == 0)
    {
      s_upload.valid_mask = 0;
    }
    s_selected_us = esp_timer_get_time();
    s_bag_sample_valid = false;
#ifdef PILLOW_ENABLE_ALGORITHM
    if (s_scanning && !s_host_session && i == 0 && !s_scan_start_us)
    {
      s_scan_start_us = s_selected_us;
    }
#endif
    s_status.state = BOOT_FILL_VALVE_WAIT;
    s_next_us = s_selected_us + (int64_t)BOARD_BAG_SETTLE_MS * 1000;
    s_deadline_us = s_next_us + (int64_t)PILLOW_BOOT_FILL_TIMEOUT_MS * 1000;
    /* 暂停轮询日志，保留启动充气诊断。 */
    if (!s_scanning)
    {
      ESP_LOGI("bag", "G%u SELECT measure only, pump=0 A=0 B=0 ZV01=0", i + 1);
    }
    publish();
    return;
  }
  if (now >= s_deadline_us)
  {
    fail(ESP_ERR_TIMEOUT, "bag adjustment");
    return;
  }
  const bool active = s_status.state == BOOT_FILL_ACTIVE; /* 当前是否正在充气。 */
  uint16_t expected = BOARD_BAG_MASK(i);                  /* 测压时只开支路。 */
  if (active)
  {
    expected |= DRV_VALVE_GV02_MASK;
  }
  drv_valve_status_t valve; /* 驱动命令状态，不能证明机械动作。 */
  if (drv_valve_get_status(&valve) != ESP_OK || !valve.initialized || valve.faulted ||
    valve.inhibited || valve.commanded_mask != expected ||
    (active && pump->state != DRV_PUMP_STARTING && pump->state != DRV_PUMP_RUNNING) ||
    (!active && pump->state != DRV_PUMP_STOPPED))
  {
    fail(ESP_ERR_INVALID_STATE, "bag route or pump fault");
    return;
  }
  const pillow_pressure_sample_t *sample = &frame.channel[0];        /* 主路的唯一测点。 */
  const int32_t pa = sample->unfiltered_pa - sample->zero_offset_pa; /* 未滤波校零压力。 */
  if (s_scanning)
  {
    /* 排除选通前的转换和重复样本，稳定等待结束后才更新算法缓存。 */
    if (sample->acquired_us < s_selected_us || sample->acquired_us == s_last_sample_us)
    {
      return;
    }
    s_last_sample_us = sample->acquired_us;
  }
  if (now < s_next_us || sample->acquired_us < s_next_us)
  {
    return;
  }
  if (!s_scanning && s_status.state == BOOT_FILL_VALVE_WAIT)
  {
    s_status.initial_pa[i] = pa;
  }
  s_status.final_pa[i] = pa;
  if (s_scanning)
  {
    portENTER_CRITICAL(&s_lock);
    s_upload.valid_mask &= ~(1U << i);
    if (pa >= BOARD_PRESSURE_MIN_PA && pa <= BOARD_PRESSURE_MAX_PA)
    {
      s_upload.zone[i].pressure_pa = pa;
      s_upload.zone[i].timestamp_us = sample->acquired_us;
      s_upload.zone[i].quality = PILLOW_QUALITY_VALID;
      s_upload.zone[i].error_code = PILLOW_ERR_OK;
      s_upload.valid_mask |= 1U << i;
    }
    s_bag_sample_valid = true;
    s_bags.channel[i] = *sample;
    s_bags.channel[i].logical_channel = i;
    s_bags.channel[i].pressure_pa = pa;
    s_bags.valid_mask |= 1U << i;
    s_bags.published_us = esp_timer_get_time();
    ++s_bags.sequence;
    portEXIT_CRITICAL(&s_lock);
#ifdef PILLOW_ENABLE_ALGORITHM
    if (s_host_session)
    {
      publish();
      return;
    }
    /* 本轮只采用该路最后一份稳定样本。 */
    s_round.pa[i] = pa;
    s_round.acquired_us[i] = sample->acquired_us;
    s_round_mask &= ~(1U << i);
    if (pa >= BOARD_PRESSURE_MIN_PA && pa <= BOARD_PRESSURE_MAX_PA)
    {
      s_round_mask |= 1U << i;
    }
#endif
    publish();
    return;
  }
  const bool skip = !active && pa >= s_targets[i]; /* 未充气时达到目标即跳过。 */
  if (skip || (active && pa >= s_targets[i] + BOARD_BOOT_OFFSET_PA))
  {
    if (stop_outputs() != ESP_OK)
    {
      fail(ESP_ERR_INVALID_STATE, "bag shutdown");
      return;
    }
    if (skip)
    {
      s_status.skipped_mask |= 1U << i;
    }
    else
    {
      s_status.filled_mask |= 1U << i;
    }
    s_status.state = BOOT_FILL_SETTLE;
    s_next_us = esp_timer_get_time();
    if (i + 1U == BOARD_BAG_COUNT)
    {
#ifdef PILLOW_ENABLE_ALGORITHM
      /* 替代原来的扫描延时，不叠加等待。所有支路跳过也走此路径。 */
      s_next_us += (int64_t)BOARD_PRIOR_START_DELAY_MS * 1000;
      ESP_LOGI("prior", "BOOT_DONE filled=0x%02x skipped=0x%02x wait_ms=%u 请仰卧并保持静止",
        (unsigned)s_status.filled_mask, (unsigned)s_status.skipped_mask,
        (unsigned)BOARD_PRIOR_START_DELAY_MS);
#else
      s_next_us += (int64_t)BOARD_SCAN_START_DELAY_MS * 1000;
#endif
    }
    ESP_LOGI("bag", "G%u %s pressure=%ldPa target=%ldPa cutoff=%ldPa", i + 1,
      skip ? "SKIP" : "STOP", (long)pa, (long)s_targets[i],
      (long)(s_targets[i] + BOARD_BOOT_OFFSET_PA));
    publish();
    return;
  }
  if (!active)
  {
    err = drv_valve_enable_fill_b(i);
    if (err == ESP_OK)
    {
      err = drv_pump_run(s_run_limit_ms);
    }
    if (err != ESP_OK)
    {
      fail(err, "bag start");
      return;
    }
    s_status.state = BOOT_FILL_ACTIVE;
    s_next_us = esp_timer_get_time();
    publish();
  }
}
#endif

/**
 * @brief 优先执行串口目标充放气，未接管时推进八路上电充气、停泵复测及故障关断重试。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void boot_fill_poll(void)
{
  if (!s_owner || s_owner != xTaskGetCurrentTaskHandle())
  {
    return;
  }
  if (boot_fill_maintenance_requested())
  {
#if defined(PILLOW_ENABLE_ALGORITHM) && defined(BOARD_SHARED_BOOT_TEST)
    posture_adjust_abort();
#endif
    pressure_target_cancel_for_maintenance();
    esp_err_t result = stop_outputs(); /* Shutdown by the existing hardware owner. */
#if defined(PILLOW_ENABLE_ALGORITHM) && defined(BOARD_SHARED_BOOT_TEST)
    if (s_trace_active)
    {
      log_auto_result("maintenance");
    }
#endif
    drv_pump_status_t pump;   /* 泵驱动发布的停机状态。 */
    drv_valve_status_t valve; /* 阀驱动发布的关断命令掩码。 */
    if (result == ESP_OK &&
      (!s_pump_ready || !s_valves_ready || drv_pump_get_status(&pump) != ESP_OK ||
        !pump.outputs_commanded_off || pump.state != DRV_PUMP_STOPPED ||
        drv_valve_get_status(&valve) != ESP_OK || !valve.initialized || valve.faulted ||
        valve.commanded_mask != 0))
    {
      result = ESP_ERR_INVALID_STATE;
    }
    /* Keep inhibited state intact so repeated polls retain its qualification. */
    if (s_status.state != BOOT_FILL_INHIBITED)
    {
      s_status.state = BOOT_FILL_DONE;
    }
    portENTER_CRITICAL(&s_lock);
    s_maintenance_result = result;
    portEXIT_CRITICAL(&s_lock);
    publish();
    return;
  }
  int64_t now = esp_timer_get_time();  /* now：当前时间。 */
  bool taken = pressure_target_poll(); /* 显式调压命令优先，完成后允许重新采样。 */
#ifdef BOARD_SHARED_BOOT_TEST
  if (taken && pressure_target_sampling_state() == 1)
  {
    taken = false;
    if (!s_scanning && s_status.state != BOOT_FILL_FAULT && s_status.state != BOOT_FILL_INHIBITED)
    {
      s_scanning = true;
      s_status.channel = 0;
      s_status.state = BOOT_FILL_SELECT;
      publish();
    }
  }
#endif
  if (taken)
  {
#ifdef BOARD_SHARED_BOOT_TEST
#ifdef PILLOW_ENABLE_ALGORITHM
    /* 外部目标已接管泵阀，取消旧建议，不能在手动调压后继续旧脉冲。 */
    s_switch_pending = false;
    s_manual_takeover = true;
    (void)posture_service_pause(true);
    if (s_phase != AUTO_IDLE)
    {
      posture_adjust_complete(s_delta);
      s_phase = AUTO_IDLE;
      s_capture_cut = false;
      s_trace_active = false;
    }
#endif
    s_host_session = 0;
    s_scanning = false;
    if (s_status.state == BOOT_FILL_MAIN_TRACE)
    {
      /* 外部调压已打断隔离期，恢复扫描时从首路重新选通。 */
      s_status.channel = 0;
      s_status.state = BOOT_FILL_SELECT;
    }
    portENTER_CRITICAL(&s_lock);
    s_bags.valid_mask = 0;
#ifdef PILLOW_ENABLE_ALGORITHM
    s_scan_start_us = 0;
    s_round_mask = 0;
    ++s_round.air_epoch;
#endif
    portEXIT_CRITICAL(&s_lock);
#endif
    return;
  }
  if (s_status.state == BOOT_FILL_INHIBITED || s_status.state == BOOT_FILL_DONE ||
    s_status.state == BOOT_FILL_UNINITIALIZED)
  {
    return;
  }
  if (s_status.state == BOOT_FILL_FAULT)
  {
    if (now >= s_retry_us)
    {
      (void)stop_outputs();
      s_retry_us = now + 1000000;
      publish();
    }
    return;
  }
  /* Existing pump owner must still poll during STARTING/RUNNING. A pump
   * fault wins over pressure-target completion; never silently clear it. */
  esp_err_t err = drv_pump_poll(); /* err：错误码。 */
  drv_pump_status_t pump;          /* 本轮泵状态。 */
  if (err != ESP_OK || drv_pump_get_status(&pump) != ESP_OK || pump.state == DRV_PUMP_FAULT ||
    pump.state == DRV_PUMP_INHIBITED)
  {
    fail(ESP_ERR_INVALID_STATE, "pump monitoring fault");
    return;
  }
  if (board_power_inhibited())
  {
    fail(ESP_ERR_INVALID_STATE, "power permission revoked");
    return;
  }
#ifdef BOARD_SHARED_BOOT_TEST
  const uint32_t session = uart_acquisition_session(); /* 本次轮询的上位机会话。 */
  if (s_status.state == BOOT_FILL_SETTLE && s_status.channel + 1U == BOARD_BAG_COUNT)
  {
#ifdef PILLOW_ENABLE_ALGORITHM
    /* 采集请求只需满足原扫描等待，无需等待仰卧先验倒计时。 */
    if (session &&
      now >= s_next_us - (int64_t)BOARD_PRIOR_START_DELAY_MS * 1000 +
          (int64_t)BOARD_SCAN_START_DELAY_MS * 1000)
#else
    if (now >= s_next_us)
#endif
    {
      s_scanning = true;
      s_status.channel = 0;
      s_status.state = BOOT_FILL_SELECT;
      publish();
    }
  }
#ifdef PILLOW_ENABLE_ALGORITHM
  if (s_manual_takeover)
  {
    if (!posture_service_pause(true))
    {
      return;
    }
    s_manual_takeover = false;
    if (!session)
    {
      (void)posture_service_pause(false);
    }
  }
#endif
  bool switching = session != s_host_session; /* 到达模式切换边界。 */
#ifdef PILLOW_ENABLE_ALGORITHM
  switching = switching || s_switch_pending;
#endif
  if (s_scanning && switching)
  {
#ifdef PILLOW_ENABLE_ALGORITHM
    if (s_phase != AUTO_IDLE)
    {
      /* 正在调压时复用停泵、同路复测和实际增量交接流程。 */
      s_switch_pending = true;
      s_capture_cut = true;
      (void)posture_service_pause(true);
      (void)auto_adjust_poll(&pump);
      return;
    }
    if (!posture_service_pause(session != 0))
    {
      return;
    }
    s_switch_pending = false;
    s_scan_start_us = 0;
    s_round_mask = 0;
#endif
    if (stop_outputs() != ESP_OK)
    {
      fail(ESP_ERR_INVALID_STATE, "capture isolation");
      return;
    }
    s_host_session = session;
    s_status.channel = 0;
    s_status.state = BOOT_FILL_SELECT;
    s_upload.valid_mask = 0;
    publish();
    ESP_LOGI("bag_scan", "capture session=%lu", (unsigned long)session);
  }
#ifdef PILLOW_ENABLE_ALGORITHM
  if (!s_host_session && auto_adjust_poll(&pump))
  {
    return;
  }
#else
  if (s_scanning && !s_host_session)
  {
    return;
  }
#endif
  bag_poll(&pump);
  return;
#elif defined(PILLOW_G1_CYCLE_TEST)
  cycle_poll(&pump);
  return;
#endif
  if (s_status.state == BOOT_FILL_ACTIVE && pump.state != DRV_PUMP_STARTING &&
    pump.state != DRV_PUMP_RUNNING)
  {
    fail(ESP_ERR_INVALID_STATE, "pump unexpectedly stopped");
    return;
  }
  if (s_status.state == BOOT_FILL_ACTIVE || s_status.state == BOOT_FILL_VALVE_WAIT)
  {
    drv_valve_status_t valve; /* valve：阀。 */
    (void)drv_valve_get_status(&valve);
#ifdef BOARD_USE_XS142
    uint16_t expected = BOARD_INFLATE_MASK; /* 仅 K2 开启。 */
#else
    uint16_t expected = DRV_VALVE_GV01_MASK | (1U << s_status.channel); /* 原八路阀组。 */
#endif
    if (valve.faulted || !valve.initialized || valve.inhibited || valve.commanded_mask != expected)
    {
      fail(ESP_ERR_INVALID_STATE, "valve route command mismatch");
      return;
    }
  }
  pillow_pressure_frame_t frame = { 0 }; /* frame：帧。 */
  err = sensor_service_get_pressure_frame(&frame);
  now = esp_timer_get_time();
  if (s_status.state == BOOT_FILL_WAIT)
  {
    if (now >= s_deadline_us)
    {
      fail(ESP_ERR_TIMEOUT, "initial pressure data timeout");
      return;
    }
    pillow_zero_status_t zero = { 0 }; /* zero：零点。 */
    if (sensor_service_zero_status(&zero) != ESP_OK || zero.pending_mask)
    {
      return;
    }
    bool ready = err == ESP_OK; /* ready：就绪标志。 */
    for (unsigned i = 0; ready && i < BOARD_ZONE_COUNT; ++i)
    {
      ready = fresh(&frame, i, now);
    }
    if (!ready)
    {
      return;
    }
    /* Match C3: snapshot all skip decisions before opening ANY valve. */
    for (unsigned i = 0; i < BOARD_ZONE_COUNT; ++i)
    {
      int32_t pressure = control_pressure(&frame.channel[i]); /* pressure：压力。 */
      s_status.initial_pa[i] = pressure;
      if (pressure >= PILLOW_BOOT_FILL_TARGET_PA)
      {
        s_status.skipped_mask |= 1U << i;
      }
    }
    s_status.state = BOOT_FILL_SELECT;
  }
  if (err != ESP_OK)
  {
    fail(err, "pressure snapshot unavailable");
    return;
  }
  if (s_status.state == BOOT_FILL_SETTLE || s_status.state == BOOT_FILL_FINAL_SAMPLE)
  {
    if (now >= s_deadline_us)
    {
      fail(ESP_ERR_TIMEOUT, "post-stop pressure timeout");
      return;
    }
    if (now < s_next_us)
    {
      return;
    }
    unsigned first = 0;              /* first：首个。 */
    unsigned end = BOARD_ZONE_COUNT; /* end：结束。 */
    if (s_status.state == BOOT_FILL_SETTLE)
    {
      first = s_status.channel;
      end = first + 1;
    }
    for (unsigned i = first; i < end; ++i)
    {
      if (!fresh(&frame, i, now) || frame.channel[i].acquired_us < s_next_us)
      {
        return;
      }
      s_status.final_pa[i] = frame.channel[i].pressure_pa;
    }
    if (s_status.state == BOOT_FILL_FINAL_SAMPLE)
    {
      s_status.state = BOOT_FILL_DONE;
      ESP_LOGI("boot_fill", "enabled zones complete: filled=0x%02x skipped=0x%02x; pump/valves OFF",
        s_status.filled_mask, s_status.skipped_mask);
    }
    else
    {
      ++s_status.channel;
      s_status.state = BOOT_FILL_SELECT;
    }
    publish();
    return;
  }
  if (s_status.state == BOOT_FILL_SELECT)
  {
    while (s_status.channel < BOARD_ZONE_COUNT)
    {
      unsigned channel = s_status.channel; /* channel：通道。 */
      if (s_status.skipped_mask & (1U << channel))
      {
        ++s_status.channel;
        continue;
      }
      if (!fresh(&frame, channel, now))
      {
        fail(ESP_ERR_INVALID_STATE, "next pressure invalid/stale");
        return;
      }
      if (control_pressure(&frame.channel[channel]) >= PILLOW_BOOT_FILL_TARGET_PA)
      {
        advance_after_skip();
        continue;
      }
      err = stop_outputs();
      if (err == ESP_OK)
      {
        err = drv_valve_select_inflate(channel);
      }
      if (err != ESP_OK)
      {
        fail(err, "select inflation route");
        return;
      }
      s_next_us = esp_timer_get_time() + (int64_t)PILLOW_BOOT_FILL_SETTLE_MS * 1000;
      s_status.state = BOOT_FILL_VALVE_WAIT;
      publish();
      return;
    }
    err = stop_outputs();
    if (err != ESP_OK)
    {
      fail(err, "final OFF");
      return;
    }
    s_next_us = esp_timer_get_time() + (int64_t)PILLOW_BOOT_FILL_POST_STOP_MS * 1000;
    s_deadline_us = s_next_us + (int64_t)PILLOW_BOOT_FILL_STARTUP_TIMEOUT_MS * 1000;
    s_status.state = BOOT_FILL_FINAL_SAMPLE;
    publish();
    return;
  }
  unsigned channel = s_status.channel; /* channel：通道。 */
  if (channel >= BOARD_ZONE_COUNT || !fresh(&frame, channel, now))
  {
    fail(ESP_ERR_INVALID_STATE, "current pressure invalid/stale");
    return;
  }
  int32_t pressure = control_pressure(&frame.channel[channel]); /* pressure：压力。 */
  if (s_status.state == BOOT_FILL_VALVE_WAIT)
  {
    if (now < s_next_us || frame.channel[channel].acquired_us < s_next_us)
    {
      /* Pump OFF during valve settling, but never leave a route open forever. */
      if (now >= s_next_us + (int64_t)PILLOW_BOOT_FILL_STARTUP_TIMEOUT_MS * 1000)
      {
        fail(ESP_ERR_TIMEOUT, "valve-settle pressure timeout");
      }
      return;
    }
    if (pressure >= PILLOW_BOOT_FILL_TARGET_PA)
    {
      err = stop_outputs();
      if (err != ESP_OK)
      {
        fail(err, "skip OFF");
        return;
      }
      advance_after_skip();
      return;
    }
    err = drv_pump_run(s_run_limit_ms);
    if (err != ESP_OK)
    {
      fail(err, "pump start");
      return;
    }
    s_status.state = BOOT_FILL_ACTIVE;
    ESP_LOGI("boot_fill", "G%u inflate from %ldPa to %dPa; inflate route selected", channel + 1,
      (long)pressure, PILLOW_BOOT_FILL_STOP_PA);
    publish();
    return;
  }
  if (s_status.state == BOOT_FILL_ACTIVE && pressure >= PILLOW_BOOT_FILL_STOP_PA)
  {
    err = stop_outputs();
    if (err != ESP_OK)
    {
      fail(err, "target reached but OFF failed");
      return;
    }
    s_status.filled_mask |= 1U << channel;
    s_status.state = BOOT_FILL_SETTLE;
    s_next_us = esp_timer_get_time() + (int64_t)PILLOW_BOOT_FILL_POST_STOP_MS * 1000;
    s_deadline_us = s_next_us + (int64_t)PILLOW_BOOT_FILL_STARTUP_TIMEOUT_MS * 1000;
    ESP_LOGI("boot_fill", "G%u reached %ldPa; pump OFF, valves LOW", channel + 1, (long)pressure);
    publish();
  }
}

/**
 * @brief 在临界区内复制启动充气状态快照，返回通道进度、压力记录及故障信息。
 * @param[out] out 输出。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t boot_fill_get_status(boot_fill_status_t *out)
{
  if (!out)
  {
    return ESP_ERR_INVALID_ARG;
  }
  portENTER_CRITICAL(&s_lock);
  *out = s_published;
  portEXIT_CRITICAL(&s_lock);
  return ESP_OK;
}

/**
 * @brief 检查启动充气阶段，仅在未初始化、禁能或已完成时允许零点校准。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool boot_fill_allows_zero_calibration(void)
{
#ifdef BOARD_SHARED_BOOT_TEST
  /* 主路持续切换带压气囊，不允许将其当作环境零点校准。 */
  return false;
#endif
  int target = pressure_target_sampling_state(); /* 已接管目标时以目标终态判定。 */
  if (target != -2)
  {
    return target == 1;
  }
  boot_fill_status_t status; /* status：状态。 */
  (void)boot_fill_get_status(&status);
  return status.state == BOOT_FILL_UNINITIALIZED || status.state == BOOT_FILL_INHIBITED ||
    status.state == BOOT_FILL_DONE;
}

/**
 * @brief 优先返回目标调压状态，否则将启动流程已发布状态映射为P1采样状态。
 * @return 1就绪，0忙，-1故障或禁能。
 * @note 仅跨核读取状态快照，不操作输出。
 */
int boot_fill_sampling_state(void)
{
  int target = pressure_target_sampling_state(); /* 目标接管状态。 */
  boot_fill_status_t status;                     /* 启动流程快照。 */
  (void)boot_fill_get_status(&status);
  if (status.state == BOOT_FILL_FAULT || status.state == BOOT_FILL_INHIBITED ||
    boot_fill_maintenance_requested())
  {
    return -1;
  }
  if (target != -2)
  {
    return target;
  }
  if (status.state == BOOT_FILL_DONE
#ifdef BOARD_SHARED_BOOT_TEST
    || ((status.filled_mask | status.skipped_mask) == 0xff)
#endif
  )
  {
    return 1;
  }
  return 0;
}

/**
 * @brief 复制八气囊分时测压缓存并逐路校验龄期。
 * @param[out] out 输出压力帧。
 * @param[in] max_age_ms 算法允许的最大龄期，必须大于零。
 * @return ESP_OK 全部有效，ESP_ERR_NOT_FINISHED 不完整或失效，其他为错误码。
 * @note 不操作阀门，八路时间不同；维护、故障或命令接管期间不用于算法决策。
 */
esp_err_t pillow_bag_pressures_get(pillow_pressure_frame_t *out, uint32_t max_age_ms)
{
  if (!out || !max_age_ms)
  {
    return ESP_ERR_INVALID_ARG;
  }
#ifdef BOARD_SHARED_BOOT_TEST
  boot_fill_status_t status; /* 同一时刻的启动状态。 */
  bool maintenance;          /* 同一时刻的维护状态。 */
  portENTER_CRITICAL(&s_lock);
  *out = s_bags;
  status = s_published;
  maintenance = s_maintenance;
  portEXIT_CRITICAL(&s_lock);
  const int64_t now = esp_timer_get_time(); /* 当前单调时间。 */
  for (unsigned i = 0; i < PILLOW_PRESSURE_COUNT; ++i)
  {
    pillow_pressure_sample_t *sample = &out->channel[i]; /* 本路压力和测量时间。 */
    if (maintenance || status.state == BOOT_FILL_FAULT || !(out->valid_mask & (1U << i)) ||
      sample->acquired_us <= 0 || sample->acquired_us > now ||
      now - sample->acquired_us > (int64_t)max_age_ms * 1000)
    {
      out->valid_mask &= ~(1U << i);
      sample->valid = false;
      sample->error = PRESSURE_STALE;
    }
  }
  if (out->valid_mask == 0xff)
  {
    return ESP_OK;
  }
  return ESP_ERR_NOT_FINISHED;
#else
  return ESP_ERR_NOT_SUPPORTED;
#endif
}
