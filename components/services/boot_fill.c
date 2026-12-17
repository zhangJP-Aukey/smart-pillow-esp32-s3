/**
 * @file boot_fill.c
 * @brief 启动 充气实现。
 * @author zhang
 * @date 2026-12-08
 */
#include "boot_fill.h"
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
  s_status.state = BOOT_FILL_FAULT;
  s_status.error = err;
  (void)stop_outputs();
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
  ESP_LOGI("boot_fill", "XS142 bags=%d fill=%dPa hold=%dms vent=%dPa", BOARD_BAG_COUNT,
    BOARD_TEST_FILL_PA, BOARD_TEST_HOLD_MS, BOARD_TEST_VENT_PA);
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
    err = drv_valve_select_route(0, routes[step]);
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
  if (sample->acquired_us < s_next_us)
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
static bool s_venting;   /* 先按顺序充气，再按相同顺序自然泄气。 */
static uint8_t s_seen;   /* 已经取得有效数据的支路。 */
static int64_t s_log_us; /* 下一次动态压力日志时刻。 */

/**
 * @brief 输出八路最近一次测量值，未接通测量的支路显示 NA。
 * @param[in] phase 当前阶段。
 * @return 无。
 */
static void bag_log(const char *phase)
{
  char values[BOARD_BAG_COUNT][16]; /* 每路压力文本。 */
  for (unsigned i = 0; i < BOARD_BAG_COUNT; ++i)
  {
    if (s_seen & (1U << i))
    {
      snprintf(values[i], sizeof(values[i]), "%ld", (long)s_status.final_pa[i]);
    }
    else
    {
      snprintf(values[i], sizeof(values[i]), "NA");
    }
  }
  ESP_LOGI("pressure", "%s G%u last(Pa) G1=%s G2=%s G3=%s G4=%s G5=%s G6=%s G7=%s G8=%s", phase,
    (unsigned)s_status.channel + 1, values[0], values[1], values[2], values[3], values[4],
    values[5], values[6], values[7]);
}

/**
 * @brief 逐路接通主路传感器，首次达到截止值即关断并切换支路。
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
    /* 全关等待结束后推进支路，最后一路充完直接转入第一路泄气。 */
    if (s_status.channel + 1 < BOARD_BAG_COUNT)
    {
      ++s_status.channel;
    }
    else
    {
      s_status.channel = 0;
      s_venting = true;
    }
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
    s_status.state = BOOT_FILL_VALVE_WAIT;
    s_next_us = esp_timer_get_time() + (int64_t)PILLOW_BOOT_FILL_SETTLE_MS * 1000;
    s_deadline_us = s_next_us + (int64_t)PILLOW_BOOT_FILL_TIMEOUT_MS * 1000;
    ESP_LOGI("bag", "G%u SELECT measure only, pump=0 A=0 B=0 ZV01=0", i + 1);
    s_log_us = 0;
    publish();
    return;
  }
  if (now >= s_deadline_us)
  {
    fail(ESP_ERR_TIMEOUT, "bag adjustment");
    return;
  }
  const bool active = s_status.state == BOOT_FILL_ACTIVE; /* 正在充气或自然泄气。 */
  uint16_t expected = BOARD_BAG_MASK(i);                  /* 测压时只开支路。 */
  if (active && s_venting)
  {
    expected |= BOARD_RELEASE_MASK;
  }
  else if (active)
  {
    expected |= DRV_VALVE_GV02_MASK;
  }
  drv_valve_status_t valve; /* 驱动命令状态，不能证明机械动作。 */
  if (drv_valve_get_status(&valve) != ESP_OK || !valve.initialized || valve.faulted ||
    valve.inhibited || valve.commanded_mask != expected ||
    (active && !s_venting && pump->state != DRV_PUMP_STARTING && pump->state != DRV_PUMP_RUNNING) ||
    ((!active || s_venting) && pump->state != DRV_PUMP_STOPPED))
  {
    fail(ESP_ERR_INVALID_STATE, "bag route or pump fault");
    return;
  }
  const pillow_pressure_sample_t *sample = &frame.channel[0]; /* 主路的唯一测点。 */
  if (sample->acquired_us < s_next_us)
  {
    return;
  }
  int32_t pa = sample->unfiltered_pa - sample->zero_offset_pa; /* 当前气囊的主路读数。 */
  if (s_status.state == BOOT_FILL_VALVE_WAIT)
  {
    s_status.initial_pa[i] = pa;
  }
  s_status.final_pa[i] = pa;
  s_seen |= 1U << i;
  bool reached = s_venting ? pa <= BOARD_TEST_VENT_PA : pa >= BOARD_TEST_FILL_PA; /* 单向截止。 */
  /* 达到动态截止值后直接隔离，不重新接回原气囊补气或泄气。 */
  if (reached)
  {
    if (stop_outputs() != ESP_OK)
    {
      fail(ESP_ERR_INVALID_STATE, "bag shutdown");
      return;
    }
    const int64_t off = esp_timer_get_time(); /* 每路泵阀关断后开始计时。 */
    ESP_LOGI("bag", "G%u %s %s pressure=%ldPa ALL OFF", i + 1, s_venting ? "VENT" : "FILL",
      active ? "STOP" : "SKIP", (long)pa);
    bag_log(s_venting ? "vent complete" : "fill complete");
    if (!s_venting)
    {
      s_status.filled_mask |= 1U << i;
    }
    if (i + 1 < BOARD_BAG_COUNT || !s_venting)
    {
      s_status.state = BOOT_FILL_SETTLE;
      s_next_us = off + (int64_t)BOARD_TEST_HOLD_MS * 1000;
      ESP_LOGI("boot_fill", "all OFF, hold %dms", BOARD_TEST_HOLD_MS);
    }
    else
    {
      s_status.state = BOOT_FILL_DONE;
      ESP_LOGI("boot_fill", "eight bags complete, pump and valves OFF");
    }
    publish();
    return;
  }
  if (!active)
  {
    if (s_venting)
    {
      err = drv_valve_select_route(i, DRV_VALVE_ROUTE_VENT);
    }
    else
    {
      err = drv_valve_enable_fill_b(i);
      if (err == ESP_OK)
      {
        err = drv_pump_run(s_run_limit_ms);
      }
    }
    if (err != ESP_OK)
    {
      fail(err, "bag start");
      return;
    }
    s_status.state = BOOT_FILL_ACTIVE;
    s_next_us = esp_timer_get_time();
    ESP_LOGI("bag", "G%u %s START pressure=%ldPa target=%dPa cmd pump=%d A=0 B=%d ZV01=%d", i + 1,
      s_venting ? "VENT" : "FILL", (long)pa, s_venting ? BOARD_TEST_VENT_PA : BOARD_TEST_FILL_PA,
      !s_venting, !s_venting, s_venting);
    publish();
  }
  if (now >= s_log_us)
  {
    bag_log(s_venting ? "vent" : "fill");
    s_log_us = now + 1000000;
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
    pressure_target_cancel_for_maintenance();
    esp_err_t result = stop_outputs(); /* Shutdown by the existing hardware owner. */
    drv_pump_status_t pump;            /* 泵驱动发布的停机状态。 */
    drv_valve_status_t valve;          /* 阀驱动发布的关断命令掩码。 */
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
  int64_t now = esp_timer_get_time(); /* now：当前时间。 */
  if (pressure_target_poll())
  {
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
  drv_pump_status_t pump;          /* pump：泵。 */
  (void)drv_pump_get_status(&pump);
  if (err != ESP_OK || pump.state == DRV_PUMP_FAULT || pump.state == DRV_PUMP_INHIBITED)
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
  if (target != -2)
  {
    return target;
  }
  boot_fill_status_t status; /* 启动流程快照。 */
  (void)boot_fill_get_status(&status);
  if (status.state == BOOT_FILL_DONE)
  {
    return 1;
  }
  if (status.state == BOOT_FILL_FAULT || status.state == BOOT_FILL_INHIBITED)
  {
    return -1;
  }
  return 0;
}
