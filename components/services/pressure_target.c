/**
 * @file pressure_target.c
 * @brief 在Core1唯一所有者内执行多来源目标调压，支持抽气或自然放气并停机复测。
 * @author zhang
 * @date 2026-12-08
 */
#include "pressure_target.h"
#include "fault_report.h"
#include "boot_fill.h"
#include "drv_pump.h"
#include "drv_valve.h"
#include "board_pressure.h"
#ifdef BOARD_USE_XS142
#define TARGET_ACTIVE_DEFLATE 0
#else
#define TARGET_ACTIVE_DEFLATE PILLOW_ENABLE_ACTIVE_DEFLATE
#endif
#include "sensor_service.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include <string.h>

typedef enum
{
  TARGET_WAIT_SAMPLE,
  TARGET_WAIT_ROUTE,
  TARGET_DRIVING,
} target_phase_t;

static QueueHandle_t s_requests;                  /* 三个来源共用的调压命令队列。 */
static QueueHandle_t s_results[TARGET_SOURCES];   /* 各自的结果队列，避免跨链路抢读。 */
static SemaphoreHandle_t s_slots[TARGET_SOURCES]; /* 每个来源独立预约终态容量。 */
static SemaphoreHandle_t s_pending; /* 普通目标最多四个排队，额外保留每个来源一个停止位置。 */
static SemaphoreHandle_t s_stop_slots[TARGET_SOURCES];     /* 停止独立预约，收到终态后归还。 */
static TaskHandle_t s_owner;                               /* 与泵阀相同的Core1唯一所有者。 */
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED; /* 只读状态发布锁。 */
static int s_sampling = -2;                                /* -2未接管，-1故障，0执行，1完成。 */
static bool s_active, s_taken, s_inflate, s_use_pump;      /* 请求活动、接管、方向和泵需求。 */
static pressure_target_request_t s_request;                /* 当前命令副本。 */
static unsigned s_channel;                                 /* 当前逻辑通道。 */
static uint32_t s_max_run_ms;                              /* 驱动允许的单次泵运行期限。 */
static int32_t s_cutoff_pa;                                /* 充气含补偿、放气无补偿的停止阈值。 */
static int64_t s_next_us, s_deadline_us, s_pulse_us; /* 稳定等待、每路总期限及放气脉冲期限。 */
static target_phase_t s_phase;                       /* 等待样本、等待阀稳定或驱动中。 */

/**
 * @brief 原子发布串口可见的调压状态，避免Core0读取Core1更新中的数据。
 * @param[in] value 协议采样状态。
 * @return 无返回值。
 * @note 仅发布状态，不改变功率输出。
 */
static void publish_state(int value)
{
  portENTER_CRITICAL(&s_lock);
  s_sampling = value;
  portEXIT_CRITICAL(&s_lock);
}

/**
 * @brief 分别尝试停泵和关阀，任一失败均返回错误，不因停泵失败跳过关阀。
 * @return ESP_OK关断命令成功，其他值为首个错误。
 * @note 仅由Core1所有者调用，命令成功不等同于机械反馈。
 */
static esp_err_t stop_outputs(void)
{
  esp_err_t pump = drv_pump_stop();      /* 停泵结果。 */
  esp_err_t valve = drv_valve_all_off(); /* 关阀结果。 */
  if (pump != ESP_OK)
  {
    return pump;
  }
  return valve;
}

/**
 * @brief 将状态文本和请求号放入已预约容量的结果队列，按来源返回终态。
 * @param[in] status 静态状态字符串。
 * @return 无返回值。
 * @note 每个请求仅产生RUNNING及一个终态，不在驱动轮询中阻塞。
 */
static void report(const char *status)
{
  pressure_target_result_t result = { .source = s_request.source,
    .session = s_request.session,
    .stop = s_request.stop,
    .id = s_request.id,
    .status = status }; /* 协议结果。 */
  ESP_LOGI("target", "source=%u id=%lu status=%s", (unsigned)s_request.source,
    (unsigned long)s_request.id, status);
  if (xQueueSend(s_results[s_request.source], &result, 0) != pdTRUE)
  {
    /* 已预约的终态仍无法入队，属于控制链路异常，保留故障等待诊断。 */
    fault_report_set(REPORT_QUEUE_OVERFLOW, 0, true);
  }
}

/**
 * @brief 关闭输出并终结当前请求，发布完成或故障结果，故障时安排重复关断。
 * @param[in] status 预期终态，关断失败时替换为OUTPUT_ERROR。
 * @param[in] success 是否成功完成。
 * @return 无返回值。
 * @note 不清除泵驱动已锁存故障，后续命令不得静默恢复故障泵。
 */
static void finish(const char *status, bool success)
{
  esp_err_t err = stop_outputs(); /* 最终关断结果。 */
  s_active = false;
  report(err == ESP_OK ? status : "OUTPUT_ERROR");
  publish_state(success && err == ESP_OK ? 1 : -1);
  s_next_us = esp_timer_get_time() + 1000000;
}

/**
 * @brief 检查当前通道帧有效性、逻辑编号及采集和发布时间，拒绝未来或超龄压力。
 * @param[in] frame 最新压力帧。
 * @param[in] now 当前微秒时间。
 * @return true表示当前通道可用于闭环控制。
 * @note 供充气及两种放气模式共同使用。
 */
static bool fresh(const pillow_pressure_frame_t *frame, int64_t now)
{
  const pillow_pressure_sample_t *sample = &frame->channel[s_channel];   /* 当前压力样本。 */
  const int64_t age = (int64_t)CONFIG_PILLOW_SNAPSHOT_MAX_AGE_MS * 1000; /* 最大龄期。 */
  return (frame->valid_mask & (1U << s_channel)) && sample->valid && sample->error == PRESSURE_OK &&
    sample->logical_channel == s_channel && sample->acquired_us > 0 && sample->acquired_us <= now &&
    now - sample->acquired_us <= age && frame->published_us > 0 && frame->published_us <= now &&
    now - frame->published_us <= age;
}

/**
 * @brief 创建跨核请求、结果及容量预约资源，分配失败时释放已创建的资源。
 * @return ESP_OK成功，重复初始化或资源不足返回错误。
 * @note 在任务启动屏障释放之前调用。
 */
esp_err_t pressure_target_init(void)
{
  if (s_requests)
  {
    return ESP_ERR_INVALID_STATE;
  }
  s_pending = xSemaphoreCreateCounting(4, 4);
  if (!s_pending)
  {
    return ESP_ERR_NO_MEM;
  }
  s_requests = xQueueCreate(4 + TARGET_SOURCES, sizeof(pressure_target_request_t));
  if (!s_requests)
  {
    vSemaphoreDelete(s_pending);
    s_pending = NULL;
    return ESP_ERR_NO_MEM;
  }
  for (unsigned i = 0; i < TARGET_SOURCES; ++i)
  {
    s_results[i] = xQueueCreate(17, sizeof(pressure_target_result_t));
    s_slots[i] = xSemaphoreCreateCounting(8, 8);
    s_stop_slots[i] = xSemaphoreCreateCounting(1, 1);
    if (!s_results[i] || !s_slots[i] || !s_stop_slots[i])
    {
      for (unsigned j = 0; j <= i; ++j)
      {
        if (s_stop_slots[j])
        {
          vSemaphoreDelete(s_stop_slots[j]);
          s_stop_slots[j] = NULL;
        }
        if (s_results[j])
        {
          vQueueDelete(s_results[j]);
          s_results[j] = NULL;
        }
        if (s_slots[j])
        {
          vSemaphoreDelete(s_slots[j]);
          s_slots[j] = NULL;
        }
      }
      vSemaphoreDelete(s_pending);
      s_pending = NULL;
      vQueueDelete(s_requests);
      s_requests = NULL;
      return ESP_ERR_NO_MEM;
    }
  }
  return ESP_OK;
}

/**
 * @brief 记录Core1所有者并从泵配置取得运行期限，要求泵已停止且阀已正常初始化。
 * @return ESP_OK可执行，其他值表示配置或驱动未就绪。
 * @note 不自动清除泵阀故障。
 */
esp_err_t pressure_target_bind_owner(void)
{
  if (!s_requests || xPortGetCoreID() != 1 || s_owner)
  {
    return ESP_ERR_INVALID_STATE;
  }
  drv_pump_status_t pump;   /* 泵状态快照。 */
  drv_valve_status_t valve; /* 阀状态快照。 */
  drv_pump_config_t config; /* 运行期限配置。 */
  if (drv_pump_get_status(&pump) != ESP_OK || pump.state != DRV_PUMP_STOPPED ||
    drv_valve_get_status(&valve) != ESP_OK || !valve.initialized || valve.inhibited ||
    valve.faulted || drv_pump_get_config(&config) != ESP_OK)
  {
    return ESP_ERR_INVALID_STATE;
  }
  s_max_run_ms = config.max_run_ms;
  portENTER_CRITICAL(&s_lock);
  s_owner = xTaskGetCurrentTaskHandle();
  portEXIT_CRITICAL(&s_lock);
  return ESP_OK;
}

/**
 * @brief 校验请求编号、掩码和压力范围，预约结果槽后非阻塞提交命令，队列满时归还预约。
 * @param[in] request 单路或八路压力目标。
 * @return ESP_OK接收成功，其他值为参数、未就绪或容量错误。
 * @note 只投递消息，不跨核直接调用功率驱动。
 */
esp_err_t boot_fill_set_targets(const pressure_target_request_t *request)
{
  if (!request || !request->id || (unsigned)request->source >= TARGET_SOURCES ||
    (request->stop == (request->mask != 0)) || (request->mask & ~BOARD_ZONE_MASK))
  {
    return ESP_ERR_INVALID_ARG;
  }
  for (unsigned i = 0; i < 8; ++i)
  {
    if ((request->mask & (1U << i)) &&
      (request->target_pa[i] < PILLOW_TARGET_MIN_PA ||
        request->target_pa[i] > PILLOW_TARGET_MAX_PA))
    {
      return ESP_ERR_INVALID_ARG;
    }
  }
  portENTER_CRITICAL(&s_lock);
  bool ready = s_owner != NULL; /* 所有者绑定完成后方可接收命令。 */
  portEXIT_CRITICAL(&s_lock);
  if (!ready || boot_fill_maintenance_requested())
  {
    return ESP_ERR_INVALID_STATE;
  }
  SemaphoreHandle_t slot =
    request->stop ? s_stop_slots[request->source] : s_slots[request->source]; /* 结果预约。 */
  if (xSemaphoreTake(slot, 0) != pdTRUE)
  {
    return ESP_ERR_NO_MEM;
  }
  if (!request->stop && xSemaphoreTake(s_pending, 0) != pdTRUE)
  {
    xSemaphoreGive(slot);
    return ESP_ERR_NO_MEM;
  }
  if (xQueueSend(s_requests, request, 0) != pdTRUE)
  {
    if (!request->stop)
    {
      xSemaphoreGive(s_pending);
    }
    xSemaphoreGive(slot);
    return ESP_ERR_NO_MEM;
  }
  return ESP_OK;
}

/**
 * @brief 从结果队列取出一个状态，终态被消费时归还请求预约容量。
 * @param[out] result 协议状态副本。
 * @return true收到状态，false无状态或参数无效。
 * @note RUNNING不会释放终态预约，状态字符串均为静态常量。
 */
bool boot_fill_take_result(pressure_target_result_t *result)
{
  return target_take_result(TARGET_UART, result);
}

/** @brief 消费指定链路的结果，参数和容量约束见头文件。 */
bool target_take_result(target_source_t source, pressure_target_result_t *result)
{
  if (!result || (unsigned)source >= TARGET_SOURCES || !s_results[source] ||
    xQueueReceive(s_results[source], result, 0) != pdTRUE)
  {
    return false;
  }
  if (strcmp(result->status, "RUNNING") != 0)
  {
    xSemaphoreGive(result->stop ? s_stop_slots[source] : s_slots[source]);
  }
  return true;
}

/**
 * @brief 在临界区内复制调压状态，供串口报告就绪、运行和故障。
 * @return -2未接管，0执行中，1完成，-1故障。
 * @note 不读取或操作功率外设。
 */
int pressure_target_sampling_state(void)
{
  portENTER_CRITICAL(&s_lock);
  int state = s_sampling; /* 当前发布状态。 */
  portEXIT_CRITICAL(&s_lock);
  return state;
}

/**
 * @brief 接收抢占请求并逐路闭环调压，执行阀稳定等待、硬件泵监测和停机后新样本复测。
 * @return true已接管，false仍运行原上电充气流程。
 * @note 仅泵阀所有者调用，任何活动阶段数据失效或驱动异常都会关断。
 */
bool pressure_target_poll(void)
{
  if (!s_owner || xTaskGetCurrentTaskHandle() != s_owner)
  {
    return false;
  }
  int64_t now = esp_timer_get_time(); /* 当前控制时刻。 */
  pressure_target_request_t request;  /* 本轮待接管命令。 */
  if (xQueueReceive(s_requests, &request, 0) == pdTRUE)
  {
    if (request.stop)
    {
      esp_err_t err = stop_outputs(); /* 关断成功后才能确认停止，保留故障锁存。 */
      if (s_active)
      {
        report(err == ESP_OK ? "PREEMPTED" : "OUTPUT_ERROR");
        s_active = false;
      }
      s_taken = true;
      s_request = request;
      report(err == ESP_OK ? "DONE" : "OUTPUT_ERROR");
      publish_state(err == ESP_OK ? 1 : -1);
      s_next_us = now + 1000000;
      return true;
    }
    xSemaphoreGive(s_pending);
    if (s_active)
    {
      finish("PREEMPTED", false);
    }
    s_request = request;
    for (unsigned i = 0; i < 8; ++i)
    {
      if (request.mask & (1U << i))
      {
        /* 显式新调节请求开始新一次动作，不重启已锁存故障的泵。 */
        fault_report_set(REPORT_ACTION_TIMEOUT, i + 1, false);
      }
    }
    s_active = s_taken = true;
    s_channel = 0;
    s_phase = TARGET_WAIT_SAMPLE;
    s_next_us = now + (int64_t)PILLOW_TARGET_SETTLE_MS * 1000;
    s_deadline_us = now + (int64_t)PILLOW_TARGET_TIMEOUT_MS * 1000;
    publish_state(0);
    report("RUNNING");
    if (stop_outputs() != ESP_OK)
    {
      finish("OUTPUT_ERROR", false);
    }
  }
  if (!s_taken)
  {
    return false;
  }
  if (!s_active)
  {
    if (pressure_target_sampling_state() < 0 && now >= s_next_us)
    {
      (void)stop_outputs();
      s_next_us = now + 1000000;
    }
    return true;
  }
  while (s_channel < 8 && !(s_request.mask & (1U << s_channel)))
  {
    ++s_channel;
  }
  if (s_channel == 8)
  {
    finish("DONE", true);
    return true;
  }
  drv_pump_status_t pump;   /* 所有者发布的泵状态。 */
  drv_valve_status_t valve; /* 软件阀命令状态。 */
  if (board_power_inhibited() || drv_pump_poll() != ESP_OK ||
    drv_pump_get_status(&pump) != ESP_OK || pump.state == DRV_PUMP_FAULT ||
    pump.state == DRV_PUMP_INHIBITED || drv_valve_get_status(&valve) != ESP_OK || valve.faulted ||
    valve.inhibited || !valve.initialized)
  {
    finish("OUTPUT_ERROR", false);
    return true;
  }
  if (now >= s_deadline_us)
  {
    fault_report_set(REPORT_ACTION_TIMEOUT, s_channel + 1, true);
    finish("TIMEOUT", false);
    return true;
  }
  pillow_pressure_frame_t frame = { 0 }; /* 当前压力帧，失效时保持无效。 */
  esp_err_t read_error = sensor_service_get_pressure_frame(&frame); /* 快照复制结果。 */
  now = esp_timer_get_time();
  bool valid = read_error == ESP_OK && fresh(&frame, now); /* 数据可用性。 */
  if (!valid)
  {
    if (s_phase != TARGET_WAIT_SAMPLE)
    {
      finish("STALE_DATA", false);
    }
    return true;
  }
  int32_t pressure = frame.channel[s_channel].pressure_pa; /* 当前滤波压力。 */
  int32_t raw = frame.channel[s_channel].unfiltered_pa -
    frame.channel[s_channel].zero_offset_pa;                      /* 零点修正的原始压力。 */
  int32_t difference = s_request.target_pa[s_channel] - pressure; /* 静态目标差值。 */
  if (s_phase != TARGET_WAIT_SAMPLE)
  {
#ifdef BOARD_USE_XS142
    uint16_t expected = s_inflate ? BOARD_INFLATE_MASK : BOARD_VENT_MASK; /* K2 或 K1 与 K2。 */
#ifdef BOARD_SHARED_BOOT_TEST
    if (s_inflate && s_phase == TARGET_DRIVING)
    {
      expected |= DRV_VALVE_GV02_MASK;
    }
#endif
#else
    uint16_t common = s_inflate ?
      DRV_VALVE_GV01_MASK :
      (TARGET_ACTIVE_DEFLATE ? DRV_VALVE_GV02_MASK : DRV_VALVE_VENT_MASK); /* 当前公共路由。 */
    uint16_t expected = (1U << s_channel) | common;                        /* 原八路阀组。 */
#endif
    if (valve.commanded_mask != expected)
    {
      finish("OUTPUT_ERROR", false);
      return true;
    }
  }
  if (s_phase == TARGET_DRIVING)
  {
    if (s_use_pump && pump.state != DRV_PUMP_STARTING && pump.state != DRV_PUMP_RUNNING)
    {
      finish("OUTPUT_ERROR", false);
      return true;
    }
    bool reached = s_inflate ?
      (pressure >= s_cutoff_pa || raw >= s_cutoff_pa) :
      (pressure <= s_cutoff_pa || raw <= s_cutoff_pa); /* 防止滤波滞后延迟停止。 */
    if (reached || (!s_inflate && now >= s_pulse_us))
    {
      if (stop_outputs() != ESP_OK)
      {
        finish("OUTPUT_ERROR", false);
        return true;
      }
      s_phase = TARGET_WAIT_SAMPLE;
      s_next_us = esp_timer_get_time() + (int64_t)PILLOW_TARGET_SETTLE_MS * 1000;
    }
    return true;
  }
  if (now < s_next_us || frame.channel[s_channel].acquired_us < s_next_us)
  {
    return true;
  }
  if (s_phase == TARGET_WAIT_ROUTE)
  {
    if ((s_inflate && difference <= PILLOW_TARGET_TOLERANCE_PA) ||
      (!s_inflate && difference >= -PILLOW_TARGET_TOLERANCE_PA))
    {
      if (stop_outputs() != ESP_OK)
      {
        finish("OUTPUT_ERROR", false);
        return true;
      }
      s_phase = TARGET_WAIT_SAMPLE;
      s_next_us = now + (int64_t)PILLOW_TARGET_SETTLE_MS * 1000;
      return true;
    }
#ifdef BOARD_SHARED_BOOT_TEST
    if (s_inflate && drv_valve_enable_fill_b(s_channel) != ESP_OK)
    {
      finish("OUTPUT_ERROR", false);
      return true;
    }
#endif
    if (s_use_pump && drv_pump_run(s_max_run_ms) != ESP_OK)
    {
      finish("OUTPUT_ERROR", false);
      return true;
    }
    uint32_t magnitude =
      difference < 0 ? (uint32_t)-difference : (uint32_t)difference; /* 压力误差幅度。 */
    uint32_t pulse_ms = magnitude > PILLOW_TARGET_FINE_RANGE_PA ?
      PILLOW_TARGET_COARSE_PULSE_MS :
      PILLOW_TARGET_FINE_PULSE_MS; /* 放气粗细脉冲时限。 */
    s_pulse_us = now + (int64_t)pulse_ms * 1000;
    s_phase = TARGET_DRIVING;
    return true;
  }
  if (difference >= -PILLOW_TARGET_TOLERANCE_PA && difference <= PILLOW_TARGET_TOLERANCE_PA)
  {
    ++s_channel;
    s_deadline_us = now + (int64_t)PILLOW_TARGET_TIMEOUT_MS * 1000;
    s_next_us = now;
    return true;
  }
  s_inflate = difference > 0;
  s_use_pump = s_inflate || TARGET_ACTIVE_DEFLATE;
  s_cutoff_pa = s_request.target_pa[s_channel] + (s_inflate ? PILLOW_BOOT_FILL_OFFSET_PA : 0);
  esp_err_t err = stop_outputs(); /* 换路前的关断结果。 */
  if (err == ESP_OK)
  {
    err = drv_valve_select_route(s_channel,
      s_inflate ? DRV_VALVE_ROUTE_INFLATE :
                  (TARGET_ACTIVE_DEFLATE ? DRV_VALVE_ROUTE_EXTRACT : DRV_VALVE_ROUTE_VENT));
  }
  if (err != ESP_OK)
  {
    finish("OUTPUT_ERROR", false);
    return true;
  }
  s_phase = TARGET_WAIT_ROUTE;
  s_next_us = esp_timer_get_time() + (int64_t)PILLOW_BOOT_FILL_SETTLE_MS * 1000;
  ESP_LOGI("target", "id=%lu G%u pressure=%ld target=%ld cutoff=%ld mode=%s pump=%d",
    (unsigned long)s_request.id, s_channel + 1, (long)pressure,
    (long)s_request.target_pa[s_channel], (long)s_cutoff_pa,
    s_inflate ? "INFLATE" : (TARGET_ACTIVE_DEFLATE ? "EXTRACT" : "VENT"), s_use_pump);
  return true;
}

/**
 * @brief Terminate targets without introducing another actuator owner.
 * @return None.
 * @note Reserved result slots remain valid until consumed by the UART task.
 */
void pressure_target_cancel_for_maintenance(void)
{
  if (!s_owner || xTaskGetCurrentTaskHandle() != s_owner)
  {
    return;
  }
  if (s_active)
  {
    s_active = false;
    report("OUTPUT_ERROR");
  }
  while (xQueueReceive(s_requests, &s_request, 0) == pdTRUE)
  {
    if (!s_request.stop)
    {
      xSemaphoreGive(s_pending);
    }
    report("OUTPUT_ERROR");
  }
  s_taken = true;
  publish_state(-1);
}
