/**
 * @file posture_service.c
 * @brief 串行处理八路睡姿识别，交接自动调压请求。
 * @author zhang
 * @date 2026-12-22
 */
#include "posture_service.h"
#include "sleep_algo.h"
#include "board_pressure.h"
#include "pillow_user_basic.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "nvs.h"
#include <string.h>
#include "freertos/task.h"

static QueueHandle_t s_queue; /* 单帧队列只传值，不共享采集缓冲。 */

/**
 * @brief 初始化帧交接队列。
 * @return 队列创建结果。
 */
esp_err_t posture_service_init(void)
{
  s_queue = xQueueCreate(1, sizeof(posture_frame_t));
  if (!s_queue)
  {
    return ESP_ERR_NO_MEM;
  }
  return ESP_OK;
}

/**
 * @brief 提交新一轮数据，不等待识别任务。
 * @param[in] frame 完整快照。
 */
void posture_service_submit(const posture_frame_t *frame)
{
  if (s_queue && frame)
  {
    xQueueOverwrite(s_queue, frame);
  }
}

static portMUX_TYPE s_request_lock = portMUX_INITIALIZER_UNLOCKED; /* 保护跨核快照。 */
static posture_request_t s_request;                                /* 当前唯一在途请求。 */

typedef enum
{
  ADJUST_IDLE,    /* 可以继续识别。 */
  ADJUST_PENDING, /* 等待执行器领取。 */
  ADJUST_RUNNING, /* 执行期间保持算法基准不变。 */
  ADJUST_FINISHED /* 已复测，等待算法回写。 */
} adjust_state_t;

static adjust_state_t s_adjust_state; /* 由请求锁保护的交接状态。 */
static bool s_disabled;               /* 外部永久接管或故障后禁止再发请求。 */
static int32_t s_applied[SA_N_ZONE];  /* 实测压力变化，按气囊编号排列。 */

/**
 * @brief 原子领取一次建议，避免相同轮次重复执行。
 * @param[out] out 请求副本。
 * @return 成功返回 ESP_OK，无请求时返回 ESP_ERR_NOT_FOUND。
 */
esp_err_t posture_request_get(posture_request_t *out)
{
  if (!out)
  {
    return ESP_ERR_INVALID_ARG;
  }
  esp_err_t status = ESP_ERR_NOT_FOUND; /* 当前领取结果。 */
  portENTER_CRITICAL(&s_request_lock);
  if (!s_disabled && s_adjust_state == ADJUST_PENDING)
  {
    *out = s_request;
    s_adjust_state = ADJUST_RUNNING;
    status = ESP_OK;
  }
  portEXIT_CRITICAL(&s_request_lock);
  return status;
}

/**
 * @brief 保存执行器复测结果，不跨任务操作算法上下文。
 * @param[in] applied 各路实测增量。
 */
void posture_adjust_complete(const int32_t applied[SA_N_ZONE])
{
  portENTER_CRITICAL(&s_request_lock);
  if (s_adjust_state == ADJUST_RUNNING)
  {
    memcpy(s_applied, applied, sizeof(s_applied));
    s_adjust_state = ADJUST_FINISHED;
  }
  portEXIT_CRITICAL(&s_request_lock);
}

/**
 * @brief 锁止未完成的自动请求，已复测完成的结果仍允许回写一次。
 */
void posture_adjust_abort(void)
{
  portENTER_CRITICAL(&s_request_lock);
  s_disabled = true;
  portEXIT_CRITICAL(&s_request_lock);
}

#ifdef BOARD_SHARED_BOOT_TEST
_Static_assert(BOARD_BAG_COUNT == SA_N_ZONE && SA_N_ZONE == 8, "G1-G8");
static const float s_base[SA_N_ZONE] = BOARD_BOOT_TARGETS_PA; /* 未受载设定值，不含停泵补偿。 */
static sa_user_t s_user;                                      /* 最近成功初始化的用户。 */
static bool s_ready;                                          /* 已有有效用户资料。 */

/**
 * @brief 从现有协议保存的资料初始化算法，用户变化时重新建窗。
 * @return 有效用户已就绪时返回真。
 */
static bool prepare_user(void)
{
  nvs_handle_t handle;                                            /* 只读用户配置。 */
  uint8_t data[PILLOW_WIRE_BASIC_BYTES];                          /* 协议性别、身高和体重。 */
  size_t size = sizeof(data);                                     /* 实际读取长度。 */
  esp_err_t err = nvs_open("pillow_user", NVS_READONLY, &handle); /* 读取已有资料。 */
  if (err == ESP_OK)
  {
    err = nvs_get_blob(handle, "basic", data, &size);
    nvs_close(handle);
  }
  if (err == ESP_ERR_NVS_NOT_FOUND ||
    (err == ESP_OK && (size != sizeof(data) || !pillow_basic_valid(data))))
  {
    pillow_basic_default(data);
  }
  else if (err != ESP_OK)
  {
    /* 存储访问故障时不覆盖已经正常使用的用户。 */
    if (s_ready)
    {
      return true;
    }
    pillow_basic_default(data);
    ESP_LOGW("posture", "NVS unavailable (%d), using default profile", (int)err);
  }
  const sa_user_t user = { data[0] == PILLOW_WIRE_SEX_MALE, data[1],
    data[2] }; /* 算法性别为女零男一。 */
  if (s_ready && user.gender == s_user.gender && user.height_cm == s_user.height_cm &&
    user.weight_kg == s_user.weight_kg)
  {
    return true;
  }
  /* 切换用户重建识别窗口时保留此前已确认的物理压力基准。 */
  const float *base = s_ready ? sa_default_ctx.initial_pa : s_base; /* 当前有效基准。 */
  if (sa_init_default(&sa_default_ctx, &user, base) != SA_OK)
  {
    return false;
  }
  sa_set_manual_hold(&sa_default_ctx, 0);
  portENTER_CRITICAL(&s_request_lock);
  s_request = (posture_request_t){ 0 };
  portEXIT_CRITICAL(&s_request_lock);
  s_user = user;
  s_ready = true;
  ESP_LOGI("posture", "%s auto adjustment, manual_hold=0", SA_ALGO_VERSION);
  return true;
}
#endif

/**
 * @brief 处理一份新快照，断流后清空历史窗口，交接自动调压请求。
 */
void posture_service_poll(void)
{
#ifdef BOARD_SHARED_BOOT_TEST
  static uint32_t last_round; /* 上次成功处理的轮次。 */
  static uint32_t air_epoch;  /* 已向算法报告的气路动作代次。 */
  static int64_t last_end;    /* 上次有效轮末时刻。 */
  static bool warned;         /* 避免缺少资料时重复打印。 */
  posture_frame_t frame;      /* 队列取出的独立帧。 */
  int32_t applied[SA_N_ZONE]; /* 仅在确认完成时复制实测结果。 */
  portENTER_CRITICAL(&s_request_lock);
  const adjust_state_t state = s_adjust_state; /* 本次交接阶段。 */
  const bool disabled = s_disabled;            /* 外部接管或故障。 */
  if (state == ADJUST_FINISHED)
  {
    memcpy(applied, s_applied, sizeof(applied));
    s_adjust_state = ADJUST_IDLE;
  }
  portEXIT_CRITICAL(&s_request_lock);
  if (state == ADJUST_FINISHED)
  {
    const int status = sa_writeback_adjustment(&sa_default_ctx, applied); /* 更新算法基准。 */
    ESP_LOGI("posture", "round=%lu writeback rc=%d", (unsigned long)last_round, status);
    if (status != SA_OK)
    {
      sa_set_manual_hold(&sa_default_ctx, 1);
      posture_adjust_abort();
      ESP_LOGE("posture", "writeback failed, automatic adjustment locked");
      return;
    }
    sa_reset_window(&sa_default_ctx);
    last_end = 0;
  }
  if (disabled || state == ADJUST_RUNNING || state == ADJUST_PENDING)
  {
    return;
  }
  if (!s_queue || xQueueReceive(s_queue, &frame, 0) != pdTRUE)
  {
    return;
  }
  if (!prepare_user())
  {
    if (!warned)
    {
      ESP_LOGW("posture", "waiting for valid pillow_user/basic");
      warned = true;
    }
    s_ready = false;
    return;
  }
  warned = false;
  const int64_t period = (int64_t)BOARD_SCAN_DWELL_MS * 1000 * BOARD_BAG_COUNT; /* 标称整轮时长。 */
  if (esp_timer_get_time() - frame.end_us >= period)
  {
    return;
  }
  if (last_end && (frame.round != last_round + 1U || frame.end_us - last_end >= 2 * period))
  {
    sa_reset_window(&sa_default_ctx);
  }
  sa_out_t out; /* 本轮识别及调压建议。 */
  int rc = sa_process(&sa_default_ctx, frame.pa, frame.accel_g, air_epoch != frame.air_epoch,
    &out); /* 本轮识别结果。 */
  if (rc != SA_OK)
  {
    ESP_LOGW("posture", "round=%lu rc=%d", (unsigned long)frame.round, rc);
    sa_reset_window(&sa_default_ctx);
    return;
  }
  /* 仅保留成功返回的调压建议，禁止将建议作为实际执行结果回写。 */
  if (out.need_adjust == 1)
  {
    portENTER_CRITICAL(&s_request_lock);
    s_adjust_state = ADJUST_PENDING;
    s_request.result = out;
    s_request.round = frame.round;
    s_request.end_us = frame.end_us;
    portEXIT_CRITICAL(&s_request_lock);
  }
  last_round = frame.round;
  last_end = frame.end_us;
  air_epoch = frame.air_epoch;
  ESP_LOGI("posture",
    "round=%lu span=%ldms imu_age=%ldms state=%s pose=%s side=%u ev=0x%x conf=%d%% adjust=%u stack=%u",
    (unsigned long)frame.round, (long)((frame.acquired_us[7] - frame.acquired_us[0]) / 1000),
    (long)((frame.end_us - frame.imu_us) / 1000), sa_state_name(out.state), sa_pose_name(out.pose),
    (unsigned)out.side, (unsigned)out.event, (int)(out.confidence * 100), (unsigned)out.need_adjust,
    (unsigned)uxTaskGetStackHighWaterMark(NULL));
#endif
}
