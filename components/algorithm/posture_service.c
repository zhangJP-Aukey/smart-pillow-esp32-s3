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
static bool s_paused;                 /* 采集期间拒绝新识别，与故障锁止分离。 */
static bool s_processing;             /* 旧帧尚在处理时不开始采集。 */
static bool s_reset_pending;          /* 恢复时由识别任务清除历史窗口。 */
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
  if (!s_disabled && !s_paused && s_adjust_state == ADJUST_PENDING)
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

#ifdef BOARD_PRESSURE_SINGLE_SENSOR
_Static_assert(BOARD_BAG_COUNT == SA_N_ZONE && SA_N_ZONE == 8, "G1-G8");
static const float s_base[SA_N_ZONE] = BOARD_BOOT_TARGETS_PA; /* 未受载设定值，不含停泵补偿。 */
static sa_user_t s_user;                                      /* 最近成功初始化的用户。 */
static bool s_ready;                                          /* 已有有效用户资料。 */

static float s_prior_samples[SA_LIB_FRAMES][SA_N_ZONE]; /* 按轮保存原始八路校零压力。 */
static unsigned s_prior_count;                          /* 当前连续可用组数。 */
static uint8_t s_prior_pose;                            /* 当前待采姿态，双姿态完成后置为未知。 */

/**
 * @brief 采集期间遇到离枕、缺帧或气动干扰时清除未完成批次。
 * @param[in] reason 重新采集的原因。
 */
static void reset_prior_batch(const char *reason)
{
  if (s_prior_count && s_prior_pose != SA_POSE_UNKNOWN)
  {
    ESP_LOGW("prior", "RESET count=%u reason=%s", s_prior_count, reason);
    s_prior_count = 0;
  }
}

/**
 * @brief 仅在通用模型确认目标姿态后连续采样，双姿态建库完成再开放调压。
 * @param[in] frame 本轮有效压力快照。
 * @param[in] out 当前轮识别结果。
 */
static void collect_pose_prior(const posture_frame_t *frame, const sa_out_t *out)
{
  if (s_prior_pose == SA_POSE_UNKNOWN)
  {
    return;
  }
  if (!sa_default_ctx.occupied || sa_default_ctx.occ_count || out->state != SA_ST_MONITOR ||
    out->pose != s_prior_pose || sa_default_ctx.quiet_count < 2)
  {
    reset_prior_batch("pose_or_motion");
    return;
  }
  for (unsigned i = 0; i < SA_N_ZONE; ++i)
  {
    s_prior_samples[s_prior_count][i] = frame->pa[i];
  }
  ++s_prior_count;
  ESP_LOGI("prior", "round=%lu pose=%s count=%u/%u", (unsigned long)frame->round,
    sa_pose_name(s_prior_pose), s_prior_count, (unsigned)SA_LIB_FRAMES);
  if (s_prior_count < SA_LIB_FRAMES)
  {
    return;
  }
  const int rc = sa_set_pose_prior(
    &sa_default_ctx, s_prior_pose, s_prior_samples, SA_LIB_FRAMES); /* 当前姿态先验校验结果。 */
  if (rc == SA_PRIOR_ERR_UNSTABLE)
  {
    /* 滑动一组后重试，避免仅因刚躺下的过渡帧而重新等待整批。 */
    --s_prior_count;
    memmove(s_prior_samples, s_prior_samples + 1, s_prior_count * sizeof(s_prior_samples[0]));
    ESP_LOGW("prior", "UNSTABLE rc=%d 保持当前姿态，下一组重新校验", rc);
    return;
  }
  if (rc != SA_OK)
  {
    ESP_LOGE("prior", "sa_set_pose_prior rc=%d", rc);
    reset_prior_batch("rejected");
    return;
  }
  s_prior_count = 0;
  if (s_prior_pose == SA_POSE_UP)
  {
    s_prior_pose = SA_POSE_SIDE;
    ESP_LOGI("prior", "SUPINE_DONE frames=%u 请翻身至侧卧并保持静止", (unsigned)SA_LIB_FRAMES);
    return;
  }
  if (sa_default_ctx.lib_state != SA_LIB_READY)
  {
    ESP_LOGE("prior", "双姿态库未就绪，重新采集仰卧");
    sa_clear_pose_priors(&sa_default_ctx);
    s_prior_pose = SA_POSE_UP;
    return;
  }
  s_prior_pose = SA_POSE_UNKNOWN;
  sa_reset_window(&sa_default_ctx);
  sa_set_manual_hold(&sa_default_ctx, 0);
  ESP_LOGI("prior", "SIDE_DONE frames=%u model=personal 双姿态建库完成，恢复自动调压",
    (unsigned)SA_LIB_FRAMES);
}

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
  s_prior_count = 0;
  s_prior_pose = SA_POSE_UP;
  sa_set_manual_hold(&sa_default_ctx, 1);
  portENTER_CRITICAL(&s_request_lock);
  s_request = (posture_request_t){ 0 };
  portEXIT_CRITICAL(&s_request_lock);
  s_user = user;
  s_ready = true;
  ESP_LOGI("posture", "%s manual_hold=1 请先仰卧并保持静止，完成后按提示侧卧", SA_ALGO_VERSION);
  return true;
}
#endif

/**
 * @brief 由执行器所有者暂停或恢复识别，不跨任务修改算法上下文。
 * @param[in] pause 是否暂停。
 * @return 旧帧处理完成且已切换时返回真。
 */
bool posture_service_pause(bool pause)
{
  portENTER_CRITICAL(&s_request_lock);
  if (s_processing)
  {
    portEXIT_CRITICAL(&s_request_lock);
    return false;
  }
  const bool changed = s_paused != pause; /* 仅在切换边界清空旧队列。 */
  if (changed && pause && s_adjust_state == ADJUST_PENDING)
  {
    /* 尚未执行的请求以零增量结束，恢复后清除算法待回写状态。 */
    memset(s_applied, 0, sizeof(s_applied));
    s_adjust_state = ADJUST_FINISHED;
  }
  s_paused = pause;
  if (changed && !pause)
  {
    s_reset_pending = true;
  }
  portEXIT_CRITICAL(&s_request_lock);
  if (changed && pause && s_queue)
  {
    xQueueReset(s_queue);
  }
  return true;
}

/**
 * @brief 处理一份新快照，断流后清空历史窗口，交接自动调压请求。
 */
static void process_posture_frame(void)
{
#ifdef BOARD_PRESSURE_SINGLE_SENSOR
  static uint32_t last_round;   /* 上次成功处理的轮次。 */
  static uint32_t air_epoch;    /* 已向算法报告的气路动作代次。 */
  static int64_t last_end;      /* 上次有效轮末时刻。 */
  static bool warned;           /* 避免缺少资料时重复打印。 */
  static posture_frame_t frame; /* 队列取出的独立帧。 */
  int32_t applied[SA_N_ZONE];   /* 仅在确认完成时复制实测结果。 */
  portENTER_CRITICAL(&s_request_lock);
  const adjust_state_t state = s_adjust_state; /* 本次交接阶段。 */
  const bool reset = s_reset_pending;          /* 采集结束后丢弃未完成先验及旧稳定窗口。 */
  s_reset_pending = false;
  const bool disabled = s_disabled; /* 外部接管或故障。 */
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
      /* 回写被拒时保留原基准并禁止自动调压，继续处理新采集的姿态帧。 */
      sa_set_manual_hold(&sa_default_ctx, 1);
      ESP_LOGE("posture", "writeback failed, automatic adjustment locked, monitoring continues");
    }
    sa_reset_window(&sa_default_ctx);
    last_end = 0;
  }
  if (reset)
  {
    reset_prior_batch("capture");
    if (s_ready)
    {
      sa_reset_window(&sa_default_ctx);
    }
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
    reset_prior_batch("gap");
    sa_reset_window(&sa_default_ctx);
  }
  if (air_epoch != frame.air_epoch)
  {
    reset_prior_batch("air");
  }
  sa_out_t out; /* 本轮识别及调压建议。 */
  int rc = sa_process(&sa_default_ctx, frame.pa, frame.accel_g, frame.imu_count,
    air_epoch != frame.air_epoch, &out); /* 本轮识别结果。 */
  if (rc != SA_OK)
  {
    reset_prior_batch("process");
    ESP_LOGW("posture", "round=%lu rc=%d", (unsigned long)frame.round, rc);
    sa_reset_window(&sa_default_ctx);
    return;
  }
  if (air_epoch == frame.air_epoch)
  {
    collect_pose_prior(&frame, &out);
  }
  /* 仅保留成功返回的调压建议，禁止将建议作为实际执行结果回写。 */
  if (out.need_adjust == 1)
  {
    /* 按气囊编号记录完整建议，执行顺序单独列出。 */
    ESP_LOGI("SA_ADJUST",
      "round=%lu pose=%s side=%u conf=%d%% order=G%u,G%u,G%u,G%u,G%u,G%u,G%u,G%u",
      (unsigned long)frame.round, sa_pose_name(out.pose), (unsigned)out.side,
      (int)(out.confidence * 100), out.order[0] + 1U, out.order[1] + 1U, out.order[2] + 1U,
      out.order[3] + 1U, out.order[4] + 1U, out.order[5] + 1U, out.order[6] + 1U,
      out.order[7] + 1U);
    for (unsigned i = 0; i < SA_N_ZONE; ++i)
    {
      ESP_LOGI("SA_ADJUST", "round=%lu G%u current=%ld delta=%+ld target=%ld Pa",
        (unsigned long)frame.round, i + 1, (long)out.current_pa[i], (long)out.adjust_pa[i],
        (long)out.target_pa[i]);
    }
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
  /*
  | 参数 | 当前值 | 含义 |
  |---|---:|---|
  | round | 2 | 气囊压力扫描轮次，当前第 2 轮 |
  | span | 1451ms | G1 和 G8 所采用的压力样本之间的时间差 |
  | imu_age | 25ms | 本轮扫描结束时，IMU 加速度数据已经采集了多久 |
  | state | idle | 算法当前处于空闲状态 |
  | pose | empty | 算法判断当前为空枕 |
  | side | 0 | 未确定左右侧卧方向 |
  | ev | 0x0 | 本轮没有产生算法事件 |
  | conf | 0% | 当前姿态识别置信度 |
  | adjust | 0 | 算法没有提出调压请求 |
  | stack | 6220 | 当前算法任务运行以来的最小剩余栈空间，单位为字节 |
  */
  ESP_LOGI("posture",
    "round=%lu span=%ldms imu_age=%ldms imu_count=%u state=%s pose=%s side=%u ev=0x%x conf=%d%% adjust=%u stack=%u seq=%lu",
    (unsigned long)frame.round, (long)((frame.acquired_us[7] - frame.acquired_us[0]) / 1000),
    (long)((frame.end_us - frame.imu_us) / 1000), (unsigned)frame.imu_count,
    sa_state_name(out.state), sa_pose_name(out.pose), (unsigned)out.side, (unsigned)out.event,
    (int)(out.confidence * 100), (unsigned)out.need_adjust,
    (unsigned)uxTaskGetStackHighWaterMark(NULL), (unsigned long)out.sequence);
#endif
}

/**
 * @brief 串行执行算法，暂停期间不调用任何算法接口，也不处理历史帧。
 */
void posture_service_poll(void)
{
  portENTER_CRITICAL(&s_request_lock);
  if (s_paused)
  {
    portEXIT_CRITICAL(&s_request_lock);
    return;
  }
  s_processing = true;
  portEXIT_CRITICAL(&s_request_lock);
  process_posture_frame();
  portENTER_CRITICAL(&s_request_lock);
  s_processing = false;
  portEXIT_CRITICAL(&s_request_lock);
}
