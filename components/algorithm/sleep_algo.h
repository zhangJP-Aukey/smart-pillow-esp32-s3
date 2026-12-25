/**
 * @file sleep_algo.h
 * @brief 睡姿算法参数、上下文及接口。
 * @author zhang
 * @date 2026-12-24
 */
#ifndef SLEEP_ALGO_H
#define SLEEP_ALGO_H

#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

#define SA_ALGO_VERSION "baseline-specialists-3.5.0"
#define SA_N_ZONE 8
#define SA_N_CLASS 3
/* All modules must be rebuilt together: these settings change sizeof(sa_ctx_t). */
#define SA_RING 16
#ifndef SA_WIN
#define SA_WIN 8
#endif
#if SA_WIN < 4 || SA_WIN > SA_RING
#error "SA_WIN must fit the pressure ring and cover at least 4 frames"
#endif
#define SA_FEAT_DIM 32
#ifndef SA_LIB_FRAMES
#define SA_LIB_FRAMES 40
#endif
#define SA_LIB_STRIDE 4
#if SA_LIB_FRAMES < SA_WIN || SA_LIB_FRAMES > 65535
#error "SA_LIB_FRAMES must fit lib_n and contain at least one window"
#endif
/* Keep a fixed stride. Use equal, non-overlapping folds at opposite ends. */
#define SA_LIB_WINDOWS ((SA_LIB_FRAMES - SA_WIN) / SA_LIB_STRIDE + 1)
#define SA_LIB_GAP ((SA_WIN - 1) / SA_LIB_STRIDE)
#define SA_HALF_WINDOWS ((SA_LIB_WINDOWS - SA_LIB_GAP) / 2)
#if SA_HALF_WINDOWS < 2
#error \
  "Increase SA_LIB_FRAMES: each disjoint fold needs at least two windows for multi-prototype inference"
#endif
#define SA_CV_WINDOWS (4 * SA_HALF_WINDOWS)
#define SA_NETWORKS 20
#define SA_N_SEED 4
#define SA_SVM_WIN 10

/* Maximum capacity per scan. Pass only real samples in chronological order. */
#define SA_IMU_AXES 3
#ifndef SA_IMU_SAMPLES_PER_FRAME
#define SA_IMU_SAMPLES_PER_FRAME 128
#endif
#if SA_IMU_SAMPLES_PER_FRAME < 1 || SA_IMU_SAMPLES_PER_FRAME > UINT16_MAX
#error "SA_IMU_SAMPLES_PER_FRAME must fit a positive uint16_t"
#endif

/* Per-zone peak-to-peak limit (Pa) for personal library registration only. */
#ifndef SA_PRIOR_STABLE_PA
#define SA_PRIOR_STABLE_PA 1100.0f
#endif

/* Online stability: maximum peak-to-peak pressure per zone (Pa).
 * sa_config_default sets stable_pa from this value. Does not affect priors. */
#ifndef SA_STABLE_PA
#define SA_STABLE_PA 300.0f
#endif

/* Skip N pressure frames AFTER the TURN frame. Zero skips only the trigger.
 * settle_timeout_frames must cover transient_frames + stable_frames. */
#ifndef SA_TRANSIENT_FRAMES
#define SA_TRANSIENT_FRAMES 4
#endif
#if SA_TRANSIENT_FRAMES < 0 || SA_TRANSIENT_FRAMES > UINT16_MAX
#error "SA_TRANSIENT_FRAMES must fit uint16_t"
#endif

#define SA_OK 0
#define SA_ERR_PARAM 1
#define SA_ERR_ENUM 2
#define SA_ERR_NOT_READY 3
#define SA_PRIOR_ERR_COUNT (-1)
#define SA_PRIOR_ERR_UNSTABLE (-2)

#define SA_POSE_EMPTY 0
#define SA_POSE_UP 1
#define SA_POSE_SIDE 2
#define SA_POSE_UNKNOWN 3

#define SA_SIDE_UNKNOWN 0
#define SA_SIDE_LEFT 1
#define SA_SIDE_RIGHT 2

#define SA_ST_IDLE 0
#define SA_ST_SETTLE 1
#define SA_ST_MONITOR 2

#define SA_EV_NONE 0x0000u
#define SA_EV_OCCUPY 0x0001u
#define SA_EV_LEAVE 0x0002u
#define SA_EV_TURN 0x0004u
#define SA_EV_RECOGNIZED 0x0008u
#define SA_EV_POSE_CHANGED 0x0010u
#define SA_EV_ADJUST 0x0020u
#define SA_EV_CLAMPED 0x0040u
#define SA_EV_REJECT 0x0080u
#define SA_EV_TIMEOUT 0x0100u
#define SA_EV_TURN_RESULT 0x0400u

#define SA_LIB_NONE 0
#define SA_LIB_READY 2

  typedef struct
  {
    uint8_t gender;
    float height_cm;
    float weight_kg;
  } sa_user_t;

  typedef struct
  {
    float occ_on_pa;
    float occ_off_pa;
    uint16_t occ_on_frames;
    uint16_t occ_off_frames;
    float turn_delta_th;       /* g: adjacent fresh IMU samples, default 0.030 */
    float turn_var_th;         /* deprecated, ignored */
    float turn_peak_th;        /* deprecated, ignored */
    uint16_t turn_frames;      /* consecutive IMU comparisons; default 1 */
    uint16_t transient_frames; /* Discard this many frames after TURN. */
    uint16_t stable_frames;
    uint16_t settle_timeout_frames; /* Includes discarded frames. */
    float stable_pa;
    float prior_stable_pa;
    float conf_th;
    float margin_th;
    float side_dir_th;
    float contact_pa;
    uint8_t use_lib;
    uint8_t reserved[3];
  } sa_config_t;

  typedef struct
  {
    uint16_t event;
    uint8_t pose;
    uint8_t side;
    uint8_t state;
    uint8_t lib_state;
    uint8_t need_adjust;
    uint8_t turn_detected;
    uint8_t turn_result_ready;
    uint8_t loaded_mask;
    uint8_t order[SA_N_ZONE];
    float confidence;
    float probabilities[SA_N_CLASS];
    int32_t current_pa[SA_N_ZONE];
    float initial_pa[SA_N_ZONE];
    float pressure_change_pa[SA_N_ZONE];
    int32_t adjust_pa[SA_N_ZONE];
    uint32_t sequence;
    /* G1..G8 absolute actuator targets (Pa), valid only for SA_OK + need_adjust.
     * current_pa + adjust_pa, without clipping. Check device limits before use.
     * Never pass target_pa as a baseline or as a writeback delta. */
    int32_t target_pa[SA_N_ZONE];
  } sa_out_t;

  typedef struct
  {
    float mean[8], scale[8], ref[2][8], raw_ref[2][8], reliability;
  } sa_stats_t;

  /* 中间工作区：所有大数组都放在调用方分配的 ctx 里，推理路径不再占用任务栈。 */
  typedef struct
  {
    float ch[SA_WIN][3][4][3], ph[SA_WIN][12]; /* ?????????? */
  } sa_window_t;

  typedef struct
  {
    sa_window_t win;
    float z[SA_WIN][32]; /* 时间汇聚输入 */
    float fx[16][2][2];  /* 主干特征图 */
    float ftmp[96];
    float xh[16][2], xw[16][2];
    float hid[4][4];
    float ah[16][2], aw[16][2];
    float fa[288], fb[288];                 /* V1 浅层拼接 */
    float res_a[64], res_d[64];             /* 残差块 */
    float p[2 * SA_LIB_WINDOWS][SA_N_ZONE]; /* ???????????? */
    float cv[2][SA_CV_WINDOWS];             /* ??????? */
    sa_stats_t halves[2];
    float gbuf[SA_RING][SA_N_ZONE]; /* 最近若干帧气压副本 */
  } sa_work_t;

/* All translation units must use the same SA_ENABLE_LOG value. */
#ifndef SA_ENABLE_LOG
#define SA_ENABLE_LOG 1
#endif

  /* 上下文由调用方静态分配；字段属于实现细节。 */
  typedef struct
  {
    sa_config_t cfg;
    sa_user_t user;
    uint8_t user_ready;
    uint8_t initial_ready;
    uint8_t occupied;
    uint8_t state;
    uint8_t pose;
    uint8_t side;
    uint8_t lib_state;
    uint8_t pending_recog;
    uint8_t pending_turn_report;
    uint16_t occ_count;
    uint16_t discard_left;
    uint8_t quiet_count;
    uint16_t settle_wait;
    uint16_t turn_cnt;
    uint16_t ring_len;
    uint16_t ring_head;
    uint16_t svm_len;
    uint16_t svm_head;
    uint32_t seq;
    float initial_pa[SA_N_ZONE];
    float ring_g[SA_RING][SA_N_ZONE];
    float ring_init[SA_RING][SA_N_ZONE];
    float imu_prev[SA_IMU_AXES]; /* ?????????????? */
    uint8_t imu_ready;
    uint8_t recovering; /* First stable recheck cannot request adjustment. */

    float svm[SA_SVM_WIN]; /* legacy reserved, unused */
    uint16_t lib_n[2];
    float lib_g[2][SA_LIB_FRAMES][SA_N_ZONE]; /* ??????????? */
    float lib_init[2][SA_N_ZONE];
    uint8_t lib_init_set[2];
    float proto[SA_NETWORKS][8][SA_FEAT_DIM];
    float scratch[4 * SA_LIB_WINDOWS][SA_FEAT_DIM]; /* ??????????? */
    sa_stats_t stats;
    float quality_delta;
    uint8_t wb_active;
    uint8_t manual_hold;
    sa_work_t work;
  } sa_ctx_t;

  void sa_config_default(sa_config_t *cfg);
  /* 单实例可直接使用 sa_default_ctx。多实例各自提供静态上下文。
   * 当前设定值保存在 ctx->initial_pa，调用方只读。 */
  extern sa_ctx_t sa_default_ctx;
  extern const float sa_default_initial_pa[SA_N_ZONE];
  /* 默认配置 + 必填用户 + 8 路基准（NULL 代表各 4000 Pa）。
   * 0 成功并重置会话、个人库，1 参数错误。 */
  int sa_init_default(sa_ctx_t *ctx, const sa_user_t *user, const float initial_pa[SA_N_ZONE]);
  /* 设备确认完成后仅调用一次，传 G1..G8 实际设定增量（有符号 Pa）。
   * 0 成功，1 空指针或新基准越界，3 尚未就绪。失败不改变基准。 */
  int sa_writeback_adjustment(sa_ctx_t *ctx, const int32_t applied_pa[SA_N_ZONE]);
  /* Call sa_init or sa_init_default first. Non-NULL pointers must reference valid, sufficiently
   * sized objects; input/output buffers must not overlap ctx or each other. ctx fields are private
   * and must not be edited or used concurrently. Errors from process/infer clear a valid output
   * buffer; no action is valid. Pressure inputs must be finite and within [0, 20000] Pa.
   * Accelerometer bounds protect arithmetic only; caller checks sensor range. */
  int sa_init(sa_ctx_t *ctx, const sa_config_t *cfg);
  int sa_set_user(sa_ctx_t *ctx, const sa_user_t *user);
  float sa_recommend_shoulder_mm(uint8_t gender, float height_cm, float weight_kg);

  /* 仅设置已核实的未受载基准。成功后解除待回写锁，禁止逐帧调用。 */
  int sa_set_initial_pressure(sa_ctx_t *ctx, const float initial_pa[SA_N_ZONE]);

  /* 0=本批成功，1=空指针，2=姿势非法，3=未就绪，-1=帧数错误，-2=气压非法或不稳。 */
  // clang-format off
  int sa_set_pose_prior(sa_ctx_t *ctx, int pose, const float samples[][SA_N_ZONE], int sample_count);
  // clang-format on
  void sa_clear_pose_priors(sa_ctx_t *ctx);

  /* Invalidate all live samples, pending motion and confirmation counts.
   * Preserve user, library, pressure baseline, hold, outstanding writeback,
   * sequence and last confirmed occupancy/pose. The first stable recheck
   * cannot issue adjustment. Call serially on a device-detected gap BEFORE
   * the first new sample. Never use this as an actuator acknowledgement. */
  void sa_reset_window(sa_ctx_t *ctx);

  /* One fresh complete pressure scan plus its ordered IMU batch per call.
   * air_active=1 if ANY inflation/deflation since last accepted sample.
   * If reporting paused, latch 1 through the first resumed call, then send
   * fresh idle samples. Never replay stale pressure to fill a gap.
   * Pressure is int32_t Pa. IMU compares adjacent samples within the batch and
   * across batches. Only rows [0, imu_count) are read. No padding required.
   * imu_count must be 1..SA_IMU_SAMPLES_PER_FRAME and fit the supplied buffer.
   * Pending departure blocks both motion paths, recognition and adjustment.
   * Motion: last 4 frames, >=2 ranges >500 Pa or any >1000 Pa.
   * SA_EV_TURN indicates a candidate only. */
  // clang-format off
  int sa_process(sa_ctx_t *ctx, const int32_t pressure_pa[SA_N_ZONE], const float accel_g[][SA_IMU_AXES], uint16_t imu_count, uint8_t air_active, sa_out_t *out);
  // clang-format on

  /* 独立窗口按末帧压差总和 > occ_on_pa 判在枕，实时接口沿用迟滞。 */
  // clang-format off
  int sa_infer_window(sa_ctx_t *ctx, const float samples[][SA_N_ZONE], int n, float probabilities[SA_N_CLASS]);
  // clang-format on

  /* Nonzero inhibits new automatic requests until explicitly cleared.
   * The device owns the duration and must stop active hardware separately. */
  void sa_set_manual_hold(sa_ctx_t *ctx, uint8_t enable);
  const char *sa_pose_name(int pose);
  const char *sa_state_name(int state);
  /* 整体等压条件下的压力—枕面相对高度标定：4x6 气囊+记忆棉。
   * 1000–5400 Pa <-> 0–39 mm，1000 Pa 为相对零点，非单气囊绝对厚度。
   * 有限越界值裁剪；非有限输入返回 NAN。反查平台返回最低压力。
   * 当前分区调压沿用此整体等压曲线，独立分区/人体负载效果尚未验证。 */
  float sa_cal_height(float pressure_pa);
  float sa_cal_pressure(float height_mm);
  /* 目标变化量正值升高、负值降低；返回带符号气压变化量 Pa。
   * 超范围目标裁剪；delta_mm=0 时保留范围内当前压力。 */
  float sa_cal_adjust_pa(float initial_pa, float delta_mm);

  // clang-format off
  static inline void sa_apply_adjustment(float initial_pa[SA_N_ZONE], const int32_t adjust_pa[SA_N_ZONE])
  // clang-format on
  {
    if (!initial_pa || !adjust_pa)
    {
      return;
    }
    for (int i = 0; i < SA_N_ZONE; ++i)
    {
      initial_pa[i] += (float)adjust_pa[i];
    }
  }

  /* G1..G8 -> FMEA/APP: L0,L1,A1,A2,A3,B1,B2,B3 */
  static inline void sa_g_to_fmea_ch(const float g[SA_N_ZONE], float ch[SA_N_ZONE])
  {
    if (!g || !ch)
    {
      return;
    }
    const float tmp[SA_N_ZONE] = { g[7], g[6], g[5], g[4], g[3], g[0], g[1], g[2] };
    for (int i = 0; i < SA_N_ZONE; ++i)
    {
      ch[i] = tmp[i];
    }
  }

#ifdef __cplusplus
}
#endif
#endif
