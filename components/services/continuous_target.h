/**
 * @file continuous_target.h
 * @brief 通信请求和睡姿共用的单路连续调压。
 * @author zhang
 * @date 2026-12-24
 */
#pragma once
#include "board_pressure.h"
#include "pressure_target.h"
#include <stddef.h>
#include <stdint.h>

typedef struct
{
  int32_t target_pa; /* 目标压力，单位 Pa，标定点按压力递增。 */
  int32_t fill_pa;   /* 充气时加到目标上的补偿量，单位 Pa。 */
  int32_t vent_pa;   /* 放气时从目标减去的补偿量，单位 Pa。 */
} board_target_offset_t;

/* 用户指定初值，未实板标定。三列依次为目标压力、充气补偿、放气补偿，单位 Pa。 */
static const board_target_offset_t s_board_target_offsets[] = {
  { 100, 500, 800 },
  { 1000, 500, 800 },
  { 2000, 500, 800 },
  { 3000, 500, 800 },
  { 4000, 500, 800 },
  { 5000, 500, 800 },
  { 6000, 500, 800 },
  { 7000, 500, 800 },
  { 8000, 500, 800 },
  { 9000, 500, 800 },
  { 10000, 500, 800 },
};
#define BOARD_TARGET_OFFSET_COUNT \
  (sizeof(s_board_target_offsets) / sizeof(s_board_target_offsets[0]))

/**
 * @brief 校验请求的目标压力，不将补偿量计入目标范围。
 * @param[in] target 目标压力，单位 Pa。
 * @return 目标在允许范围内时为真。
 */
static inline bool target_in_range(int32_t target)
{
  return target >= PILLOW_TARGET_MIN_PA && target <= PILLOW_TARGET_MAX_PA;
}

/**
 * @brief 在相邻标定点间按方向插值，结果四舍五入到整数 Pa。
 * @param[in] pair 按压力递增的两个相邻标定点。
 * @param[in] pa 区间内的目标压力，单位 Pa。
 * @param[in] fill 充气为真，放气为假。
 * @return 当前方向的补偿量，单位 Pa。
 *
 *
 *                P-P₁
  C(P)=C₁+(C₂-C₁)─────
                  P₂-P₁
 */
static inline int32_t offset_lerp(const board_target_offset_t *pair, int32_t pa, bool fill)
{
  const int32_t low = fill ? pair[0].fill_pa : pair[0].vent_pa;          /* 左端补偿。 */
  const int32_t high = fill ? pair[1].fill_pa : pair[1].vent_pa;         /* 右端补偿。 */
  const int32_t span = pair[1].target_pa - pair[0].target_pa;            /* 标定点间距。 */
  const int32_t pos = pa - pair[0].target_pa;                            /* 目标距左端的压力差。 */
  const int64_t sum = (int64_t)low * (span - pos) + (int64_t)high * pos; /* 加权和。 */
  return (int32_t)((sum + span / 2) / span);
}

/**
 * @brief 八路按目标压力查询同一张双向补偿表。
 * @param[in] target 目标压力，单位 Pa。
 * @param[in] fill 充气为真，放气为假。
 * @return 对应方向补偿值，单位 Pa，表外取最近端点。
 */
static inline int32_t target_offset(int32_t target, bool fill)
{
  const board_target_offset_t *point = s_board_target_offsets; /* 当前区间左端。 */
  for (size_t i = 1; i < BOARD_TARGET_OFFSET_COUNT && target > point->target_pa; ++i)
  {
    if (target <= s_board_target_offsets[i].target_pa)
    {
      return offset_lerp(point, target, fill);
    }
    point = &s_board_target_offsets[i];
  }
  if (fill)
  {
    return point->fill_pa;
  }
  return point->vent_pa;
}

/**
 * @brief 按动作方向计算截止压力，并限制在传感器有效量程内。
 * @param[in] target 目标压力，单位 Pa。
 * @param[in] fill 充气为真，放气为假。
 * @return 截止压力，单位 Pa。
 */
static inline int32_t target_cutoff(int32_t target, bool fill)
{
  const int64_t offset = target_offset(target, fill);              /* 本次动作的标定补偿。 */
  const int64_t cutoff = fill ? target + offset : target - offset; /* 限幅前的截止值。 */
  if (cutoff < BOARD_PRESSURE_MIN_PA)
  {
    return BOARD_PRESSURE_MIN_PA;
  }
  if (cutoff > BOARD_PRESSURE_MAX_PA)
  {
    return BOARD_PRESSURE_MAX_PA;
  }
  return (int32_t)cutoff;
}

#ifdef BOARD_PRESSURE_SINGLE_SENSOR
#include "drv_pump.h"
#include "drv_valve.h"
#include "sensor_service.h"
#include "esp_timer.h"
#include "sdkconfig.h"

typedef enum
{
  RUN_SELECT,      /* 选通支路。 */
  RUN_MEASURE,     /* 等待初测。 */
  RUN_FILL,        /* 连续充气。 */
  RUN_VENT,        /* 单段自然泄气。 */
  RUN_VENT_SETTLE, /* 保持支路并等待回稳。 */
  RUN_VENT_CHECK,  /* 复核静态压力。 */
  RUN_DONE,        /* 免调或到达截止值。 */
  RUN_TIMEOUT,     /* 单路超时。 */
  RUN_STALE,       /* 数据无效。 */
  RUN_FAULT        /* 执行器异常。 */
} target_run_state_t;

typedef struct
{
  target_run_state_t state; /* 执行阶段。 */
  unsigned channel;         /* 零基气囊编号。 */
  int32_t target;           /* 目标压力，单位 Pa。 */
  int64_t start_us;         /* 选通时刻，单位微秒。 */
  int32_t before;           /* 初测压力，单位 Pa。 */
  int32_t last;             /* 最后动态读数，单位 Pa。 */
  int32_t cutoff;           /* 动态截止压力，单位 Pa。 */
  int64_t vent_due_us;      /* 本段关阀或复测时刻，单位微秒。 */
  int32_t open_ms;          /* 本段计划泄气时间，单位 ms。 */
  int32_t settle_ms;        /* 本段关泄气阀后的等待时间，单位毫秒。 */
  int32_t check_pa;         /* 上次静态压力，单位 Pa。 */
} target_run_t;

/**
 * @brief 按静态超压量查表选择单段放气时间。
 * @param[in,out] run 当前气囊调压进度。
 * @return 免放气、泄气状态或阀故障。
 */
static inline target_run_state_t target_vent_start(target_run_t *run)
{
  const int32_t excess = run->last - run->target; /* 超压量，单位 Pa。 */
  run->open_ms = board_vent_open_ms(excess);
  if (run->open_ms == 0)
  {
    return RUN_DONE;
  }
  /* 每次按开阀前静压分档，避免主干瞬降干扰下一次复测。 */
  if (run->target <= BOARD_VENT_LOW_TARGET_PA)
  {
    run->settle_ms = excess <= BOARD_VENT_NEAR_PA ? BOARD_VENT_SLOW_MS : BOARD_VENT_NORMAL_MS;
  }
  else
  {
    run->settle_ms = excess <= BOARD_VENT_NEAR_PA ? BOARD_VENT_NORMAL_MS : BOARD_VENT_FAST_MS;
  }
  if (drv_valve_set_common(run->channel, DRV_VALVE_ROUTE_VENT, true) != ESP_OK)
  {
    return RUN_FAULT;
  }
  run->vent_due_us = esp_timer_get_time() + (int64_t)run->open_ms * 1000;
  return RUN_VENT;
}

/**
 * @brief 由 Core 1 所有者推进单路连续调压。
 * @param[in,out] run 首次调用前清零并填写通道、目标和泵上限。
 * @param[in] pump 本轮泵状态。
 * @return 下一阶段，终态由调用者本轮立即停泵关阀并检查结果。
 */
static inline target_run_state_t target_run_poll(target_run_t *run, const drv_pump_status_t *pump)
{
  const unsigned i = run->channel;          /* 当前支路。 */
  const bool fill = run->state == RUN_FILL; /* 是否正在充气。 */
  const bool vent = run->state == RUN_VENT; /* 是否正在泄气。 */
  /* 驱动可在同一截止时刻先关泵，仍按单路超时收尾。 */
  if (run->state != RUN_SELECT && esp_timer_get_time() >= PILLOW_TARGET_DEADLINE_US(run->start_us))
  {
    return RUN_TIMEOUT;
  }
  const bool pumping =
    pump->state == DRV_PUMP_STARTING || pump->state == DRV_PUMP_RUNNING; /* 泵已启动。 */
  drv_valve_status_t valve;                                              /* 阀命令快照。 */
  uint16_t expected = 0;                                                 /* 预期阀状态。 */
  if (run->state != RUN_SELECT)
  {
    expected = BOARD_BAG_MASK(i);
    if (fill)
    {
      expected |= DRV_VALVE_GV02_MASK;
    }
    if (vent)
    {
      expected |= BOARD_RELEASE_MASK;
    }
  }
  if (drv_valve_get_status(&valve) != ESP_OK || !valve.initialized || valve.faulted ||
    valve.inhibited || valve.commanded_mask != expected || (fill && !pumping) ||
    (!fill && (pump->state != DRV_PUMP_STOPPED || !pump->outputs_commanded_off)))
  {
    return RUN_FAULT;
  }
  if (run->state == RUN_SELECT)
  {
    if (!target_in_range(run->target) ||
      drv_valve_select_route(i, DRV_VALVE_ROUTE_INFLATE) != ESP_OK)
    {
      return RUN_FAULT;
    }
    run->start_us = esp_timer_get_time();
    return RUN_MEASURE;
  }
  pillow_pressure_frame_t frame;                                         /* 主干压力快照。 */
  const esp_err_t err = sensor_service_get_pressure_frame(&frame);       /* 读取结果。 */
  const int64_t now = esp_timer_get_time();                              /* 单调时钟。 */
  const int64_t age = (int64_t)CONFIG_PILLOW_SNAPSHOT_MAX_AGE_MS * 1000; /* 最大样本龄期。 */
  const pillow_pressure_sample_t *sample = &frame.channel[BOARD_MAIN_SENSOR_INDEX]; /* 主干样本。 */
  if (err != ESP_OK || !(frame.valid_mask & (1U << BOARD_MAIN_SENSOR_INDEX)) || !sample->valid ||
    sample->error != PRESSURE_OK || sample->logical_channel != BOARD_MAIN_SENSOR_INDEX ||
    sample->acquired_us <= 0 || sample->acquired_us > now || now - sample->acquired_us > age ||
    frame.published_us <= 0 || frame.published_us > now || now - frame.published_us > age)
  {
    return RUN_STALE;
  }
  const int64_t pa = (int64_t)sample->unfiltered_pa - sample->zero_offset_pa; /* 校零压力。 */
  if (pa < BOARD_PRESSURE_MIN_PA || pa > BOARD_PRESSURE_MAX_PA)
  {
    return RUN_STALE;
  }
  run->last = (int32_t)pa;
  if (now >= PILLOW_TARGET_DEADLINE_US(run->start_us))
  {
    return RUN_TIMEOUT;
  }
  if (fill)
  {
    if (pa >= run->cutoff)
    {
      return RUN_DONE;
    }
    return run->state;
  }
  if (vent)
  {
    /* 本段按时间关阀，主干瞬降不提前结束，保持支路选通以复测。 */
    if (now < run->vent_due_us)
    {
      return RUN_VENT;
    }
    if (drv_valve_set_common(i, DRV_VALVE_ROUTE_VENT, false) != ESP_OK)
    {
      return RUN_FAULT;
    }
    run->vent_due_us = esp_timer_get_time() + (int64_t)run->settle_ms * 1000;
    return RUN_VENT_SETTLE;
  }
  if (run->state == RUN_VENT_SETTLE || run->state == RUN_VENT_CHECK)
  {
    if (sample->acquired_us < run->vent_due_us)
    {
      return run->state;
    }
    const int32_t previous = run->check_pa;       /* 上次静态压力，单位 Pa。 */
    const int32_t tol = PILLOW_VENT_TOLERANCE_PA; /* 两次放气复测各自的目标容差，单位 Pa。 */
    run->check_pa = run->last;
    run->vent_due_us = sample->acquired_us + (int64_t)BOARD_VENT_CHECK_MS * 1000;
    /* 两份新样本需一致，偏低时只等待回升，沿用本路总期限。 */
    if (run->state == RUN_VENT_SETTLE || pa > previous + PILLOW_TARGET_TOLERANCE_PA ||
      pa < previous - PILLOW_TARGET_TOLERANCE_PA || pa < run->target - tol)
    {
      return RUN_VENT_CHECK;
    }
    if (pa > run->target + tol && previous > run->target + tol)
    {
      return target_vent_start(run);
    }
    if (pa <= run->target + tol && previous >= run->target - tol && previous <= run->target + tol)
    {
      return RUN_DONE;
    }
    return RUN_VENT_CHECK;
  }
  if (sample->acquired_us < run->start_us + (int64_t)BOARD_BAG_SETTLE_MS * 1000)
  {
    return RUN_MEASURE;
  }
  run->before = run->last;
  const int32_t diff = run->target - run->before; /* 仅在初测时判断容差。 */
  if (diff >= -PILLOW_TARGET_TOLERANCE_PA && diff <= PILLOW_TARGET_TOLERANCE_PA)
  {
    return RUN_DONE;
  }
  if (diff > 0)
  {
    run->cutoff = target_cutoff(run->target, true);
    if (drv_valve_enable_fill_b(i) != ESP_OK ||
      drv_pump_run_until(PILLOW_TARGET_DEADLINE_US(run->start_us)) != ESP_OK)
    {
      return RUN_FAULT;
    }
    return RUN_FILL;
  }
  return target_vent_start(run);
}
#endif
