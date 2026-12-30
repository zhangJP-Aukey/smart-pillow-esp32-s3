/**
 * @file board_pressure.h
 * @brief 压力传感器选型与板级参数。
 * @author zhang
 * @date 2026-12-15
 */
#pragma once
#include <limits.h>

/* 二选一，单颗 XS142 切阀测压或旧板八颗 GZP5859 独立测压。 */
#define BOARD_PRESSURE_SINGLE_SENSOR // 单传感器切阀测量八个气囊
// #define BOARD_PRESSURE_EIGHT_SENSORS //八传感器独立采集
#if defined(BOARD_PRESSURE_SINGLE_SENSOR) == defined(BOARD_PRESSURE_EIGHT_SENSORS)
#error "Select exactly one pressure sensor topology"
#endif

/* 上电补气，0 跳过，1 按目标补气。手动和算法调压独立。 */
#define BOARD_BOOT_AUTO_FILL_ENABLE 0
#if BOARD_BOOT_AUTO_FILL_ENABLE != 0 && BOARD_BOOT_AUTO_FILL_ENABLE != 1
#error "BOARD_BOOT_AUTO_FILL_ENABLE must be 0 or 1"
#endif

#define BOARD_BAG_COUNT 8
#define BOARD_BAG_ALL_MASK ((1U << BOARD_BAG_COUNT) - 1U) /* 八个逻辑气囊的有效位。 */

#ifdef BOARD_PRESSURE_SINGLE_SENSOR
/* 未验证：按现有正压气路配置，待核对完整后缀及实板。 */
#define BOARD_PRESSURE_ADDRESS 0x6D
/* 主路仅一颗 U3 接 CH0，采集数量独立于气囊数。 */
#define BOARD_PRESSURE_SENSOR_COUNT 1

/* 用户确认的接线，未实测。ZV01 公共泄气，ZV02～08 和 VENT 依次对应 G1～G8。 */
#define BOARD_MAIN_SENSOR_INDEX 0U /* U3 主干测压通道。 */
#define BOARD_BAG_MASK(i) (1U << ((i) == 7 ? 10 : (i) + 1))
#define BOARD_RELEASE_INDEX 0U /* ZV01 公共泄气阀在驱动表中的位置。 */
#define BOARD_RELEASE_MASK (1U << BOARD_RELEASE_INDEX)
#define BOARD_FILL_B_INDEX 9U /* 未实测，阀表第 9 号索引为 GV02。 */
/* 用户指定启动目标；100ms 气路稳定时间未实板验证。 */
#define BOARD_BOOT_TARGETS_PA { 3000, 3000, 3000, 3000, 3000, 3000, 3000, 3000 }

/* 气囊初测与轮询。 */
#define BOARD_BAG_SETTLE_MS 100          /* 选通气囊后的初测等待时间，单位 ms。 */
#define BOARD_PRIOR_START_DELAY_MS 10000 /* 启动充气或全部跳过后，等待用户仰卧。 */
#define BOARD_SCAN_START_DELAY_MS 2000   /* 最后一路完成后泵阀全关等待时间。 */
/* 主干残压诊断候选窗口，按关阀命令返回计时，未验证机械关断时间。 */
#define BOARD_MAIN_TRACE_MS 0   /* 正常轮询关闭残压观察，设为 100 可恢复诊断。 */
#define BOARD_SCAN_DWELL_MS 200 /* 每路测压保持时间，连续轮询待实板验证。 */
#define BOARD_SCAN_SLOT_MS (BOARD_SCAN_DWELL_MS + BOARD_MAIN_TRACE_MS)

/* 自然放气候选表，待实板验证。按压差上限升序排列，含上限，不插值。 */
typedef struct
{
  int upper_pa; /* 本档静态压差上限，单位 Pa。 */
  int open_ms;  /* 本段计划开阀时间，单位 ms，零表示免放气。 */
} board_vent_time_t;

/**
 * @brief 根据每段开阀前的静态超压量选择泄气时间。
 * @param[in] excess_pa 气囊静压减去目标压力，单位 Pa。
 * @return 首个匹配档位的开阀毫秒数，末档覆盖所有更大压差。
 */
static inline int board_vent_open_ms(int excess_pa)
{
  static const board_vent_time_t times[] = {
    { 200, 0 },
    { 500, 100 },
    { 1000, 300 },
    { 2000, 600 },
    { 3000, 1000 },
    { INT_MAX, 1500 }, // 覆盖所有大于3000 Pa的压差
  }; /* 各档压差上限与开阀时间。 */
  for (unsigned i = 0; i < sizeof(times) / sizeof(times[0]); ++i)
  {
    if (excess_pa <= times[i].upper_pa)
    {
      return times[i].open_ms;
    }
  }
  return 0;
}

/* 关阀回稳与静态复测。按每段开阀前静压减目标分档，待带载实测。 */
#define BOARD_VENT_LOW_TARGET_PA 1500 /* 低压档目标上限，单位 Pa。 */
#define BOARD_VENT_NEAR_PA 500        /* 接近目标的压差上限，单位 Pa。 */

/*
这三个参数是关闭泄气电磁阀后，等待气压回稳的时间
| 压差情况 | 等待时间 | 设计目的 |
| 距离目标较远 | 800 ms | 加快调节速度 |
| 中间阶段 | 1600 ms | 兼顾速度与精度 |
| 低压且接近目标 | 3200 ms | 等待压力充分回升 |

实际执行时序:
压差较大：
开阀放气 1500ms → 关阀等待 800ms → 复测
压差较小且目标为低压：
开阀放气 100ms → 关阀等待 3200ms → 复测
整个过程中，气囊支路阀保持打开，反复开关的是公共泄气阀 ZV01。
*/
#define BOARD_VENT_FAST_MS 800    /* 常规目标、大压差。 */
#define BOARD_VENT_NORMAL_MS 1600 /* 低压大压差或常规目标小压差。 */
#define BOARD_VENT_SLOW_MS 3200   /* 低压且接近目标，延长回稳等待。 */

#define BOARD_VENT_CHECK_MS 200 /* 两次静态复测的最小间隔，单位 ms。 */

#define BOARD_XS_FULLSCALE_PA 32768 /* V1.1 第 5 页，2^14 < 20000 < 2^15。 */
#else
/* 保留原 GZP5859D-C 配置。 */
/* 旧版八传感器接线及地址须在对应硬件复核。 */
#define BOARD_PRESSURE_ADDRESS 0x58
#define BOARD_PRESSURE_SENSOR_COUNT 8
#endif

#define BOARD_PRESSURE_SENSOR_MASK ((1U << BOARD_PRESSURE_SENSOR_COUNT) - 1U)
#define BOARD_PRESSURE_MIN_PA 0
#define BOARD_PRESSURE_MAX_PA 20000
