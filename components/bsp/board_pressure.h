/**
 * @file board_pressure.h
 * @brief 压力传感器选型与板级参数。
 * @author zhang
 * @date 2026-12-15
 */
#pragma once

/* 默认 XS142D020，注释下一行切回 GZP5859D-C。 */
#define BOARD_USE_XS142

#ifdef BOARD_USE_XS142
/* 未验证：按现有正压气路配置，待核对完整后缀及实板。 */
#define BOARD_PRESSURE_ADDRESS 0x6D
/* 主路仅一颗 U3 接 CH0，采集数量独立于气囊数。 */
#define BOARD_ZONE_COUNT 1
/* 临时 G1 充放气测试，注释下一行恢复单次充气。 */
// #define PILLOW_G1_CYCLE_TEST

/* 用户确认的接线，未实测。ZV01 公共泄气，ZV02～08 和 VENT 依次对应 G1～G8。 */
#ifndef PILLOW_G1_CYCLE_TEST
#define BOARD_SHARED_BOOT_TEST
#endif
#define BOARD_BAG_COUNT 8
#define BOARD_BAG_ALL_MASK ((1U << BOARD_BAG_COUNT) - 1U) /* 八路逻辑气囊，不是物理传感器掩码。 */
#define BOARD_MAIN_SENSOR_INDEX 0U                        /* U3 主干测压通道。 */
#define BOARD_BAG_MASK(i) (1U << ((i) == 7 ? 10 : (i) + 1))
#define BOARD_RELEASE_INDEX 0U /* ZV01 公共泄气阀在驱动表中的位置。 */
#define BOARD_RELEASE_MASK (1U << BOARD_RELEASE_INDEX)
#define BOARD_FILL_B_INDEX 9U /* 未实测，阀表第 9 号索引为 GV02。 */
/* 用户指定启动目标及偏移；100ms 气路稳定时间未实板验证。 */
#define BOARD_BOOT_TARGETS_PA { 3000, 3000, 3000, 3000, 3000, 3000, 3000, 3000 }
#define BOARD_BOOT_OFFSET_PA 500
#define BOARD_BAG_SETTLE_MS 100          /*切换阀门后等待气压稳定的时间.*/
#define BOARD_PRIOR_START_DELAY_MS 10000 /* 启动充气或全部跳过后，等待用户仰卧。 */
#define BOARD_SCAN_START_DELAY_MS 2000   /* 最后一路完成后泵阀全关等待时间。 */
/* 主干残压诊断候选窗口，按关阀命令返回计时，未验证机械关断时间。 */
#define BOARD_MAIN_TRACE_MS 0 /* 正常轮询关闭残压观察，设为 100 可恢复诊断。 */
#define BOARD_SCAN_SLOT_MS (BOARD_SCAN_DWELL_MS + BOARD_MAIN_TRACE_MS)
#define BOARD_SCAN_DWELL_MS 200 /* 每路测压保持时间，连续轮询待实板验证。 */
#define BOARD_TEST_FILL_PA 5000
#define BOARD_TEST_VENT_PA 500
#define BOARD_TEST_HOLD_MS 10000
#define BOARD_INFLATE_MASK BOARD_BAG_MASK(0)
#define BOARD_VENT_MASK (BOARD_RELEASE_MASK | BOARD_INFLATE_MASK)
/* 未实板验证：按驱动阀表索引置位，抽气时只打开 ZV02、GV01 和 GV02。 */
#define BOARD_EXTRACT_MASK (BOARD_INFLATE_MASK | (1U << 8) | (1U << 9))
#define BOARD_XS_FULLSCALE_PA 32768 /* V1.1 第 5 页，2^14 < 20000 < 2^15。 */
#else
/* 保留原 GZP5859D-C 配置。 */
#define BOARD_PRESSURE_ADDRESS 0x58
#define BOARD_ZONE_COUNT 8
#endif

#define BOARD_ZONE_MASK ((1U << BOARD_ZONE_COUNT) - 1U)
#define BOARD_PRESSURE_MIN_PA 0
#define BOARD_PRESSURE_MAX_PA 20000
