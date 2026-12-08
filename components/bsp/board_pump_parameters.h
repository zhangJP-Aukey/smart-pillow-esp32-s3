/**
 * @file board_pump_parameters.h
 * @brief 用户授权的上电充气联调参数，区分临时放行和已验证硬件资格。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#pragma once

/* 用户指定的波形测试目标；不表示压电泵工作点已经过实机验证。 */
#define BOARD_PUMP_FREQUENCY_HZ 20000U
/* 沿用 10 MHz 计时分辨率；20 kHz 对应 500 tick，每半周期 250 tick。 */
#define BOARD_PUMP_RESOLUTION_HZ 10000000U
/* 驱动明确使用 ADC_BITWIDTH_12，原始码范围为 0..4095。 */
#define BOARD_PUMP_ADC_MAX_RAW 4095
/* V0.0.4 第 7 页：NTC 接 3.3 V，R101 下拉，温度升高时采样电压升高。 */
#define BOARD_PUMP_TEMPERATURE_HOT_ABOVE true
/* 用户指定此次仅测上电自动充气，跳过电流及温度 ADC。 */
#define BOARD_PUMP_SKIP_ADC_MONITORING true
/* 用户明确授权：临时放行候选泵阀，不修改 BOARD_CANDIDATE 或各验证标志。 */
#define BOARD_POWER_BRINGUP_ENABLED true
/* 用户指定 2 us 硬件死区；尚未经本板门极波形验证。 */
#define BOARD_PUMP_DEADTIME_NS 2000U
/* 联调候选：升压使能后等待 100 ms；不代表已测得母线稳定。 */
#define BOARD_PUMP_POWER_SETTLE_MS 100U
/* 联调软件轮询期限：超过 100 ms 未推进时进入故障关断。 */
#define BOARD_PUMP_POLL_TIMEOUT_MS 100U
/* 用户指定每路最多运行 60 s，包含供电等待；期限到达按故障处理。 */
#define BOARD_PUMP_MAX_RUN_MS 60000U
/* Boost_EN 同时驱动辅助泵；本次放行包含该共用输出。 */
#define BOARD_PUMP_AUXILIARY_ALLOWED true
