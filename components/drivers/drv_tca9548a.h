/**
 * @file drv_tca9548a.h
 * @brief tca9548a接口声明。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#pragma once

/* Matrix Airbag Pillow V0.0.4 schematic. Edit physical pins here. */
#define DRV_TCA9548A_RESET_GPIO 2

#include "drv_i2c.h"
/**
 * @brief 初始化 I2C 主总线，并在总线锁内完成 TCA9548A 复位及默认全通道关闭。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_tca9548a_init(void);
/* -1 upstream only; 0..7 ONE downstream channel. Select/callback/OFF share one mutex.
 * No public selection is allowed to outlive its protected operation. */
/**
 * @brief 校验上游或下游通道编号，通过 I2C 锁串行完成选路、操作回调和关闭通道。
 * @param[in] channel 通道。
 * @param[in] operation 操作。
 * @param[in,out] context 上下文。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_tca9548a_execute(int channel, drv_i2c_operation_t operation, void *context);
/**
 * @brief 执行目标通道的选择及读回自检，事务结束即关闭通道，不保留选通状态。
 * @param[in] channel 通道。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_tca9548a_select_channel(int channel); /* Select/verify/OFF self-test. */
/**
 * @brief 通过受锁保护的上游事务将 TCA9548A 下游通道全部关闭。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_tca9548a_disable_all(void);
/**
 * @brief 通过统一 I2C 事务入口加锁，复位总线及复用器并恢复全通道关闭状态。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_tca9548a_reset(void);
/**
 * @brief 校验位图指针，在指定复用器通道内扫描 I2C 地址，结束后关闭通道。
 * @param[in] channel 通道。
 * @param[out] bitmap 位图。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_tca9548a_scan(int channel, uint8_t bitmap[16]);
