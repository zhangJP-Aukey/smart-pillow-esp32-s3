/**
 * @file pillow_drivers.h
 * @brief drivers接口声明。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#pragma once
#include "esp_err.h"
#include "drv_pump.h"
#include "drv_adc.h"
#include "drv_valve.h"
#include "drv_buzzer.h"
#include "drv_rgb.h"
/**
 * @brief 加载并校验总线配置，创建互斥锁和 ESP-IDF I2C 主总线，不启用内部上拉。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_i2c_init(void);
/**
 * @brief 初始化 I2C 主总线，并在总线锁内完成 TCA9548A 复位及默认全通道关闭。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_tca9548a_init(void);
/**
 * @brief 加载压力配置并校验八路复用器映射无重复，初始化 TCA9548A 并清空通道采样状态。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_pressure_init(void);
/**
 * @brief 加载配置并准备输入资源，在总线锁内初始化 QMA6100，按需启用中断并记录就绪时间。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_qma6100_init(void);
