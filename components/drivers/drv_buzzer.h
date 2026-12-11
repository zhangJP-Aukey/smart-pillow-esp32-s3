/**
 * @file drv_buzzer.h
 * @brief 2.7kHz、50%占空比蜂鸣器驱动接口。
 * @author zhang
 * @date 2026-12-11
 */
#pragma once

/* 本驱动统一维护的硬件映射与参数；保留原有参数名及验证状态。 */
#include "board_init.h"
#include "esp_err.h"

/* GPIO1 -> R110 -> Q6(S8050) -> LS1(MLT-8530)，高电平导通。 */
#define BOARD_BUZZER_PWM_GPIO 1
#define BOARD_BUZZER_FREQUENCY_HZ 2700
#define BOARD_BUZZER_IDLE_LEVEL 0
#define BOARD_BUZZER_VALIDATION BOARD_SCHEMATIC
/* 本驱动独占分配LEDC低速timer0/channel0，其他驱动不得复用。 */
#define BOARD_BUZZER_LEDC_SPEED_MODE LEDC_LOW_SPEED_MODE
#define BOARD_BUZZER_LEDC_CLOCK LEDC_USE_XTAL_CLK
#define BOARD_BUZZER_LEDC_TIMER 0
#define BOARD_BUZZER_LEDC_CHANNEL 0
#define BOARD_BUZZER_DUTY_BITS 10
#define BOARD_BUZZER_DUTY_HALF (1U << (BOARD_BUZZER_DUTY_BITS - 1))


/* 兼容现有BSP引脚检查入口，物理映射由本驱动头文件统一管理。 */
#define DRV_BUZZER_PWM_GPIO BOARD_BUZZER_PWM_GPIO

/**
 * @brief 配置LEDC并保持蜂鸣器关闭。
 * @return ESP_OK成功；非Core1或非所有者返回ESP_ERR_INVALID_STATE；其他为SDK错误。
 * @note 由Core1的ui_owner调用；首次调用绑定当前任务为唯一所有者，失败可由原任务重试。
 */
esp_err_t drv_buzzer_init(void);
/**
 * @brief 开始输出标称2700Hz、50%占空比方波，持续到stop调用。
 * @return ESP_OK成功；未初始化或非所有者返回ESP_ERR_INVALID_STATE；其他为SDK错误。
 * @note 只允许初始化时绑定的Core1所有者调用；不隐式初始化，不定义业务鸣叫时长。
 */
esp_err_t drv_buzzer_start(void);
/**
 * @brief 停止PWM并将GPIO1保持为低电平。
 * @return ESP_OK成功；未初始化或非所有者返回ESP_ERR_INVALID_STATE；其他为SDK错误。
 * @note 只允许初始化时绑定的Core1所有者调用；可重复调用。
 */
esp_err_t drv_buzzer_stop(void);
