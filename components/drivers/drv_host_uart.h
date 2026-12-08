/**
 * @file drv_host_uart.h
 * @brief 上位机 UART 驱动接口，协议服务不直接管理 UART 外设或引脚。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#pragma once
#include <stddef.h>
#include "esp_err.h"
/**
 * @brief 按 BSP 配置安装独立 UART 的收发缓冲区和事件队列，失败时释放外设资源。
 * @return ESP_OK 成功，其他值为配置或资源错误。
 * @note 由 Core0 通信初始化阶段调用，不接触泵阀。
 */
esp_err_t drv_host_uart_init(void);
/**
 * @brief 等待接收事件并取出一批字节，线路或缓冲区错误时清空接收状态并返回负值。
 * @param[out] data 接收缓冲区。
 * @param[in] capacity 缓冲区容量。
 * @return 正数为字节数，0为暂无数据，负数为接收错误。
 * @note 由唯一串口协议任务调用；最多等待约10ms。
 */
int drv_host_uart_read(char *data, size_t capacity);
/**
 * @brief 将已组装的完整协议帧写入 UART，返回实际入队的发送字节数。
 * @param[in] data 帧数据。
 * @param[in] size 字节数。
 * @return 实际发送长度或负错误值。
 * @note 仅串口协议任务发送，不与 console 混用。
 */
int drv_host_uart_write(const char *data, size_t size);
