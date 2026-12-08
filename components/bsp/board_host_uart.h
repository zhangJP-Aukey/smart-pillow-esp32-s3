/**
 * @file board_host_uart.h
 * @brief S3 上位机物理串口参数，独立于 GPIO19/20 的 USB 日志口。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#pragma once
#include "board_init.h"
/* 原理图 UART_TX/RX；UART1 通过 GPIO matrix 路由，不占用 USB console。 */
#define BOARD_HOST_UART_PORT 1
#define BOARD_HOST_UART_TX_GPIO BOARD_UART_TX_GPIO
#define BOARD_HOST_UART_RX_GPIO BOARD_UART_RX_GPIO
#define BOARD_HOST_UART_BAUD 115200
