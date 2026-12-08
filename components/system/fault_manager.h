/**
 * @file fault_manager.h
 * @brief 故障 管理器接口声明。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#pragma once
#include <stdint.h>
/**
 * @brief 将系统故障位合并到锁存位图，设置故障事件并通知执行器任务处理。
 * @param[in] bits bits。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void fault_manager_latch(uint32_t bits);
/**
 * @brief 读取当前锁存的系统故障位图，供系统诊断及控制路径查询。
 * @return 返回 uint32_t 类型的计算或查询结果，具体取值见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
uint32_t fault_manager_get(void);
