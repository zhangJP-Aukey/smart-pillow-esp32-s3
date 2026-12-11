/**
 * @file fault_mapping.h
 * @brief 现有压力与执行器诊断的协议映射入口。
 * @author zhang
 * @date 2026-12-10
 */
#pragma once
/**
 * @brief 在Core1执行器任务中读取软件快照并更新协议活动故障。
 * @return 无返回值。
 * @note 不访问GPIO，不新增阈值或解除驱动锁存。
 */
void fault_mapping_poll(void);
