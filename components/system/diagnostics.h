/**
 * @file diagnostics.h
 * @brief 诊断接口声明。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#pragma once
/**
 * @brief 读取芯片核心数、Flash 和 PSRAM 容量，输出分区与板级安全状态并调用运行诊断。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void diagnostics_boot(void);
/**
 * @brief 保留任务与压力运行诊断输出逻辑；当前诊断主体位于停用分支，不在运行时执行。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void diagnostics_report(void);
