/**
 * @file fault_manager.c
 * @brief 故障 管理器实现。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#include "fault_manager.h"
#include "event_manager.h"
#include "task_manager.h"
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED; /* s_lock：锁。 */
static uint32_t s_faults;                                  /* s_faults：故障集合。 */

/**
 * @brief 将系统故障位合并到锁存位图，设置故障事件并通知执行器任务处理。
 * @param[in] bits bits。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void fault_manager_latch(uint32_t bits)
{
  if (!bits)
  {
    return;
  }
  portENTER_CRITICAL(&s_lock);
  s_faults |= bits;
  portEXIT_CRITICAL(&s_lock);
  event_manager_set_fault();
  task_manager_notify(PILLOW_TASK_ACTUATOR);
}

/**
 * @brief 读取当前锁存的系统故障位图，供系统诊断及控制路径查询。
 * @return 返回 uint32_t 类型的计算或查询结果，具体取值见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
uint32_t fault_manager_get(void)
{
  portENTER_CRITICAL(&s_lock);
  uint32_t bits = s_faults; /* bits：bits。 */
  portEXIT_CRITICAL(&s_lock);
  return bits;
}
