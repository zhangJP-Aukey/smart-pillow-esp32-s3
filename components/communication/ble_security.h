/**
 * @file ble_security.h
 * @brief BLE 安全接口声明。
 * @author zhang
 * @date 2026-12-08
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "sdkconfig.h"
#include "host/ble_gap.h"

/* Restore encrypted BLE business transport after the temporary link diagnosis. */
#define PILLOW_BLE_SECURITY_ENABLED 1

/* 调试开关：1 允许当前对端替换旧绑定，0 拒绝重复配对。量产建议关闭。 */
#define PILLOW_BLE_AUTO_REPAIR_ENABLED 1
#if PILLOW_BLE_AUTO_REPAIR_ENABLED != 0 && PILLOW_BLE_AUTO_REPAIR_ENABLED != 1
#error "PILLOW_BLE_AUTO_REPAIR_ENABLED must be 0 or 1"
#endif

/* All APIs must run on the NimBLE host task. Local UI must enqueue work there. */
typedef enum
{
  PILLOW_BLE_DISCONNECTED,
  PILLOW_BLE_CONNECTED,
  PILLOW_BLE_SECURING,
  PILLOW_BLE_ENCRYPTED,
  PILLOW_BLE_SECURITY_FAILED
} pillow_ble_security_state_t;

/**
 * @brief 按编译配置初始化安全计时器和绑定存储，设置配对能力、密钥分发及安全参数。
 * @return 返回 int 类型的计算或查询结果，具体取值见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
int pillow_ble_security_init(void);
/**
 * @brief 输出恢复后的绑定数量及本端安全记录元信息，不输出密钥内容。
 * @return 无返回值。
 * @note 仅在 NimBLE Host 同步后调用；记录来自存储缓存，不直接回读 Flash。
 */
void pillow_ble_security_log_bonds(void);
/**
 * @brief 处理连接、配对及加密事件，推进安全状态、安排超时检查并拒绝不符合要求的链路。
 * @param[in,out] event 事件。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void pillow_ble_security_event(struct ble_gap_event *event);
/**
 * @brief 停止安全计时器，清除连接句柄和期限，并恢复未连接状态。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void pillow_ble_security_reset(void);
/**
 * @brief 按连接句柄查询当前 BLE 安全状态，对非当前连接返回未连接状态。
 * @param[in] conn 连接。
 * @return 返回 pillow_ble_security_state_t 类型的计算或查询结果，具体取值见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
pillow_ble_security_state_t pillow_ble_security_get_state(uint16_t conn);
/**
 * @brief 查询指定 BLE 连接描述，判断链路当前是否已加密。
 * @param[in] conn 连接。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool pillow_ble_security_is_encrypted(uint16_t conn);
/**
 * @brief 查询指定 BLE 连接描述，判断当前连接是否具有绑定状态。
 * @param[in] conn 连接。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool pillow_ble_security_is_bonded(uint16_t conn);
/**
 * @brief 查询指定 BLE 连接描述，判断链路是否具有认证状态。
 * @param[in] conn 连接。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool pillow_ble_security_is_authenticated(uint16_t conn);
/**
 * @brief 按安全编译开关检查连接加密和密钥条件，判断是否允许传输业务数据。
 * @param[in] conn 连接。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool pillow_ble_security_can_transfer(uint16_t conn);
/**
 * @brief 返回业务授权判定；当前授权机制未实现，所有连接均返回未授权。
 * @param[in] conn 连接。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool pillow_ble_security_is_authorized(uint16_t conn);
/* Trusted local administration only: never expose these over unauthorised GATT.
 * Delete a specified identity while disconnected, then reconnect to pair again.
 * Factory reset hook clears BLE bonds only, not other NVS namespaces. */
/**
 * @brief 删除指定对端的绑定记录，执行本地解除绑定操作。
 * @param[in] identity identity。
 * @return 返回 int 类型的计算或查询结果，具体取值见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
int pillow_ble_security_forget_peer(const ble_addr_t *identity);
/**
 * @brief 清除本机保存的全部 BLE 绑定记录，返回绑定存储操作结果。
 * @return 返回 int 类型的计算或查询结果，具体取值见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
int pillow_ble_security_clear_bonds(void);
