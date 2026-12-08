/**
 * @file board_init.h
 * @brief 板级 初始化接口声明。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

/* Pins with no dedicated driver. USB/UART are initialized by ESP-IDF;
 * board_init does not seize their routing or change boot/EN electrical state. */
#define BOARD_BOOT_GPIO 0
#define BOARD_USB_N_GPIO 19
#define BOARD_USB_P_GPIO 20
#define BOARD_UART_TX_GPIO 43
#define BOARD_UART_RX_GPIO 44
#define BOARD_CHIP_EN_GPIO (-1)

typedef enum
{
  BOARD_UNKNOWN,
  BOARD_SCHEMATIC,
  BOARD_CANDIDATE,
  BOARD_VERIFIED
} board_validation_t;

typedef struct
{
  const char *name;              /* name：名称。 */
  board_validation_t validation; /* validation：校验。 */
  bool pcb_identity_confirmed;   /* pcb_identity_confirmed：pcb identity 确认标志。 */
  bool power_polarity_verified;  /* power_polarity_verified：功率 polarity 已验证。 */
  bool safety_limits_verified;   /* safety_limits_verified：安全管理 限制集合 已验证。 */
} board_config_t;

/**
 * @brief 返回静态板级配置的只读指针，供驱动查询板卡身份和硬件验证状态。
 * @return 返回 board_config_t 类型的计算或查询结果，具体取值见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
const board_config_t *board_get_config(void);
/**
 * @brief 检查板级引脚表的范围、保留引脚及重复分配，发现无效配置时返回错误。
 * @param[in] config 配置。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t board_validate_config(const board_config_t *config);
/**
 * @brief 判断引脚是否属于 GPIO0、3、45、46 启动绑带引脚，供板级诊断提示电气风险。
 * @param[in] pin 引脚。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool board_gpio_is_strapping(int pin);
/**
 * @brief 记录固定板级功率否决已移除的提示；保留驱动资格检查，不执行真实硬件断能。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t board_safe_init(void);
/**
 * @brief 打印板卡验证状态及引脚映射，提示启动绑带引脚，并执行板级引脚合法性检查。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t board_init(void);
/**
 * @brief 返回板级固定禁能开关状态；当前实现返回 false，实际输出仍受驱动资格检查约束。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool board_power_inhibited(void);
/**
 * @brief 返回物理安全状态的确认结果；当前固定返回 false，不声称硬件已安全关断。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool board_physical_safe_confirmed(void);
