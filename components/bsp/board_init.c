/**
 * @file board_init.c
 * @brief 板级 初始化实现。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#include "board_init.h"
#include "esp_log.h"
#include "drv_i2c.h"
#include "drv_tca9548a.h"
#include "drv_qma6100.h"
#include "drv_pump.h"
#include "drv_adc.h"
#include "drv_valve.h"
#include "drv_buzzer.h"
#include "drv_rgb.h"

static const board_config_t s_board = {
  .name = "Matrix Airbag Pillow schematic (hardware unverified)",
  .validation = BOARD_CANDIDATE,
}; /* s_board：板级。 */

static const struct
{
  const char *name; /* name：名称。 */
  int pin;          /* pin：引脚。 */
} s_pins[] = {
  { "BOARD_BOOT_GPIO", BOARD_BOOT_GPIO },
  { "BOARD_USB_N_GPIO", BOARD_USB_N_GPIO },
  { "BOARD_USB_P_GPIO", BOARD_USB_P_GPIO },
  { "BOARD_UART_TX_GPIO", BOARD_UART_TX_GPIO },
  { "BOARD_UART_RX_GPIO", BOARD_UART_RX_GPIO },
  { "DRV_I2C_SCL_GPIO", DRV_I2C_SCL_GPIO },
  { "DRV_I2C_SDA_GPIO", DRV_I2C_SDA_GPIO },
  { "DRV_TCA9548A_RESET_GPIO", DRV_TCA9548A_RESET_GPIO },
  { "DRV_QMA6100_INT_GPIO", DRV_QMA6100_INT_GPIO },
  { "DRV_PUMP_L_PWM_GPIO", DRV_PUMP_L_PWM_GPIO },
  { "DRV_PUMP_L_PWM_N_GPIO", DRV_PUMP_L_PWM_N_GPIO },
  { "DRV_PUMP_R_PWM_GPIO", DRV_PUMP_R_PWM_GPIO },
  { "DRV_PUMP_R_PWM_N_GPIO", DRV_PUMP_R_PWM_N_GPIO },
  { "DRV_PUMP_BOOST_EN_GPIO", DRV_PUMP_BOOST_EN_GPIO },
  { "DRV_PUMP_VRM_PWM_GPIO", DRV_PUMP_VRM_PWM_GPIO },
  { "DRV_ADC_PUMP_CURRENT_GPIO", DRV_ADC_PUMP_CURRENT_GPIO },
  { "DRV_ADC_PUMP_TEMP_GPIO", DRV_ADC_PUMP_TEMP_GPIO },
  { "DRV_ADC_SOL_CURRENT_GPIO", DRV_ADC_SOL_CURRENT_GPIO },
  { "DRV_ADC_SOL_TEMP_GPIO", DRV_ADC_SOL_TEMP_GPIO },
  { "DRV_VALVE_ZV01_GPIO", DRV_VALVE_ZV01_GPIO },
  { "DRV_VALVE_ZV02_GPIO", DRV_VALVE_ZV02_GPIO },
  { "DRV_VALVE_ZV03_GPIO", DRV_VALVE_ZV03_GPIO },
  { "DRV_VALVE_ZV04_GPIO", DRV_VALVE_ZV04_GPIO },
  { "DRV_VALVE_ZV05_GPIO", DRV_VALVE_ZV05_GPIO },
  { "DRV_VALVE_ZV06_GPIO", DRV_VALVE_ZV06_GPIO },
  { "DRV_VALVE_ZV07_GPIO", DRV_VALVE_ZV07_GPIO },
  { "DRV_VALVE_ZV08_GPIO", DRV_VALVE_ZV08_GPIO },
  { "DRV_VALVE_VENT_GPIO", DRV_VALVE_VENT_GPIO },
  { "DRV_VALVE_GV01_GPIO", DRV_VALVE_GV01_GPIO },
  { "DRV_VALVE_GV02_GPIO", DRV_VALVE_GV02_GPIO },
  { "DRV_BUZZER_PWM_GPIO", DRV_BUZZER_PWM_GPIO },
  { "DRV_RGB_DATA_GPIO", DRV_RGB_DATA_GPIO },
}; /* s_pins：引脚集合。 */

/**
 * @brief 返回静态板级配置的只读指针，供驱动查询板卡身份和硬件验证状态。
 * @return 返回 board_config_t 类型的计算或查询结果，具体取值见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
const board_config_t *board_get_config(void)
{
  return &s_board;
}

/**
 * @brief 判断引脚是否属于 GPIO0、3、45、46 启动绑带引脚，供板级诊断提示电气风险。
 * @param[in] pin 引脚。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool board_gpio_is_strapping(int pin)
{
  return pin == 0 || pin == 3 || pin == 45 || pin == 46;
}

/**
 * @brief 检查板级引脚表的范围、保留引脚及重复分配，发现无效配置时返回错误。
 * @param[in] config 配置。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t board_validate_config(const board_config_t *config)
{
  if (!config)
  {
    return ESP_ERR_INVALID_ARG;
  }
  for (unsigned i = 0; i < sizeof(s_pins) / sizeof(s_pins[0]); ++i)
  {
    int pin = s_pins[i].pin; /* pin：引脚。 */
    if (pin < 0 || pin > 48 || (pin >= 22 && pin <= 37))
    {
      return ESP_ERR_INVALID_ARG;
    }
    for (unsigned j = 0; j < i; ++j)
    {
      if (s_pins[j].pin == pin)
      {
        return ESP_ERR_INVALID_ARG;
      }
    }
  }
  return ESP_OK;
}

/**
 * @brief 打印板卡验证状态及引脚映射，提示启动绑带引脚，并执行板级引脚合法性检查。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t board_init(void)
{
  ESP_LOGI("bsp", "%s; validation=%d; board_power_inhibited=%d", s_board.name, s_board.validation,
    board_power_inhibited());
  for (unsigned i = 0; i < sizeof(s_pins) / sizeof(s_pins[0]); ++i)
  {
    ESP_LOGI("bsp", "%s=GPIO%d%s", s_pins[i].name, s_pins[i].pin,
      board_gpio_is_strapping(s_pins[i].pin) ? " STRAPPING: verify electrically" : "");
  }
  return board_validate_config(&s_board);
}
