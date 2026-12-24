/**
 * @file drv_valve.c
 * @brief 阀实现。
 * @author zhang
 * @date 2026-12-08
 */
#include "drv_valve.h"
#include "board_pressure.h"
#include "board_init.h"
#include "drv_pump.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const int s_pins[] = {
  DRV_VALVE_ZV01_GPIO,
  DRV_VALVE_ZV02_GPIO,
  DRV_VALVE_ZV03_GPIO,
  DRV_VALVE_ZV04_GPIO,
  DRV_VALVE_ZV05_GPIO,
  DRV_VALVE_ZV06_GPIO,
  DRV_VALVE_ZV07_GPIO,
  DRV_VALVE_ZV08_GPIO,
  DRV_VALVE_GV01_GPIO,
  DRV_VALVE_GV02_GPIO,
  DRV_VALVE_VENT_GPIO,
}; /* s_pins：引脚集合。 */
static drv_valve_status_t s_status, s_published; /* s_status：状态；s_published：已发布快照。 */
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED; /* s_lock：锁。 */
static TaskHandle_t s_owner;                               /* s_owner：所有者。 */
static uint64_t s_configured_pins; /* s_configured_pins：配置完成标志 引脚集合。 */

/**
 * @brief 在临界区内发布阀驱动状态，供其他任务读取一致的命令位图和故障信息。
 * @return 无返回值。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static void publish(void)
{
  uint64_t gpio_mask = 0; /* 将开阀命令从阀表索引转换为 GPIO 编号。 */
  for (unsigned i = 0; i < sizeof(s_pins) / sizeof(s_pins[0]); ++i)
  {
    if (s_status.commanded_mask & (1U << i))
    {
      gpio_mask |= 1ULL << s_pins[i];
    }
  }
  s_status.commanded_gpio_mask = gpio_mask;
  portENTER_CRITICAL(&s_lock);
  s_published = s_status;
  portEXIT_CRITICAL(&s_lock);
}

/**
 * @brief 判断当前任务是否为阀驱动登记的唯一资源所有者。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static bool owner(void)
{
  return s_owner && s_owner == xTaskGetCurrentTaskHandle();
}

/**
 * @brief 检查板级禁能；授权联调允许候选阀输出，正常模式仍要求板级验证资格。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static bool permitted(void)
{
  const board_config_t *board = board_get_config(); /* board：板级。 */
  if (BOARD_POWER_BRINGUP_ENABLED)
  {
    return !board_power_inhibited();
  }
  return !board_power_inhibited() && board->validation == BOARD_VERIFIED &&
    board->pcb_identity_confirmed && board->power_polarity_verified &&
    board->safety_limits_verified;
}

/**
 * @brief 将阀开关命令转换为配置的输出电平。
 * @param[in] index 索引。
 * @param[in] open open。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t write_pin(unsigned index, bool open)
{
  int level = DRV_VALVE_CLOSED_LEVEL; /* level：电平。 */
  if (open)
  {
    level = DRV_VALVE_OPEN_LEVEL;
  }
  return gpio_set_level(s_pins[index], level);
}

/**
 * @brief 逐一关闭已配置阀输出，更新命令位图，保留首个错误并发布故障状态。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t close_all(void)
{
  esp_err_t first = ESP_OK; /* first：首个。 */
  for (unsigned i = 0; i < sizeof(s_pins) / sizeof(s_pins[0]); ++i)
  {
    /* On partial init failure only touch the GPIOs already acquired. */
    if (!(s_configured_pins & (1ULL << s_pins[i])))
    {
      continue;
    }
    esp_err_t err = write_pin(i, false); /* err：错误码。 */
    if (err == ESP_OK)
    {
      s_status.commanded_mask &= (uint16_t)~(1U << i);
    }
    else if (first == ESP_OK)
    {
      first = err;
    }
  }
  s_status.last_error = first;
  if (first != ESP_OK)
  {
    s_status.faulted = true;
  }
  publish();
  return first;
}

/**
 * @brief 登记阀资源所有者并检查硬件资格，预置关闭电平后配置阀引脚，最后关闭全部阀。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t initialize(void)
{
  if (s_owner || xPortGetCoreID() != 1)
  {
    return ESP_ERR_INVALID_STATE;
  }
  s_owner = xTaskGetCurrentTaskHandle();
  s_status = (drv_valve_status_t){ 0 };
  if (!permitted())
  {
    s_status.inhibited = true;
    publish();
    return ESP_OK;
  }
  esp_err_t err = board_validate_config(board_get_config()); /* err：错误码。 */
  if (err != ESP_OK)
  {
    s_status.faulted = true;
    s_status.last_error = err;
    publish();
    return err;
  }
  for (unsigned i = 0; i < sizeof(s_pins) / sizeof(s_pins[0]); ++i)
  {
    /* Preload LOW before enabling output; power gate checked above. */
    err = gpio_set_level(s_pins[i], DRV_VALVE_CLOSED_LEVEL);
    if (err == ESP_OK)
    {
      gpio_config_t config = { .pin_bit_mask = 1ULL << s_pins[i],
        .mode = GPIO_MODE_OUTPUT }; /* config：配置。 */
      /* Include a GPIO whose configuration might fail after partially
       * changing hardware, so the failure path also attempts its LOW write. */
      s_configured_pins |= 1ULL << s_pins[i];
      err = gpio_config(&config);
    }
    if (err != ESP_OK)
    {
      (void)close_all();
      s_status.last_error = err;
      s_status.faulted = true;
      publish();
      return err;
    }
    s_configured_pins |= 1ULL << s_pins[i];
  }

  s_status.initialized = true;
  return close_all();
}

/**
 * @brief 初始化真实阀后端并建立全关命令状态，硬件资格不足时保持禁能。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_valve_init(void)
{
  return initialize();
}

/**
 * @brief 检查阀资源所有者及禁能状态，尝试关闭全部阀并记录输出命令结果。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_valve_all_off(void)
{
  if (!owner() || s_status.inhibited)
  {
    return ESP_ERR_INVALID_STATE;
  }
  return close_all();
}

/**
 * @brief 先关闭全部阀，复核功率资格后仅打开 GV01 与指定分区阀，失败时回退全关。
 * @param[in] channel 通道。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_valve_select_inflate(uint8_t channel)
{
  return drv_valve_select_route(channel, DRV_VALVE_ROUTE_INFLATE);
}

/**
 * @brief 全关后按板级气路打开所需阀，失败时回退全关。
 * @param[in] channel 逻辑通道0..7。
 * @param[in] route 充气、抽气放气或自然放气。
 * @return ESP_OK成功，其他值为参数、权限或输出错误。
 * @note HI开阀LOW关阀；换路前调用者必须停泵。
 */
esp_err_t drv_valve_select_route(uint8_t channel, drv_valve_route_t route)
{
  if (channel >= DRV_VALVE_CHANNEL_COUNT || route < DRV_VALVE_ROUTE_INFLATE ||
    route > DRV_VALVE_ROUTE_VENT)
  {
    return ESP_ERR_INVALID_ARG;
  }
  if (!owner() || !s_status.initialized || s_status.inhibited || s_status.faulted)
  {
    return ESP_ERR_INVALID_STATE;
  }
  /* Never change direction/common valve while a previous route remains open. */
  esp_err_t err = close_all(); /* err：错误码。 */
  if (err != ESP_OK)
  {
    return err;
  }
  if (!permitted())
  {
    s_status.faulted = true;
    s_status.last_error = ESP_ERR_INVALID_STATE;
    publish();
    return ESP_ERR_INVALID_STATE;
  }
#ifdef BOARD_USE_XS142
#ifdef BOARD_SHARED_BOOT_TEST
  if (channel >= BOARD_BAG_COUNT || route == DRV_VALVE_ROUTE_EXTRACT)
  {
    return ESP_ERR_NOT_SUPPORTED;
  }
  uint16_t outputs = BOARD_BAG_MASK(channel); /* 测压和充气只打开目标支路。 */
  if (route == DRV_VALVE_ROUTE_VENT)
  {
    outputs |= BOARD_RELEASE_MASK;
  }
#else
  /* 单路测试沿用原气路。 */
  if (channel >= BOARD_ZONE_COUNT)
  {
    return ESP_ERR_NOT_SUPPORTED;
  }
  uint16_t outputs = BOARD_INFLATE_MASK; /* 本次需要打开的物理阀。 */
  if (route == DRV_VALVE_ROUTE_VENT)
  {
    outputs = BOARD_VENT_MASK;
  }
  else if (route == DRV_VALVE_ROUTE_EXTRACT)
  {
#ifdef PILLOW_G1_CYCLE_TEST
    outputs = BOARD_EXTRACT_MASK;
#else
    return ESP_ERR_NOT_SUPPORTED;
#endif
  }
#endif
  for (unsigned i = 0; i < sizeof(s_pins) / sizeof(s_pins[0]) && err == ESP_OK; ++i)
  {
    if (outputs & (1U << i))
    {
      err = write_pin(i, true);
      if (err == ESP_OK)
      {
        s_status.commanded_mask |= 1U << i;
      }
    }
  }
#else
  unsigned common = 8 + (unsigned)route; /* 8=GV01，9=GV02，10=VENT，只开一个公共阀。 */
  err = write_pin(common, true);
  if (err == ESP_OK)
  {
    s_status.commanded_mask |= 1U << common;
    err = write_pin(channel, true);
    if (err == ESP_OK)
    {
      s_status.commanded_mask |= 1U << channel;
    }
  }
#endif
  if (err != ESP_OK)
  {
    (void)close_all();
    s_status.last_error = err;
    s_status.faulted = true;
  }
  publish();
  return err;
}

/**
 * @brief 保持测压支路，只切换指定公共阀，参数及停泵约束见头文件。
 */
esp_err_t drv_valve_set_common(uint8_t channel, drv_valve_route_t route, bool open)
{
#ifdef BOARD_SHARED_BOOT_TEST
  _Static_assert((1U << BOARD_FILL_B_INDEX) == DRV_VALVE_GV02_MASK, "GV02 index mismatch");
  if (!owner() || !s_status.initialized || s_status.inhibited || s_status.faulted || !permitted() ||
    channel >= BOARD_BAG_COUNT)
  {
    return ESP_ERR_INVALID_STATE;
  }
  unsigned index = BOARD_FILL_B_INDEX; /* 默认操作充气公共阀。 */
  if (route == DRV_VALVE_ROUTE_VENT)
  {
    index = BOARD_RELEASE_INDEX;
  }
  else if (route != DRV_VALVE_ROUTE_INFLATE)
  {
    return ESP_ERR_INVALID_ARG;
  }
  const uint16_t mask = 1U << index;           /* 本次唯一允许改变的公共阀。 */
  uint16_t expected = BOARD_BAG_MASK(channel); /* 操作前必须只有目标支路及预期公共阀。 */
  if (!open)
  {
    expected |= mask;
  }
  if (s_status.commanded_mask != expected)
  {
    return ESP_ERR_INVALID_STATE;
  }
  esp_err_t err = write_pin(index, open); /* 不改写气囊阀输出。 */
  if (err == ESP_OK)
  {
    s_status.commanded_mask = expected ^ mask;
  }
  else
  {
    (void)close_all();
    s_status.last_error = err;
    s_status.faulted = true;
  }
  publish();
  return err;
#else
  (void)channel;
  (void)route;
  (void)open;
  return ESP_ERR_NOT_SUPPORTED;
#endif
}

/**
 * @brief 保持当前气囊阀位，仅打开 GV02，参数与限制见头文件。
 */
esp_err_t drv_valve_enable_fill_b(uint8_t channel)
{
  return drv_valve_set_common(channel, DRV_VALVE_ROUTE_INFLATE, true);
}

/**
 * @brief 在临界区内复制阀驱动已发布的初始化、禁能、故障及命令位图状态。
 * @param[out] out 输出。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_valve_get_status(drv_valve_status_t *out)
{
  if (!out)
  {
    return ESP_ERR_INVALID_ARG;
  }
  portENTER_CRITICAL(&s_lock);
  *out = s_published;
  portEXIT_CRITICAL(&s_lock);
  return ESP_OK;
}
