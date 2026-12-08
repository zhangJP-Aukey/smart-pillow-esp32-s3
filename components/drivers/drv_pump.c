/**
 * @file drv_pump.c
 * @brief 泵实现。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#include "drv_adc.h"
#include "drv_pump.h"
#include "board_pump_parameters.h"
#include <string.h>
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#ifndef DRV_PUMP_HOST_TEST
#include "driver/gpio.h"
#include "driver/mcpwm_prelude.h"
#include "esp_adc/adc_oneshot.h"
#include "freertos/semphr.h"
#endif

static drv_pump_config_t s_config;                         /* s_config：配置。 */
static drv_pump_status_t s_status;                         /* s_status：状态。 */
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED; /* s_lock：锁。 */
static TaskHandle_t s_owner;                               /* s_owner：所有者。 */
static int64_t s_start_us, s_deadline_us,
  s_last_poll_us; /* s_start_us：启动 微秒；s_deadline_us：截止时间 微秒；s_last_poll_us：上次 轮询
                     微秒。 */
static bool s_backend_ready;              /* s_backend_ready：后端 就绪标志。 */
static drv_pump_feedback_t s_mock_sample; /* s_mock_sample：模拟 样本。 */
static esp_err_t s_mock_read_error, s_mock_operation_error,
  s_mock_shutdown_error; /* s_mock_read_error：模拟 读取 错误；s_mock_operation_error：模拟 操作
                            错误；s_mock_shutdown_error：模拟 关断 错误。 */

/* Only owner mutates s_status; readers copy this published snapshot. */
static drv_pump_status_t s_published; /* s_published：已发布快照。 */

/**
 * @brief 在临界区内发布泵状态快照，使其他任务可以读取一致的运行和故障信息。
 * @return 无返回值。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static void publish_status(void)
{
  portENTER_CRITICAL(&s_lock);
  s_published = s_status;
  portEXIT_CRITICAL(&s_lock);
}

/**
 * @brief 判断当前任务是否为泵驱动初始化时登记的唯一资源所有者。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static bool is_owner(void)
{
  return s_owner && s_owner == xTaskGetCurrentTaskHandle();
}

/**
 * @brief 校验 PWM 频率、分辨率和死区，计算偶数周期及向上取整的死区计数和实际频率。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t timing_config(void)
{
  if (!s_config.frequency_hz || !s_config.resolution_hz || !s_config.deadtime_ns ||
    s_config.frequency_hz > s_config.resolution_hz / 4)
  {
    return ESP_ERR_INVALID_ARG;
  }
  /* Even period makes both half-cycles exactly equal after quantization.
   * Deadtime rounds UP: never silently shorten the characterized minimum. */
  uint64_t half = ((uint64_t)s_config.resolution_hz + s_config.frequency_hz) /
    (2ULL * s_config.frequency_hz); /* half：半周期。 */
  uint64_t dead = ((uint64_t)s_config.resolution_hz * s_config.deadtime_ns + 999999999) /
    1000000000; /* dead：死区。 */
  if (half < 2 || half * 2 > 65535 || !dead || dead >= half || dead > 65535)
  {
    return ESP_ERR_INVALID_ARG;
  }
  s_status.period_ticks = (uint32_t)(half * 2);
  s_status.deadtime_ticks = (uint32_t)dead;
  s_status.frequency_millihz =
    (uint32_t)((uint64_t)s_config.resolution_hz * 1000 / s_status.period_ticks);
  return ESP_OK;
}

/**
 * @brief 校验轮询和运行期限，按测试配置决定是否校验 ADC 阈值，并计算 PWM 周期及死区。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t validate_limits(void)
{
  if (!s_config.feedback_timeout_ms || !s_config.power_settle_ms ||
    s_config.max_run_ms <= s_config.power_settle_ms)
  {
    return ESP_ERR_INVALID_ARG;
  }
  if (!s_config.skip_adc_monitoring &&
    (s_config.adc_max_raw != 4095 || s_config.current_trip_raw <= 0 ||
      s_config.current_trip_raw >= s_config.adc_max_raw ||
      s_config.temperature_valid_min_raw <= 0 ||
      s_config.temperature_valid_max_raw >= s_config.adc_max_raw ||
      s_config.temperature_trip_raw <= s_config.temperature_valid_min_raw ||
      s_config.temperature_trip_raw >= s_config.temperature_valid_max_raw))
  {
    return ESP_ERR_INVALID_ARG;
  }
  return timing_config();
}

#ifndef DRV_PUMP_HOST_TEST
/**
 * @brief 仅在尚无错误时保存首个失败码，避免后续清理操作覆盖原始故障。
 * @param[in,out] first 首个。
 * @param[in] err 错误码。
 * @return 无返回值。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static void remember_error(esp_err_t *first, esp_err_t err)
{
  if (*first == ESP_OK && err != ESP_OK)
  {
    *first = err;
  }
}

static struct
{
  mcpwm_timer_handle_t timer;         /* timer：定时器。 */
  mcpwm_oper_handle_t oper[2];        /* oper：操作器。 */
  mcpwm_cmpr_handle_t comparator[2];  /* comparator：比较器。 */
  mcpwm_gen_handle_t high[2], low[2]; /* high：高侧；low：低侧。 */
  adc_oneshot_unit_handle_t adc;      /* adc：ADC。 */
  SemaphoreHandle_t stopped;          /* stopped：停止信号。 */
  bool timer_enabled, timer_running,
    boost_configured; /* timer_enabled：定时器 启用标志；timer_running：定时器
                         运行标志；boost_configured：升压 配置完成标志。 */
} s_hw;               /* s_hw：硬件。 */

/**
 * @brief 响应 MCPWM 定时器停止事件，从中断上下文释放停止信号量并报告是否需要唤醒任务。
 * @param[in] timer 定时器。
 * @param[in] event 事件。
 * @param[in,out] context 上下文。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static bool timer_stopped(
  mcpwm_timer_handle_t timer, const mcpwm_timer_event_data_t *event, void *context)
{
  (void)timer;
  (void)event;
  BaseType_t wake = pdFALSE; /* wake：唤醒标志。 */
  xSemaphoreGiveFromISR((SemaphoreHandle_t)context, &wake);
  return wake == pdTRUE;
}

/**
 * @brief 强制两桥臂的四路输出进入关管状态，关闭升压，然后请求并等待 MCPWM 定时器停止。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t hardware_force_off(void)
{
  esp_err_t err = ESP_OK; /* err：错误码。 */
  /* Both GPIO matrix outputs are inverted. Internal high=0 => P gate high/off;
   * internal low=1 => N gate low/off. Turn-off edges bypass the turn-on delays.
   * Do not use a complementary signal derived from high for low: it prevents
   * independently forcing BOTH transistors off before the deadtime block. */
  for (int i = 0; i < 2; ++i)
  {
    if (s_hw.high[i])
    {
      remember_error(&err, mcpwm_generator_set_force_level(s_hw.high[i], 0, true));
    }
    if (s_hw.low[i])
    {
      remember_error(&err, mcpwm_generator_set_force_level(s_hw.low[i], 1, true));
    }
  }
  if (s_hw.boost_configured)
  {
    remember_error(&err, gpio_set_level(s_config.boost_gpio, 0));
  }
  if (s_hw.timer_running)
  {
    /* Outputs and boost already disabled; wait only for peripheral bookkeeping.
     * Reuse BSP's control deadline, not a guessed electrical settling delay. */
    xSemaphoreTake(s_hw.stopped, 0);
    esp_err_t stop_err =
      mcpwm_timer_start_stop(s_hw.timer, MCPWM_TIMER_STOP_EMPTY); /* stop_err：停止 错误码。 */
    remember_error(&err, stop_err);
    if (stop_err == ESP_OK)
    {
      TickType_t wait = pdMS_TO_TICKS(s_config.feedback_timeout_ms) + 1; /* wait：等待。 */
      if (xSemaphoreTake(s_hw.stopped, wait) == pdTRUE)
      {
        s_hw.timer_running = false;
      }
      else
      {
        remember_error(&err, ESP_ERR_TIMEOUT);
      }
    }
  }
  return err;
}

/**
 * @brief 先关闭功率输出，再依次停用并释放 MCPWM、ADC 和停止同步资源，保留清理错误。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t hardware_cleanup(void)
{
  esp_err_t err = hardware_force_off(); /* err：错误码。 */
  if (err != ESP_OK)
  {
    return err;
  }
  if (s_hw.timer_enabled)
  {
    err = mcpwm_timer_disable(s_hw.timer);
    if (err != ESP_OK)
    {
      return err;
    }
    s_hw.timer_enabled = false;
  }
  /* Delete in dependency order. Preserve failed handles so deinit can retry. */
  for (int i = 0; i < 2; ++i)
  {
    if (s_hw.high[i])
    {
      err = mcpwm_del_generator(s_hw.high[i]);
      if (err != ESP_OK)
      {
        return err;
      }
      s_hw.high[i] = NULL;
    }
    if (s_hw.low[i])
    {
      err = mcpwm_del_generator(s_hw.low[i]);
      if (err != ESP_OK)
      {
        return err;
      }
      s_hw.low[i] = NULL;
    }
    if (s_hw.comparator[i])
    {
      err = mcpwm_del_comparator(s_hw.comparator[i]);
      if (err != ESP_OK)
      {
        return err;
      }
      s_hw.comparator[i] = NULL;
    }
    if (s_hw.oper[i])
    {
      err = mcpwm_del_operator(s_hw.oper[i]);
      if (err != ESP_OK)
      {
        return err;
      }
      s_hw.oper[i] = NULL;
    }
  }
  if (s_hw.timer)
  {
    err = mcpwm_del_timer(s_hw.timer);
    if (err != ESP_OK)
    {
      return err;
    }
    s_hw.timer = NULL;
  }
  if (s_hw.adc)
  {
    err = adc_oneshot_del_unit(s_hw.adc);
    if (err != ESP_OK)
    {
      return err;
    }
    s_hw.adc = NULL;
  }
  if (s_hw.stopped)
  {
    vSemaphoreDelete(s_hw.stopped);
    s_hw.stopped = NULL;
  }
  /* IDF disables each GPIO when deleting its generator. External gate pulls
   * must cover that interval; restore explicit off GPIO levels afterwards. */
  for (int i = 0; s_hw.boost_configured && i < 2; ++i)
  {
    err = gpio_set_level(s_config.high_gpio[i], 1);
    if (err != ESP_OK)
    {
      return err;
    }
    err = gpio_set_level(s_config.low_gpio[i], 0);
    if (err != ESP_OK)
    {
      return err;
    }
    gpio_config_t gpio = {
      .pin_bit_mask = (1ULL << s_config.high_gpio[i]) | (1ULL << s_config.low_gpio[i]),
      .mode = GPIO_MODE_OUTPUT,
    }; /* gpio：GPIO。 */
    err = gpio_config(&gpio);
    if (err != ESP_OK)
    {
      return err;
    }
  }
  /* VRM_PWM is deliberately untouched until its voltage profile is verified. */
  s_hw.boost_configured = false;
  return ESP_OK;
}

/**
 * @brief 创建一个桥臂的操作器、比较器和高低侧发生器，配置半周期翻转、输出反相及硬件死区。
 * @param[in] leg leg。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t configure_leg(int leg)
{
  mcpwm_operator_config_t op = { .group_id = s_config.mcpwm_group }; /* op：op。 */
  esp_err_t err = mcpwm_new_operator(&op, &s_hw.oper[leg]);          /* err：错误码。 */
  if (err != ESP_OK)
  {
    return err;
  }
  err = mcpwm_operator_connect_timer(s_hw.oper[leg], s_hw.timer);
  if (err != ESP_OK)
  {
    return err;
  }
  mcpwm_comparator_config_t cmp = { 0 }; /* cmp：cmp。 */
  err = mcpwm_new_comparator(s_hw.oper[leg], &cmp, &s_hw.comparator[leg]);
  if (err != ESP_OK)
  {
    return err;
  }
  err = mcpwm_comparator_set_compare_value(s_hw.comparator[leg], s_status.period_ticks / 2);
  if (err != ESP_OK)
  {
    return err;
  }
  for (int low = 0; low < 2; ++low)
  {
    mcpwm_gen_handle_t *gen = &s_hw.high[leg]; /* gen：gen。 */
    int pin = s_config.high_gpio[leg];         /* pin：引脚。 */
    if (low)
    {
      gen = &s_hw.low[leg];
      pin = s_config.low_gpio[leg];
    }
    mcpwm_generator_config_t g = { .gen_gpio_num = pin, .flags.invert_pwm = true }; /* g：。 */
    err = mcpwm_new_generator(s_hw.oper[leg], &g, gen);
    if (err != ESP_OK)
    {
      return err;
    }
    err = mcpwm_generator_set_force_level(*gen, low, true);
    if (err != ESP_OK)
    {
      return err;
    }
    /* Identical internal actions per leg, opposite legs. GPIO inversion plus
     * rising delay on P / falling delay on N yields conduction complementarity. */
    mcpwm_generator_action_t empty_action = MCPWM_GEN_ACTION_HIGH; /* empty_action：empty 动作。 */
    mcpwm_generator_action_t compare_action =
      MCPWM_GEN_ACTION_LOW; /* compare_action：compare 动作。 */
    if (leg)
    {
      empty_action = MCPWM_GEN_ACTION_LOW;
      compare_action = MCPWM_GEN_ACTION_HIGH;
    }
    err = mcpwm_generator_set_action_on_timer_event(*gen,
      MCPWM_GEN_TIMER_EVENT_ACTION(
        MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, empty_action));
    if (err != ESP_OK)
    {
      return err;
    }
    err = mcpwm_generator_set_action_on_compare_event(*gen,
      MCPWM_GEN_COMPARE_EVENT_ACTION(
        MCPWM_TIMER_DIRECTION_UP, s_hw.comparator[leg], compare_action));
    if (err != ESP_OK)
    {
      return err;
    }
    mcpwm_dead_time_config_t dt = { 0 }; /* dt：dt。 */
    if (low)
    {
      dt.negedge_delay_ticks = s_status.deadtime_ticks;
    }
    else
    {
      dt.posedge_delay_ticks = s_status.deadtime_ticks;
    }
    err = mcpwm_generator_set_dead_time(*gen, *gen, &dt);
    if (err != ESP_OK)
    {
      return err;
    }
  }
  return ESP_OK;
}

/**
 * @brief 校验硬件并准备升压，按配置创建 ADC，建立 MCPWM 定时器及双桥臂后启用外设。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t hardware_init(void)
{
  const board_config_t *board = board_get_config(); /* board：板级。 */
  if (board_validate_config(board) != ESP_OK)
  {
    return ESP_ERR_INVALID_ARG;
  }
  if (!s_config.skip_adc_monitoring &&
    (s_config.adc_unit != 1 || s_config.current_channel < 0 || s_config.current_channel > 9 ||
      s_config.temperature_channel < 0 || s_config.temperature_channel > 9 ||
      s_config.current_channel == s_config.temperature_channel ||
      s_config.adc_attenuation < ADC_ATTEN_DB_0 || s_config.adc_attenuation > ADC_ATTEN_DB_12))
  {
    return ESP_ERR_INVALID_ARG;
  }
  uint64_t used = 0; /* used：已使用。 */
  int pins[] = { s_config.high_gpio[0], s_config.low_gpio[0], s_config.high_gpio[1],
    s_config.low_gpio[1], s_config.boost_gpio }; /* pins：引脚集合。 */
  for (unsigned i = 0; i < sizeof(pins) / sizeof(pins[0]); ++i)
  {
    if (!GPIO_IS_VALID_OUTPUT_GPIO(pins[i]) || (used & (1ULL << pins[i])))
    {
      return ESP_ERR_INVALID_ARG;
    }
    used |= 1ULL << pins[i];
  }
  esp_err_t err = gpio_set_level(s_config.boost_gpio, 0); /* err：错误码。 */
  if (err != ESP_OK)
  {
    return err;
  }
  gpio_config_t gpio = { .pin_bit_mask = 1ULL << s_config.boost_gpio,
    .mode = GPIO_MODE_OUTPUT }; /* gpio：GPIO。 */
  err = gpio_config(&gpio);
  if (err != ESP_OK)
  {
    return err;
  }
  s_hw.boost_configured = true;
  s_hw.stopped = xSemaphoreCreateBinary();
  if (!s_hw.stopped)
  {
    return ESP_ERR_NO_MEM;
  }
  if (!s_config.skip_adc_monitoring)
  {
    adc_oneshot_unit_init_cfg_t adc = { .unit_id = ADC_UNIT_1 }; /* adc：泵反馈 ADC 单元配置。 */
    err = adc_oneshot_new_unit(&adc, &s_hw.adc);
    if (err != ESP_OK)
    {
      return err;
    }
    adc_oneshot_chan_cfg_t channel = { .atten = s_config.adc_attenuation,
      .bitwidth = ADC_BITWIDTH_12 }; /* channel：电流和温度 ADC 通道配置。 */
    err = adc_oneshot_config_channel(s_hw.adc, s_config.current_channel, &channel);
    if (err != ESP_OK)
    {
      return err;
    }
    err = adc_oneshot_config_channel(s_hw.adc, s_config.temperature_channel, &channel);
    if (err != ESP_OK)
    {
      return err;
    }
  }
  mcpwm_timer_config_t timer = { .group_id = s_config.mcpwm_group,
    .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
    .resolution_hz = s_config.resolution_hz,
    .count_mode = MCPWM_TIMER_COUNT_MODE_UP,
    .period_ticks = s_status.period_ticks }; /* timer：定时器。 */
  err = mcpwm_new_timer(&timer, &s_hw.timer);
  if (err != ESP_OK)
  {
    return err;
  }
  mcpwm_timer_event_callbacks_t callbacks = {
    .on_stop = timer_stopped
  }; /* callbacks：callbacks。回调函数是在 ISR 上下文中调用的 */
  err = mcpwm_timer_register_event_callbacks(s_hw.timer, &callbacks, s_hw.stopped);
  if (err != ESP_OK)
  {
    return err;
  }
  for (int i = 0; i < 2; ++i)
  {
    err = configure_leg(i);
    if (err != ESP_OK)
    {
      return err;
    }
  }
  err = mcpwm_timer_enable(s_hw.timer);
  if (err == ESP_OK)
  {
    s_hw.timer_enabled = true;
  }
  return err;
}

/**
 * @brief 在定时器停止时设置初始关管状态并释放强制输出，启动 MCPWM 连续计数产生波形。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t hardware_start_pwm(void)
{
  /* Timer is stopped at zero. Seed each generator's underlying latch to OFF,
   * then release the continuous force. No timer events occur between these
   * writes. The first timer event changes all four generators in hardware. */
  for (int i = 0; i < 2; ++i)
  {
    esp_err_t err = mcpwm_generator_set_force_level(s_hw.high[i], 0, false); /* err：错误码。 */
    if (err != ESP_OK)
    {
      return err;
    }
    err = mcpwm_generator_set_force_level(s_hw.low[i], 1, false);
    if (err != ESP_OK)
    {
      return err;
    }
    err = mcpwm_generator_set_force_level(s_hw.high[i], -1, true);
    if (err != ESP_OK)
    {
      return err;
    }
    err = mcpwm_generator_set_force_level(s_hw.low[i], -1, true);
    if (err != ESP_OK)
    {
      return err;
    }
  }
  esp_err_t err = mcpwm_timer_start_stop(s_hw.timer, MCPWM_TIMER_START_NO_STOP); /* err：错误码。 */
  if (err == ESP_OK)
  {
    s_hw.timer_running = true;
  }
  return err;
}
#endif

/**
 * @brief 检查板级禁能及辅助泵授权；临时联调允许候选配置，正常模式仍要求硬件验证资格。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static bool power_permitted(void)
{
  if (s_status.mock)
  {
    return true;
  }
  const board_config_t *board = board_get_config(); /* board：板级。 */
  if (s_config.allow_unverified_test)
  {
    return !board_power_inhibited() &&
      (!s_config.auxiliary_pump_shared || s_config.auxiliary_pump_allowed);
  }
  return !board_power_inhibited() && board->validation == BOARD_VERIFIED &&
    board->pcb_identity_confirmed && board->power_polarity_verified &&
    board->safety_limits_verified && s_config.validation == BOARD_VERIFIED &&
    s_config.timing_verified && (s_config.skip_adc_monitoring || s_config.adc_limits_verified) &&
    s_config.power_sequence_verified &&
    (!s_config.auxiliary_pump_shared || s_config.auxiliary_pump_allowed);
}

/**
 * @brief 根据真实或模拟后端选择关断操作，真实硬件执行强制关管、关闭升压和停止定时器。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t backend_off(void)
{
  if (s_status.mock)
  {
    return s_mock_shutdown_error;
  }
#ifndef DRV_PUMP_HOST_TEST
  return hardware_force_off();
#else
  return ESP_ERR_NOT_SUPPORTED;
#endif
}

/**
 * @brief 根据后端类型返回模拟操作结果或拉高升压使能，开始泵供电稳定等待阶段。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t backend_power_on(void)
{
  if (s_status.mock)
  {
    return s_mock_operation_error;
  }
#ifndef DRV_PUMP_HOST_TEST
  return gpio_set_level(s_config.boost_gpio, 1);
#else
  return ESP_ERR_NOT_SUPPORTED;
#endif
}

/**
 * @brief 按后端类型返回模拟结果或调用 MCPWM 硬件启动函数，开始输出驱动波形。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t backend_start_pwm(void)
{
  if (s_status.mock)
  {
    return s_mock_operation_error;
  }
#ifndef DRV_PUMP_HOST_TEST
  return hardware_start_pwm();
#else
  return ESP_ERR_NOT_SUPPORTED;
#endif
}

/**
 * @brief 按后端类型读取模拟反馈或真实 ADC，返回泵电流、温度原始值及采样时间。
 * @param[in,out] sample 样本。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t backend_read(drv_pump_feedback_t *sample)
{
  if (s_status.mock)
  {
    *sample = s_mock_sample;
    return s_mock_read_error;
  }
#ifndef DRV_PUMP_HOST_TEST
  esp_err_t err =
    adc_oneshot_read(s_hw.adc, s_config.current_channel, &sample->current_raw); /* err：错误码。 */
  if (err != ESP_OK)
  {
    return err;
  }
  err = adc_oneshot_read(s_hw.adc, s_config.temperature_channel, &sample->temperature_raw);
  sample->timestamp_us = esp_timer_get_time();
  return err;
#else
  return ESP_ERR_NOT_SUPPORTED;
#endif
}

/**
 * @brief 检查反馈时间戳、ADC 有效范围和电流温度阈值，将异常汇总为泵故障位图。
 * @param[in] sample 样本。
 * @param[in] now 当前时间。
 * @return 返回 uint32_t 类型的计算或查询结果，具体取值见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static uint32_t feedback_faults(const drv_pump_feedback_t *sample, int64_t now)
{
  uint32_t faults = 0; /* faults：故障集合。 */
  if (sample->timestamp_us <= 0 || sample->timestamp_us > now ||
    now - sample->timestamp_us >= (int64_t)s_config.feedback_timeout_ms * 1000)
  {
    faults |= DRV_PUMP_FAULT_FEEDBACK_TIMEOUT;
  }
  if (sample->current_raw < 0 || sample->current_raw >= s_config.adc_max_raw ||
    sample->temperature_raw < s_config.temperature_valid_min_raw ||
    sample->temperature_raw > s_config.temperature_valid_max_raw)
  {
    faults |= DRV_PUMP_FAULT_FEEDBACK;
  }
  if (sample->current_raw >= s_config.current_trip_raw)
  {
    faults |= DRV_PUMP_FAULT_OVERCURRENT;
  }
  if ((s_config.temperature_hot_above &&
        sample->temperature_raw >= s_config.temperature_trip_raw) ||
    (!s_config.temperature_hot_above && sample->temperature_raw <= s_config.temperature_trip_raw))
  {
    faults |= DRV_PUMP_FAULT_OVERTEMPERATURE;
  }
  return faults;
}

/**
 * @brief 锁存泵故障及错误码，尝试关闭全部输出并发布故障状态，记录关断失败。
 * @param[in] faults 故障集合。
 * @param[in] cause cause。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t latch_fault(uint32_t faults, esp_err_t cause)
{
  s_status.faults |= faults;
  s_status.state = DRV_PUMP_FAULT;
  s_status.last_error = cause;
  s_status.shutdown_error = backend_off();
  s_status.outputs_commanded_off = s_status.shutdown_error == ESP_OK;
  if (s_status.shutdown_error != ESP_OK)
  {
    s_status.faults |= DRV_PUMP_FAULT_BACKEND;
  }
  publish_status();
  return cause;
}

/**
 * @brief 正常模式读取并检查 ADC 反馈，异常时关断；免 ADC 联调模式跳过采样，不伪造有效反馈。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t read_checked(void)
{
  if (s_config.skip_adc_monitoring)
  {
    return ESP_OK;
  }
  drv_pump_feedback_t sample = { 0 };    /* sample：样本。 */
  int64_t begin = esp_timer_get_time();  /* begin：起始。 */
  esp_err_t err = backend_read(&sample); /* err：错误码。 */
  if (err != ESP_OK)
  {
    return latch_fault(DRV_PUMP_FAULT_FEEDBACK, err);
  }
  s_status.feedback = sample;
  int64_t now = esp_timer_get_time();              /* now：当前时间。 */
  uint32_t faults = feedback_faults(&sample, now); /* faults：故障集合。 */
  if (now < begin || now - begin >= (int64_t)s_config.feedback_timeout_ms * 1000)
  {
    faults |= DRV_PUMP_FAULT_FEEDBACK_TIMEOUT;
  }
  if (faults)
  {
    return latch_fault(faults, ESP_ERR_INVALID_STATE);
  }
  return ESP_OK;
}

/**
 * @brief 登记 Core1 泵资源所有者，检查硬件资格及保护参数，初始化所选后端并建立停止状态。
 * @param[in] config 配置。
 * @param[in] mock 模拟。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t initialize(const drv_pump_config_t *config, bool mock)
{
  if (!config)
  {
    return ESP_ERR_INVALID_ARG;
  }
  if (s_owner || (!mock && xPortGetCoreID() != 1))
  {
    return ESP_ERR_INVALID_STATE;
  }
  s_owner = xTaskGetCurrentTaskHandle();
  s_config = *config;
  s_status = (drv_pump_status_t){ .state = DRV_PUMP_INHIBITED, .mock = mock };
  s_mock_read_error = ESP_OK;
  s_mock_operation_error = ESP_OK;
  s_mock_shutdown_error = ESP_OK;
  memset(&s_mock_sample, 0, sizeof(s_mock_sample));
  /* Qualification is checked BEFORE allocating or touching any real peripheral. */
  if (!power_permitted())
  {
    s_status.last_error = ESP_ERR_INVALID_STATE;
    publish_status();
    return ESP_OK;
  }
  esp_err_t err = validate_limits(); /* err：错误码。 */
  if (err != ESP_OK)
  {
    s_status.last_error = err;
    publish_status();
    return err;
  }
  s_backend_ready = true;
  if (!mock)
  {
#ifndef DRV_PUMP_HOST_TEST
    err = hardware_init();
#else
    err = ESP_ERR_NOT_SUPPORTED;
#endif
    if (err != ESP_OK)
    {
      return latch_fault(DRV_PUMP_FAULT_BACKEND, err);
    }
  }
  err = backend_off();
  if (err != ESP_OK)
  {
    return latch_fault(DRV_PUMP_FAULT_BACKEND, err);
  }
  s_status.state = DRV_PUMP_STOPPED;
  s_status.outputs_commanded_off = true;
  publish_status();
  return ESP_OK;
}

/**
 * @brief 读取默认泵配置，执行真实硬件资格检查并初始化泵驱动，资格不足时保持禁能状态。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_pump_init(void)
{
  drv_pump_config_t config;                     /* config：配置。 */
  esp_err_t err = drv_pump_get_config(&config); /* err：错误码。 */
  if (err != ESP_OK)
  {
    return err;
  }
  return initialize(&config, false);
}

/**
 * @brief 使用调用方提供的模拟参数初始化泵状态机，不创建真实 MCPWM 或 ADC 外设。
 * @param[in] simulation simulation。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_pump_init_mock(const drv_pump_config_t *simulation)
{
  return initialize(simulation, true);
}

/**
 * @brief 校验所有者、期限及反馈，先关断旧输出再开启升压，记录运行期限并进入供电等待状态。
 * @param[in] duration_ms 持续时间 毫秒。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_pump_run(uint32_t duration_ms)
{
  if (!is_owner() || s_status.state != DRV_PUMP_STOPPED || !s_backend_ready)
  {
    return ESP_ERR_INVALID_STATE;
  }
  if (duration_ms <= s_config.power_settle_ms || duration_ms > s_config.max_run_ms)
  {
    return ESP_ERR_INVALID_ARG;
  }
  if (!power_permitted())
  {
    return latch_fault(DRV_PUMP_FAULT_INHIBITED, ESP_ERR_INVALID_STATE);
  }
  esp_err_t err = read_checked(); /* err：错误码。 */
  if (err != ESP_OK)
  {
    return err;
  }
  err = backend_off();
  if (err != ESP_OK)
  {
    return latch_fault(DRV_PUMP_FAULT_BACKEND, err);
  }
  /* Mark off proof invalid BEFORE the enable write, including failed writes. */
  s_status.outputs_commanded_off = false;
  err = backend_power_on();
  if (err != ESP_OK)
  {
    return latch_fault(DRV_PUMP_FAULT_BACKEND, err);
  }
  s_start_us = esp_timer_get_time();
  s_last_poll_us = s_start_us;
  s_deadline_us = s_start_us + (int64_t)duration_ms * 1000;
  s_status.state = DRV_PUMP_STARTING;
  s_status.last_error = ESP_OK;
  publish_status();
  return ESP_OK;
}

/**
 * @brief 检查运行期限、轮询间隔和电流温度反馈，供电稳定后启动 PWM，异常时锁存故障并关断。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_pump_poll(void)
{
  if (!is_owner())
  {
    return ESP_ERR_INVALID_STATE;
  }
  if (s_status.state != DRV_PUMP_STARTING && s_status.state != DRV_PUMP_RUNNING)
  {
    return ESP_OK;
  }
  int64_t now = esp_timer_get_time(); /* now：当前时间。 */
  if (!power_permitted())
  {
    return latch_fault(DRV_PUMP_FAULT_INHIBITED, ESP_ERR_INVALID_STATE);
  }
  if (now >= s_deadline_us)
  {
    return latch_fault(DRV_PUMP_FAULT_RUN_TIMEOUT, ESP_ERR_TIMEOUT);
  }
  if (now < s_last_poll_us || now - s_last_poll_us >= (int64_t)s_config.feedback_timeout_ms * 1000)
  {
    return latch_fault(DRV_PUMP_FAULT_FEEDBACK_TIMEOUT, ESP_ERR_TIMEOUT);
  }
  s_last_poll_us = now;
  esp_err_t err = read_checked(); /* err：错误码。 */
  if (err != ESP_OK)
  {
    return err;
  }
  /* ADC reads can take time: never start PWM after the runtime deadline. */
  now = esp_timer_get_time();
  if (now >= s_deadline_us)
  {
    return latch_fault(DRV_PUMP_FAULT_RUN_TIMEOUT, ESP_ERR_TIMEOUT);
  }
  if (s_status.state == DRV_PUMP_STARTING &&
    now - s_start_us >= (int64_t)s_config.power_settle_ms * 1000)
  {
    err = backend_start_pwm();
    if (err != ESP_OK)
    {
      return latch_fault(DRV_PUMP_FAULT_BACKEND, err);
    }
    s_status.state = DRV_PUMP_RUNNING;
  }
  publish_status();
  return ESP_OK;
}

/**
 * @brief 由资源所有者关闭泵后端输出，记录关断结果；未处于故障态时恢复停止状态。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_pump_stop(void)
{
  if (!is_owner())
  {
    return ESP_ERR_INVALID_STATE;
  }
  if (!s_backend_ready)
  {
    /* Inhibited initialization never commanded a physical safe state. */
    return ESP_ERR_INVALID_STATE;
  }
  esp_err_t err = backend_off(); /* err：错误码。 */
  s_status.shutdown_error = err;
  s_status.outputs_commanded_off = err == ESP_OK;
  if (err != ESP_OK)
  {
    return latch_fault(DRV_PUMP_FAULT_BACKEND, err);
  }
  if (s_status.state != DRV_PUMP_FAULT)
  {
    s_status.state = DRV_PUMP_STOPPED;
  }
  publish_status();
  return ESP_OK;
}

/**
 * @brief 由资源所有者锁存外部故障，立即进入统一故障关断流程。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_pump_trip(void)
{
  if (!is_owner() || !s_backend_ready)
  {
    return ESP_ERR_INVALID_STATE;
  }
  return latch_fault(DRV_PUMP_FAULT_EXTERNAL, ESP_ERR_INVALID_STATE);
}

/**
 * @brief 检查所有者、硬件资格及反馈，确认可恢复后清除泵故障并返回停止状态。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_pump_clear_fault(void)
{
  if (!is_owner() || s_status.state != DRV_PUMP_FAULT || !s_backend_ready || !power_permitted())
  {
    return ESP_ERR_INVALID_STATE;
  }
  /* Backend faults require deinit/reinitialization, never a blind restart. */
  if (s_status.faults & DRV_PUMP_FAULT_BACKEND)
  {
    return ESP_ERR_INVALID_STATE;
  }
  esp_err_t err = drv_pump_stop(); /* err：错误码。 */
  if (err != ESP_OK)
  {
    return err;
  }
  err = read_checked();
  if (err != ESP_OK)
  {
    return err;
  }
  s_status.faults = DRV_PUMP_FAULT_NONE;
  s_status.state = DRV_PUMP_STOPPED;
  s_status.last_error = ESP_OK;
  publish_status();
  return ESP_OK;
}

/**
 * @brief 由资源所有者关闭并释放泵硬件或模拟后端，清除所有者和驱动状态。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_pump_deinit(void)
{
  if (!is_owner())
  {
    return ESP_ERR_INVALID_STATE;
  }
  esp_err_t err = ESP_OK; /* err：错误码。 */
  if (s_backend_ready)
  {
    err = backend_off();
#ifndef DRV_PUMP_HOST_TEST
    if (err == ESP_OK && !s_status.mock)
    {
      err = hardware_cleanup();
    }
#endif
    if (err != ESP_OK)
    {
      return latch_fault(DRV_PUMP_FAULT_BACKEND, err);
    }
  }
  s_backend_ready = false;
  s_owner = NULL;
  s_status = (drv_pump_status_t){ .state = DRV_PUMP_UNINITIALIZED };
  publish_status();
  return ESP_OK;
}

/**
 * @brief 在临界区内复制已发布的泵状态，包括运行状态、反馈、故障和关断结果。
 * @param[out] out 输出。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_pump_get_status(drv_pump_status_t *out)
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

/**
 * @brief 在模拟模式下注入电流温度样本和读取错误，供状态机保护测试使用。
 * @param[in] sample 样本。
 * @param[in] read_error 读取 错误。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_pump_mock_feedback(const drv_pump_feedback_t *sample, esp_err_t read_error)
{
  if (!is_owner() || !s_status.mock || !sample)
  {
    return ESP_ERR_INVALID_STATE;
  }
  s_mock_sample = *sample;
  s_mock_read_error = read_error;
  return ESP_OK;
}

/**
 * @brief 在模拟模式下注入启动操作及关断错误，供后端异常路径测试使用。
 * @param[in] operation_error 操作 错误。
 * @param[in] shutdown_error 关断 错误。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_pump_mock_backend_error(esp_err_t operation_error, esp_err_t shutdown_error)
{
  if (!is_owner() || !s_status.mock)
  {
    return ESP_ERR_INVALID_STATE;
  }
  s_mock_operation_error = operation_error;
  s_mock_shutdown_error = shutdown_error;
  return ESP_OK;
}

#ifndef DRV_PUMP_HOST_TEST
/**
 * @brief 提供候选 PWM、桥臂及 ADC 映射配置；死区和保护参数保留待验证状态。
 * @param[out] out 输出。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_pump_get_config(drv_pump_config_t *out)
{
  if (!out)
  {
    return ESP_ERR_INVALID_ARG;
  }
  *out = (drv_pump_config_t){
    .validation = BOARD_CANDIDATE,
    /* User-selected 20 kHz test target; hardware operating point remains unverified. */
    .frequency_hz = BOARD_PUMP_FREQUENCY_HZ,
    .resolution_hz = BOARD_PUMP_RESOLUTION_HZ,
    .deadtime_ns = BOARD_PUMP_DEADTIME_NS,
    .mcpwm_group = 0,
    .high_gpio = { DRV_PUMP_L_PWM_GPIO, DRV_PUMP_R_PWM_GPIO },
    .low_gpio = { DRV_PUMP_R_PWM_N_GPIO, DRV_PUMP_L_PWM_N_GPIO },
    .boost_gpio = DRV_PUMP_BOOST_EN_GPIO,
    .adc_unit = 1,
    .current_channel = (DRV_ADC_PUMP_CURRENT_GPIO - 1),
    .temperature_channel = (DRV_ADC_PUMP_TEMP_GPIO - 1),
    .adc_max_raw = BOARD_PUMP_ADC_MAX_RAW,
    .temperature_hot_above = BOARD_PUMP_TEMPERATURE_HOT_ABOVE,
    .skip_adc_monitoring = BOARD_PUMP_SKIP_ADC_MONITORING,
    .allow_unverified_test = BOARD_POWER_BRINGUP_ENABLED,
    .power_settle_ms = BOARD_PUMP_POWER_SETTLE_MS,
    .feedback_timeout_ms = BOARD_PUMP_POLL_TIMEOUT_MS,
    .max_run_ms = BOARD_PUMP_MAX_RUN_MS,
    /* Bring-up authorization does not set electrical qualification flags. */
    .auxiliary_pump_shared = true,
    .auxiliary_pump_allowed = BOARD_PUMP_AUXILIARY_ALLOWED,
  };
  return ESP_OK;
}

#endif
