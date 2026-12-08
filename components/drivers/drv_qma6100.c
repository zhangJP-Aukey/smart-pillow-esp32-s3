/**
 * @file drv_qma6100.c
 * @brief qma6100实现。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#include "sdkconfig.h"
#include "drv_qma6100.h"
#include "qma6100_math.h"
#include "board_init.h"
#include "drv_i2c.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

/* QST-PD-B002-22 Rev E: p14 initialization, p29 XYZ, p33-34 ODR, p41-42 INT1. */
enum
{
  REG_ID = 0x00,
  REG_XYZ = 0x01,
  REG_RANGE = 0x0f,
  REG_BW = 0x10,
  REG_PM = 0x11,
  REG_INT_EN = 0x17,
  REG_INT_MAP = 0x1a,
  REG_INT_PIN = 0x20,
  REG_INT_CFG = 0x21,
  DATA_READY = 0x10,
  MODE_ACTIVE = 0x80
};

static drv_qma6100_config_t s_board; /* s_board：板级。 */
static bool s_board_ready, s_ready, s_gpio_ready,
  s_handler_ready; /* s_board_ready：板级 就绪标志；s_ready：就绪标志；s_gpio_ready：GPIO
                      就绪标志；s_handler_ready：处理器 就绪标志。 */
static uint8_t s_range, s_bw, s_pm;       /* s_range：量程；s_bw：bw；s_pm：pm。 */
static uint32_t s_odr_millihz;            /* s_odr_millihz：odr 毫赫兹。 */
static uint8_t s_chip_id;                 /* s_chip_id：芯片 标识。 */
static uint32_t s_generation, s_sequence; /* s_generation：代次；s_sequence：序号。 */
static int64_t s_ready_after;             /* s_ready_after：就绪标志 之后。 */
static qma6100_mode_t s_mode;             /* s_mode：模式。 */
static SemaphoreHandle_t s_edge;          /* s_edge：边沿。 */

/**
 * @brief 加载 QMA6100 板级配置，校验中断电气要求并建立量程、ODR 和采集模式状态。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t load_board(void)
{
  if (s_board_ready)
  {
    return ESP_OK;
  }
  esp_err_t err = drv_qma6100_get_config(&s_board); /* err：错误码。 */
  if (err != ESP_OK)
  {
    return err;
  }
  if (!s_board.int1_open_drain || !s_board.int1_active_low || !s_board.falling_edge)
  {
    return ESP_ERR_NOT_SUPPORTED;
  }
  s_range = s_board.range_g;
  s_odr_millihz = s_board.odr_millihz;
  s_mode = QMA6100_POLLING;
  if (s_board.use_interrupt)
  {
    s_mode = QMA6100_INTERRUPT;
  }
  s_board_ready = true;
  return ESP_OK;
}

/**
 * @brief 在持有总线锁时，通过写寄存器地址后读的 I2C 组合事务取得 QMA6100 数据。
 * @param[in] reg 寄存器。
 * @param[in,out] data 数据。
 * @param[in] count 数量。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t read_register(uint8_t reg, uint8_t *data, size_t count)
{
  return drv_i2c_write_read_locked(s_board.address, &reg, 1, data, count);
}

/**
 * @brief 读取并按掩码修改 QMA6100 寄存器，写回后读回校验目标位。
 * @param[in] reg 寄存器。
 * @param[in] mask 位掩码。
 * @param[in] value 数值。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t update_register(uint8_t reg, uint8_t mask, uint8_t value)
{
  uint8_t old;                                 /* old：旧值。 */
  esp_err_t err = read_register(reg, &old, 1); /* err：错误码。 */
  if (err != ESP_OK)
  {
    return err;
  }
  uint8_t data[] = { reg, (old & (uint8_t)~mask) | (value & mask) }; /* data：数据。 */
  err = drv_i2c_write_locked(s_board.address, data, sizeof(data));

  if (err != ESP_OK)
  {
    return err;
  }
  uint8_t actual; /* actual：实际值。 */
  err = read_register(reg, &actual, 1);
  if (err == ESP_OK && (actual & mask) != (value & mask))
  {
    return ESP_ERR_INVALID_RESPONSE;
  }
  return err;
}

/**
 * @brief 确保 I2C 总线已初始化，再通过统一总线事务入口加锁执行 QMA6100 操作回调。
 * @param[in] operation 操作。
 * @param[in,out] context 上下文。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t execute(drv_i2c_operation_t operation, void *context)
{
  esp_err_t err = drv_i2c_init(); /* err：错误码。 */
  if (err != ESP_OK)
  {
    return err;
  }
  /* Upstream address 0x12: serialize with mux transactions, no mux dependency. */
  return drv_i2c_execute(operation, context);
}

/**
 * @brief 在已加锁事务中读取 QMA6100 芯片 ID 寄存器到调用方缓冲区。
 * @param[in,out] context 上下文。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t read_id(void *context)
{
  return read_register(REG_ID, context, 1);
}

/**
 * @brief 检查输出指针并加载板级配置，在总线锁保护下读取 QMA6100 芯片 ID。
 * @param[in,out] id 标识。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_qma6100_read_chip_id(uint8_t *id)
{
  if (!id)
  {
    return ESP_ERR_INVALID_ARG;
  }
  esp_err_t err = load_board(); /* err：错误码。 */
  if (err != ESP_OK)
  {
    return err;
  }
  return execute(read_id, id);
}

/**
 * @brief 将支持的加速度量程转换为 QMA6100 量程寄存器编码，不支持的量程返回零。
 * @param[in] range 量程。
 * @return 返回 uint8_t 类型的计算或查询结果，具体取值见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static uint8_t range_code(uint8_t range)
{
  switch (range)
  {
  case 2:
    return 0x01;
  case 4:
    return 0x02;
  case 8:
    return 0x04;
  case 16:
    return 0x08;
  case 32:
    return 0x0f;
  default:
    return 0;
  }
}

/**
 * @brief 在 QMA6100 数据就绪中断中释放采样信号量，必要时请求中断退出后的任务切换。
 * @param[in,out] unused unused。
 * @return 无返回值。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static void interrupt_handler(void *unused)
{
  (void)unused;
  BaseType_t wake = pdFALSE; /* wake：唤醒标志。 */
  xSemaphoreGiveFromISR(s_edge, &wake);
  if (wake)
  {
    portYIELD_FROM_ISR();
  }
}

/**
 * @brief 创建中断同步信号量并配置 QMA6100 输入引脚，按采集模式安装 GPIO 中断处理器。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t prepare_input(void)
{
  if (!s_edge)
  {
    s_edge = xSemaphoreCreateBinary();
    if (!s_edge)
    {
      return ESP_ERR_NO_MEM;
    }
  }
  if (!GPIO_IS_VALID_GPIO(s_board.interrupt_pin))
  {
    return ESP_ERR_INVALID_ARG;
  }
  if (!s_gpio_ready)
  {
    const gpio_config_t config = { .pin_bit_mask = 1ULL << s_board.interrupt_pin,
      .mode = GPIO_MODE_INPUT,
      .pull_up_en = GPIO_PULLUP_DISABLE,
      .pull_down_en = GPIO_PULLDOWN_DISABLE,
      .intr_type = GPIO_INTR_DISABLE };   /* config：配置。 */
    esp_err_t err = gpio_config(&config); /* err：错误码。 */
    if (err != ESP_OK)
    {
      return err;
    }
    s_gpio_ready = true;
  }
  if (s_mode == QMA6100_INTERRUPT && !s_handler_ready)
  {
    /* Called by imu_acquire on Core1. ISR never accesses I2C or logs. */
    esp_err_t err = gpio_install_isr_service(0); /* err：错误码。 */
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE)
    {
      return err;
    }
    err = gpio_isr_handler_add(s_board.interrupt_pin, interrupt_handler, NULL);
    if (err != ESP_OK)
    {
      return err;
    }
    s_handler_ready = true;
  }
  return ESP_OK;
}

/**
 * @brief 将毫秒延时换算为至少一个 RTOS tick，阻塞当前任务等待传感器时序。
 * @param[in] ms 毫秒。
 * @return 无返回值。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static void delay_ms(uint32_t ms)
{
  TickType_t ticks = pdMS_TO_TICKS(ms); /* ticks：计数。 */
  if (!ticks)
  {
    ticks = 1;
  }
  vTaskDelay(ticks);
}

/**
 * @brief 在已加锁的 I2C 事务中写入 QMA6100 的单个寄存器值。
 * @param[in] reg 寄存器。
 * @param[in] value 数值。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t write_register(uint8_t reg, uint8_t value)
{
  const uint8_t data[] = { reg, value }; /* data：数据。 */
  return drv_i2c_write_locked(s_board.address, data, sizeof(data));
}

/**
 * @brief 校验芯片 ID，执行复位和 OTP 就绪检查，配置电源、量程、ODR 及数据就绪中断。
 * @param[in,out] unused unused。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t configure_sensor(void *unused)
{
  (void)unused;
  esp_err_t err = read_id(&s_chip_id); /* err：错误码。 */
  if (err != ESP_OK)
  {
    return err;
  }
  /* Rev E p29: low nibble is factory-defined, not necessarily zero. */
  if ((s_chip_id & 0xf0) != 0x90)
  {
    ESP_LOGE("qma6100", "Unexpected CHIP_ID=0x%02x; expected high nibble 0x9", s_chip_id);
    return ESP_ERR_INVALID_RESPONSE;
  }
  bool reset_done = false; /* reset_done：复位 完成标志。 */
  /* Software retry/time budgets, not guessed sensor safety thresholds. */
  for (unsigned attempt = 0; attempt < 3 && !reset_done; ++attempt)
  {
    err = write_register(0x36, 0xb6);
    if (err != ESP_OK)
    {
      return err;
    }
    delay_ms(1);
    err = write_register(0x36, 0x00);
    if (err != ESP_OK)
    {
      return err;
    }
    bool otp_done = false; /* otp_done：otp 完成标志。 */
    for (unsigned poll = 0; poll < 20; ++poll)
    {
      uint8_t status; /* status：状态。 */
      err = read_register(0x33, &status, 1);
      if (err != ESP_OK)
      {
        return err;
      }
      if ((status & 0x05) == 0x05)
      {
        otp_done = true;
        break;
      }
      delay_ms(1);
    }
    if (!otp_done)
    {
      continue;
    }
    uint8_t state; /* state：状态。 */
    err = read_register(0x45, &state, 1);
    if (err != ESP_OK)
    {
      return err;
    }
    reset_done = (state & 0xf0) == 0xc0;
  }
  if (!reset_done)
  {
    return ESP_ERR_TIMEOUT;
  }
  err = write_register(REG_PM, 0x80);
  if (err == ESP_OK)
  {
    err = write_register(REG_PM, 0x84);
  }
  if (err == ESP_OK)
  {
    err = write_register(0x4a, 0x20);
  }
  if (err == ESP_OK)
  {
    err = write_register(0x56, 0x01);
  }
  if (err == ESP_OK)
  {
    err = write_register(0x5f, 0x80);
  }
  if (err != ESP_OK)
  {
    return err;
  }
  delay_ms(1);
  err = write_register(0x5f, 0x00);
  if (err == ESP_OK)
  {
    err = update_register(REG_PM, 0xbf, 0x84);
  }
  /* LPF/HPF disabled; only documented ODR table at fixed 51.2kHz MCLK. */
  if (err == ESP_OK)
  {
    err = update_register(REG_RANGE, 0x4f, range_code(s_range));
  }
  if (err == ESP_OK)
  {
    err = update_register(REG_BW, 0xff, (uint8_t)qma6100_odr_code(s_odr_millihz));
  }
  /* Own both interrupt outputs: only DRDY is enabled and mapped to INT1. */
  for (uint8_t reg = 0x16; reg <= 0x1c && err == ESP_OK; ++reg)
  {
    err = write_register(reg, 0);
  }
  if (err == ESP_OK)
  {
    err = update_register(REG_INT_PIN, 0x03, 0x02);
  }
  if (err == ESP_OK)
  {
    err = update_register(REG_INT_CFG, 0x41, 0);
  }
  uint8_t enable = 0; /* enable：启用。 */
  if (s_mode == QMA6100_INTERRUPT)
  {
    enable = DATA_READY;
  }
  if (err == ESP_OK)
  {
    err = update_register(REG_INT_MAP, DATA_READY, enable);
  }
  if (err == ESP_OK)
  {
    err = update_register(REG_INT_EN, DATA_READY, enable);
  }
  if (err == ESP_OK)
  {
    err = read_register(REG_BW, &s_bw, 1);
  }
  if (err == ESP_OK)
  {
    err = read_register(REG_PM, &s_pm, 1);
  }
  if (err == ESP_OK)
  {
    s_generation = drv_i2c_generation_locked();
  }
  return err;
}

/**
 * @brief 加载配置并准备输入资源，在总线锁内初始化 QMA6100，按需启用中断并记录就绪时间。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_qma6100_init(void)
{
  if (s_ready)
  {
    return ESP_OK;
  }
  esp_err_t err = load_board(); /* err：错误码。 */
  if (err == ESP_OK && s_gpio_ready)
  {
    err = gpio_intr_disable(s_board.interrupt_pin);
  }
  if (err == ESP_OK)
  {
    err = prepare_input();
  }
  if (err == ESP_OK)
  {
    xSemaphoreTake(s_edge, 0);
  }
  if (err == ESP_OK)
  {
    err = execute(configure_sensor, NULL);
  }
  if (err == ESP_OK && s_mode == QMA6100_INTERRUPT)
  {
    err = gpio_set_intr_type(s_board.interrupt_pin, GPIO_INTR_NEGEDGE);
    if (err == ESP_OK)
    {
      err = gpio_intr_enable(s_board.interrupt_pin);
    }
  }
  s_ready = err == ESP_OK;
  if (s_ready)
  {
    /* Scheduling grace only; NEWDATA flags, not this delay, decide validity. */
    s_ready_after = esp_timer_get_time() + 1000;
    ESP_LOGI("qma6100", "ID=0x%02x range=+-%ug mode=%d ODR=%lu mHz BW=0x%02x PM=0x%02x", s_chip_id,
      s_range, s_mode, (unsigned long)s_odr_millihz, s_bw, s_pm);
  }
  return err;
}

/**
 * @brief 检查总线恢复代次，读取并解码三轴原始加速度，换算为 g 并校验三轴新数据标志。
 * @param[in,out] context 上下文。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t acquire(void *context)
{
  qma6100_sample_t *out = context; /* out：输出。 */
  if (drv_i2c_generation_locked() != s_generation)
  {
    return ESP_ERR_INVALID_STATE;
  }
  uint8_t data[6]; /* data：数据。 */
  out->acquired_us = esp_timer_get_time();
  esp_err_t err = read_register(REG_XYZ, data, sizeof(data)); /* err：错误码。 */
  if (err != ESP_OK)
  {
    return err;
  }
  for (unsigned i = 0; i < 3; ++i)
  {
    out->raw[i] = qma6100_decode_axis(data[2 * i], data[2 * i + 1]);
    out->acceleration_g[i] = qma6100_raw_to_g(out->raw[i], s_range);
    if (data[2 * i] & 1U)
    {
      out->new_data_mask |= 1U << i;
    }
  }
  if (out->new_data_mask != 0x07)
  {
    return ESP_ERR_NOT_FINISHED;
  }
  return ESP_OK;
}

/**
 * @brief 检查驱动就绪和稳定等待时间，采集三轴样本并填入配置、时间戳、有效性及错误码。
 * @param[out] out 输出。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_qma6100_read(qma6100_sample_t *out)
{
  if (!out)
  {
    return ESP_ERR_INVALID_ARG;
  }
  *out = (qma6100_sample_t){ .sequence = ++s_sequence,
    .range_g = s_range,
    .bw_register = s_bw,
    .pm_register = s_pm,
    .odr_millihz = s_odr_millihz,
    .error = ESP_ERR_INVALID_STATE };
  if (!s_ready)
  {
    return out->error;
  }
  if (esp_timer_get_time() < s_ready_after)
  {
    out->error = ESP_ERR_NOT_FINISHED;
    return out->error;
  }
  out->error = execute(acquire, out);
  out->valid = out->error == ESP_OK;
  if (out->error != ESP_OK && out->error != ESP_ERR_NOT_FINISHED)
  {
    s_ready = false;
  }
  return out->error;
}

/**
 * @brief 校验新量程，更新量程状态并重新初始化 QMA6100，使配置写入传感器。
 * @param[in] range_g 量程。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_qma6100_set_range(uint8_t range_g)
{
  if (!range_code(range_g))
  {
    return ESP_ERR_INVALID_ARG;
  }
  esp_err_t err = load_board(); /* err：错误码。 */
  if (err != ESP_OK)
  {
    return err;
  }
  s_range = range_g;
  s_ready = false;
  return drv_qma6100_init();
}

/**
 * @brief 校验轮询或中断模式，关闭旧中断并清除待处理信号，然后按新模式重新初始化。
 * @param[in] mode 模式。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_qma6100_set_mode(qma6100_mode_t mode)
{
  if (mode != QMA6100_POLLING && mode != QMA6100_INTERRUPT)
  {
    return ESP_ERR_INVALID_ARG;
  }
  esp_err_t err = load_board(); /* err：错误码。 */
  if (err != ESP_OK)
  {
    return err;
  }
  if (s_gpio_ready)
  {
    err = gpio_intr_disable(s_board.interrupt_pin);
    if (err != ESP_OK)
    {
      return err;
    }
  }
  s_mode = mode;
  s_ready = false;
  if (s_edge)
  {
    xSemaphoreTake(s_edge, 0);
  }
  return drv_qma6100_init();
}

/**
 * @brief 校验毫赫兹采样率是否具有寄存器编码，更新 ODR 并重新初始化传感器。
 * @param[in] millihz 毫赫兹。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_qma6100_set_odr_millihz(uint32_t millihz)
{
  if (qma6100_odr_code(millihz) < 0)
  {
    return ESP_ERR_INVALID_ARG;
  }
  esp_err_t err = load_board(); /* err：错误码。 */
  if (err != ESP_OK)
  {
    return err;
  }
  s_odr_millihz = millihz;
  s_ready = false;
  return drv_qma6100_init();
}

/**
 * @brief 检查整数赫兹范围，将采样率转换为毫赫兹后调用 ODR 配置入口。
 * @param[in] hz 赫兹。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_qma6100_set_odr_hz(uint32_t hz)
{
  if (hz > 1600)
  {
    return ESP_ERR_INVALID_ARG;
  }
  return drv_qma6100_set_odr_millihz(hz * 1000);
}

/**
 * @brief 中断模式下等待数据就绪信号，其他状态按板级轮询周期延时。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void drv_qma6100_wait(void)
{
  if (s_ready && s_mode == QMA6100_INTERRUPT)
  {
    /* Latest sample only: DRDY pulses coalesce, not lossless FIFO streaming. */
    xSemaphoreTake(s_edge, pdMS_TO_TICKS(s_board.stale_ms));
  }
  else
  {
    uint32_t period = 20; /* period：周期。 */
    if (s_board_ready)
    {
      period = s_board.poll_ms;
    }
    vTaskDelay(pdMS_TO_TICKS(period));
  }
}

/**
 * @brief 返回 QMA6100 地址、量程、ODR、中断电气属性及轮询和超龄参数。
 * @param[out] out 输出。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_qma6100_get_config(drv_qma6100_config_t *out)
{
  if (!out)
  {
    return ESP_ERR_INVALID_ARG;
  }
  *out = (drv_qma6100_config_t){ .address = 0x12, /* V0.0.4 schematic p6: AD0 grounded. */
    .interrupt_pin = DRV_QMA6100_INT_GPIO,
    .range_g = 2,
#ifdef CONFIG_PILLOW_IMU_INTERRUPT
    .use_interrupt = true,
#endif
    .int1_open_drain = true,
    .int1_active_low = true,
    .falling_edge = true,
    .poll_ms = 20, /* Host polling period, NOT the sensor ODR. */
    .stale_ms = 500,
    .odr_millihz = 50000, /* Rev E p33: code5, MCLK=51.2kHz. */
    .validation = board_get_config()->validation };
  return ESP_OK;
}
