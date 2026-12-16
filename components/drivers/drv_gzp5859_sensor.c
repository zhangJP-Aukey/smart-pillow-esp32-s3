/**
 * @file drv_gzp5859_sensor.c
 * @brief GZP5859D八路压力采集实现。
 * @author zhang
 * @date 2026-12-08
 */
#include "drv_i2c.h"
#include "drv_gzp5859_sensor.h"
#include "drv_tca9548a.h"
#include "board_init.h"
#include "sdkconfig.h"
#include "esp_timer.h"
#include <string.h>
#include <limits.h>

/**
 * @brief 截取原始值低 24 位并进行二进制补码符号扩展，返回有符号压力码。
 * @param[in] raw 原始值。
 * @return 返回 int32_t 类型的计算或查询结果，具体取值见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
int32_t gzp5859d_signed24(uint32_t raw)
{
  raw &= 0xffffffU;
  if (raw & 0x800000U)
  {
    return (int32_t)raw - 16777216;
  }
  else
  {
    return (int32_t)raw;
  }
}

/**
 * @brief 按配置量程跨度将有符号原始压力码换算为帕，并进行正负对称舍入。
 * @param[in] raw 原始值。
 * @param[in] min_pa 最小 帕。
 * @param[in] max_pa 最大 帕。
 * @return 返回 int32_t 类型的计算或查询结果，具体取值见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
int32_t gzp5859d_pressure_pa(int32_t raw, int32_t min_pa, int32_t max_pa)
{
  int64_t value = (int64_t)raw * ((int64_t)max_pa - min_pa); /* value：数值。 */
  if (value >= 0)
  {
    return (int32_t)((value + 1048576) / 2097152);
  }
  return (int32_t)((value - 1048576) / 2097152);
}

/**
 * @brief 比较并交换三个压力样本，返回中间值以抑制单点尖峰。
 * @param[in] a 临时值。
 * @param[in] b 字节。
 * @param[in] c 临时数据。
 * @return 返回 int32_t 类型的计算或查询结果，具体取值见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
int32_t gzp5859d_median3(int32_t a, int32_t b, int32_t c)
{
  if (a > b)
  {
    int32_t t = a; /* t：临时量。 */
    a = b;
    b = t;
  }
  if (b > c)
  {
    int32_t t = b; /* t：临时量。 */
    b = c;
    c = t;
  }
  if (a > b)
  {
    return a;
  }
  else
  {
    return b;
  }
}

/* Datasheet p13-18. No undocumented busy/status bits or old HPS registers. */
enum
{
  GZP_ID = 0x00,
  GZP_CONTROL = 0x01,
  GZP_OSR = 0x02,
  GZP_DATA = 0x04,
  GZP_NORMAL_OSR1024 = 0x49
};

typedef struct
{
  bool configured, filter_ready, zero_calibrated; /* configured：配置完成标志；filter_ready：滤波
                                                     就绪标志；zero_calibrated：零点 已校准。 */
  uint32_t bus_generation, sequence, last_raw,
    same_count; /* bus_generation：总线 代次；sequence：序号；last_raw：上次
                   原始值；same_count：same 数量。 */
  int64_t ready_after_us, filter_q8; /* ready_after_us：就绪标志 之后 微秒；filter_q8：滤波 q8。 */
  int32_t history[3], zero_pa;       /* history：history；zero_pa：零点 帕。 */
  unsigned history_count,
    history_index;                  /* history_count：history 数量；history_index：history 索引。 */
  uint16_t zero_target, zero_count; /* zero_target：零点 目标；zero_count：零点 数量。 */
  int64_t zero_sum;                 /* zero_sum：零点 累计和。 */
  int32_t zero_min, zero_max;       /* zero_min：零点 最小；zero_max：零点 最大。 */
} channel_state_t;

static channel_state_t s_channels[8]; /* s_channels：channels。 */
static drv_i2c_config_t s_config;     /* s_config：配置。 */
static bool s_initialized;            /* s_initialized：初始化标志。 */
static uint32_t s_sequence;           /* s_sequence：序号。 */
static pillow_zero_status_t s_zero;   /* s_zero：零点。 */

/**
 * @brief 清空通道历史样本和 IIR 累积状态，使下一次有效压力重新建立滤波基线。
 * @param[in,out] state 状态。
 * @return 无返回值。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static void reset_filter(channel_state_t *state)
{
  state->filter_ready = false;
  state->history_count = state->history_index = 0;
  state->same_count = 0;
}

/**
 * @brief 在已加锁的压力通道事务中，从指定寄存器读取传感器数据。
 * @param[in] reg 寄存器。
 * @param[in,out] data 数据。
 * @param[in] count 数量。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t read_reg(uint8_t reg, uint8_t *data, size_t count)
{
  return drv_i2c_write_read_locked(s_config.pressure_address, &reg, 1, data, count);
}

/**
 * @brief 在已加锁的压力通道事务中，将寄存器地址和配置值写入压力传感器。
 * @param[in] reg 寄存器。
 * @param[in] value 数值。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t write_reg(uint8_t reg, uint8_t value)
{
  const uint8_t data[] = { reg, value }; /* data：数据。 */
  return drv_i2c_write_locked(s_config.pressure_address, data, 2);
}

typedef struct
{
  unsigned channel;                 /* channel：通道。 */
  pillow_pressure_sample_t *sample; /* sample：样本。 */
} read_request_t;

/**
 * @brief 检查通道 ID 和连续采样模式，必要时配置并等待稳定，读取压力温度原始值并换算未滤波压力。
 * @param[in,out] arg 参数。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t read_one(void *arg)
{
  read_request_t *request = arg;                          /* request：请求。 */
  channel_state_t *state = &s_channels[request->channel]; /* state：状态。 */
  pillow_pressure_sample_t *sample = request->sample;     /* sample：样本。 */
  uint32_t generation = drv_i2c_generation_locked();      /* generation：代次。 */
  if (state->configured && generation != state->bus_generation)
  {
    state->configured = false;
    reset_filter(state);
  }
  uint8_t id = 0, mode = 0;                 /* id：标识；mode：模式。 */
  esp_err_t err = read_reg(GZP_ID, &id, 1); /* err：错误码。 */
  sample->chip_id = id;
  if (err != ESP_OK)
  {
    return err;
  }
  if (id != GZP5859D_C_ADD)
  {
    sample->error = PRESSURE_ID_ERROR;
    return ESP_ERR_INVALID_RESPONSE;
  }
  if (!state->configured)
  {
    uint8_t control = 0; /* control：控制。 */
    err = read_reg(GZP_CONTROL, &control, 1);
    if (err == ESP_OK)
    {
      err = write_reg(GZP_CONTROL, (control & 0xfcU) | 1U);
    }
    if (err == ESP_OK)
    {
      err = write_reg(GZP_OSR, GZP_NORMAL_OSR1024);
    }
    if (err == ESP_OK)
    {
      err = read_reg(GZP_OSR, &mode, 1);
    }
    sample->mode_register = mode;
    if (err != ESP_OK)
    {
      return err;
    }
    if (mode != GZP_NORMAL_OSR1024)
    {
      sample->error = PRESSURE_MODE_ERROR;
      return ESP_ERR_INVALID_RESPONSE;
    }
    state->configured = true;
    state->bus_generation = generation;
    state->ready_after_us = esp_timer_get_time() + (int64_t)CONFIG_PILLOW_GZP_SETTLE_MS * 1000;
    reset_filter(state);
    sample->error = PRESSURE_NOT_READY;
    return ESP_ERR_NOT_FINISHED;
  }
  if (esp_timer_get_time() < state->ready_after_us)
  {
    sample->error = PRESSURE_NOT_READY;
    return ESP_ERR_NOT_FINISHED;
  }
  err = read_reg(GZP_OSR, &mode, 1);
  sample->mode_register = mode;
  if (err != ESP_OK)
  {
    return err;
  }
  if (mode != GZP_NORMAL_OSR1024)
  {
    sample->error = PRESSURE_MODE_ERROR;
    return ESP_ERR_INVALID_RESPONSE;
  }
  uint8_t data[5]; /* data：数据。 */
  sample->acquired_us = esp_timer_get_time();
  err = read_reg(GZP_DATA, data, sizeof(data));
  if (err != ESP_OK)
  {
    return err;
  }
  sample->raw_u24 = ((uint32_t)data[0] << 16) | ((uint32_t)data[1] << 8) | data[2];
  sample->raw_s24 = gzp5859d_signed24(sample->raw_u24);
  uint16_t temp = ((uint16_t)data[3] << 8) | data[4]; /* temp：温度。 */
  sample->raw_temperature = (int16_t)(temp & 0x8000 ? (int32_t)temp - 65536 : temp);
  sample->unfiltered_pa =
    gzp5859d_pressure_pa(sample->raw_s24, s_config.pressure_min_pa, s_config.pressure_max_pa);
  return ESP_OK;
}

/**
 * @brief 加载压力配置并校验八路复用器映射无重复，初始化 TCA9548A 并清空通道采样状态。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_pressure_init(void)
{
  if (s_initialized)
  {
    return ESP_OK;
  }
  esp_err_t err = drv_i2c_get_config(&s_config); /* err：错误码。 */
  if (err != ESP_OK)
  {
    return err;
  }
  for (unsigned i = 0; i < 8; ++i)
  {
    if (s_config.pressure_channel[i] > 7)
    {
      return ESP_ERR_INVALID_ARG;
    }
    for (unsigned j = 0; j < i; ++j)
    {
      if (s_config.pressure_channel[j] == s_config.pressure_channel[i])
      {
        return ESP_ERR_INVALID_ARG;
      }
    }
  }
  err = drv_tca9548a_init();
  if (err != ESP_OK)
  {
    return err;
  }
  memset(s_channels, 0, sizeof(s_channels));
  s_initialized = true;
  return ESP_OK;
}

/**
 * @brief 将指定通道的零点校准标记为失败，清除待校准位并停止累计样本。
 * @param[in] channel 通道。
 * @return 无返回值。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static void fail_zero(unsigned channel)
{
  uint8_t bit = 1U << channel; /* bit：位。 */
  if (s_zero.pending_mask & bit)
  {
    s_zero.pending_mask &= (uint8_t)~bit;
    s_zero.failed_mask |= bit;
    s_channels[channel].zero_target = 0;
  }
}

/**
 * @brief 累计零点样本并检查幅值和离散程度，达到样本数后保存零点并重置滤波状态。
 * @param[in] channel 通道。
 * @param[in] value 数值。
 * @return 无返回值。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static void update_zero(unsigned channel, int32_t value)
{
  channel_state_t *state = &s_channels[channel]; /* state：状态。 */
  if (!state->zero_target)
  {
    return;
  }
  if (value < -CONFIG_PILLOW_GZP_ZERO_MAX_PA || value > CONFIG_PILLOW_GZP_ZERO_MAX_PA)
  {
    fail_zero(channel);
    return;
  }
  if (value < state->zero_min)
  {
    state->zero_min = value;
  }
  if (value > state->zero_max)
  {
    state->zero_max = value;
  }
  if (state->zero_max - state->zero_min > CONFIG_PILLOW_GZP_ZERO_SPREAD_PA)
  {
    fail_zero(channel);
    return;
  }
  state->zero_sum += value;
  if (++state->zero_count == state->zero_target)
  {
    state->zero_pa = (int32_t)(state->zero_sum / state->zero_count);
    state->zero_calibrated = true;
    state->zero_target = 0;
    reset_filter(state);
    uint8_t bit = 1U << channel; /* bit：位。 */
    s_zero.pending_mask &= (uint8_t)~bit;
    s_zero.completed_mask |= bit;
  }
}

/**
 * @brief 对压力样本先执行三点中值滤波，再以定点累积实现 IIR 平滑，返回滤波压力。
 * @param[in,out] state 状态。
 * @param[in] value 数值。
 * @return 返回 int32_t 类型的计算或查询结果，具体取值见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static int32_t filter(channel_state_t *state, int32_t value)
{
  state->history[state->history_index++ % 3] = value;
  if (state->history_count < 3)
  {
    ++state->history_count;
  }
  int32_t median = state->history_count < 3 ? value :
                                              gzp5859d_median3(state->history[0], state->history[1],
                                                state->history[2]); /* median：median。 */
  if (!state->filter_ready)
  {
    state->filter_q8 = (int64_t)median * 256;
    state->filter_ready = true;
  }
  else
  {
    state->filter_q8 +=
      ((int64_t)median * 256 - state->filter_q8) / (1U << CONFIG_PILLOW_GZP_IIR_SHIFT);
  }
  return (int32_t)(state->filter_q8 / 256);
}

/**
 * @brief 轮询八路压力，完成原始值解码、零点修正、范围检查和滤波，生成逐通道有效性及错误信息。
 * @param[out] out 输出。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_pressure_read_all(pillow_pressure_frame_t *out)
{
  if (!out)
  {
    return ESP_ERR_INVALID_ARG;
  }
  memset(out, 0, sizeof(*out));
  out->sequence = ++s_sequence;
  esp_err_t first = ESP_OK; /* first：首个。 */
  /* Re-attempt mux initialization after unplug/replug or failed recovery. */
  esp_err_t mux_status =
    s_initialized ? drv_tca9548a_init() : ESP_ERR_INVALID_STATE; /* mux_status：mux 状态。 */
  for (unsigned i = 0; i < PILLOW_PRESSURE_COUNT; ++i)
  {
    pillow_pressure_sample_t *sample = &out->channel[i]; /* sample：样本。 */
    channel_state_t *state = &s_channels[i];             /* state：状态。 */
    *sample = (pillow_pressure_sample_t){ .logical_channel = i,
      .mux_channel = s_config.pressure_channel[i],
      .error = PRESSURE_NOT_READY,
      .io_error = ESP_ERR_INVALID_STATE,
      .sequence = ++state->sequence,
      .zero_offset_pa = state->zero_pa,
      .zero_calibrated = state->zero_calibrated };
    esp_err_t err = mux_status; /* err：错误码。 */
    if (mux_status == ESP_OK)
    {
      read_request_t request = { i, sample }; /* request：请求。 */
      err = drv_tca9548a_execute(s_config.pressure_channel[i], read_one, &request);
    }
    sample->io_error = err;
    if (err == ESP_OK)
    {
      sample->error = PRESSURE_OK;
      if (sample->raw_u24 == 0x7fffffU || sample->raw_u24 == 0x800000U)
      {
        sample->error = PRESSURE_SATURATED;
      }
      if (sample->error == PRESSURE_OK)
      {
        update_zero(i, sample->unfiltered_pa);
      }
      int32_t corrected = sample->unfiltered_pa - state->zero_pa; /* corrected：corrected。 */
      sample->zero_offset_pa = state->zero_pa;
      sample->zero_calibrated = state->zero_calibrated;
      if (sample->error == PRESSURE_OK &&
        (corrected < s_config.pressure_min_pa - CONFIG_PILLOW_GZP_RANGE_MARGIN_PA ||
          corrected > s_config.pressure_max_pa + CONFIG_PILLOW_GZP_RANGE_MARGIN_PA))
      {
        sample->error = PRESSURE_RANGE_ERROR;
      }
      if (sample->error == PRESSURE_OK)
      {
        if (sample->raw_u24 == state->last_raw)
        {
          ++state->same_count;
        }
        else
        {
          state->same_count = 0;
        }
        state->last_raw = sample->raw_u24;
        sample->unchanged_warning = state->same_count >= CONFIG_PILLOW_GZP_UNCHANGED_SAMPLES;
        sample->pressure_pa = filter(state, corrected);
        sample->valid = true;
        out->valid_mask |= 1U << i;
      }
    }
    else
    {
      if (err != ESP_ERR_NOT_FINISHED)
      {
        state->configured = false;
        if (sample->error == PRESSURE_NOT_READY)
        {
          sample->error = PRESSURE_IO_ERROR;
        }
      }
    }
    if (!sample->valid)
    {
      reset_filter(state);
      if (err != ESP_ERR_NOT_FINISHED)
      {
        fail_zero(i);
      }
      if (first == ESP_OK)
      {
        first = err == ESP_OK ? ESP_ERR_INVALID_RESPONSE : err;
      }
    }
  }
  out->published_us = esp_timer_get_time();
  return first;
}

/**
 * @brief 检查环境确认、通道掩码和样本数，启动所选通道的异步零点累计校准。
 * @param[in] mask 位掩码。
 * @param[in] samples samples。
 * @param[in] ambient_confirmed ambient 确认标志。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_pressure_zero_request(uint8_t mask, uint16_t samples, bool ambient_confirmed)
{
  if (!s_initialized)
  {
    return ESP_ERR_INVALID_STATE;
  }
  if (!ambient_confirmed || !mask || samples < 8 || samples > 256)
  {
    return ESP_ERR_INVALID_ARG;
  }
  if (s_zero.pending_mask)
  {
    return ESP_ERR_INVALID_STATE;
  }
  s_zero = (pillow_zero_status_t){ .pending_mask = mask };
  for (unsigned i = 0; i < 8; ++i)
  {
    if (mask & (1U << i))
    {
      channel_state_t *state = &s_channels[i]; /* state：状态。 */
      state->zero_target = samples;
      state->zero_count = 0;
      state->zero_sum = 0;
      state->zero_min = INT32_MAX;
      state->zero_max = INT32_MIN;
    }
  }
  return ESP_OK;
}

/**
 * @brief 复制当前零点校准的待处理、完成和失败状态，供上层查询校准进度。
 * @param[out] out 输出。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void drv_pressure_zero_status(pillow_zero_status_t *out)
{
  if (out)
  {
    *out = s_zero;
  }
}
