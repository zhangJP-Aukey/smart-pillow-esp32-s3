/**
 * @file drv_hps_sensor.c
 * @brief hps 传感器实现。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#include "hps_sensor.h"

#include <stdlib.h>
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#define HPS_REG_DATA 0x06
#define HPS_REG_CONTROL 0x30
#define HPS_REG_OUTPUT 0xA5
#define HPS_REG_PRESSURE_OSR 0xA6
#define HPS_REG_TEMP_OSR 0xA7
#define HPS_START_COMBINED 0x0A
#define HPS_BUSY 0x08
#define HPS_OSR_1024 0x02
#define HPS_I2C_TIMEOUT_MS 50
#define HPS_CONVERSION_US 100000

/* P(Pa) = A(Pa) * signed_Pdata / 8388608 + B(Pa). */
static const struct
{
  int32_t a_pa;   /* a_pa：临时值 帕。 */
  int32_t b_pa;   /* b_pa：字节 帕。 */
  int32_t min_pa; /* min_pa：最小 帕。 */
  int32_t max_pa; /* max_pa：最大 帕。 */
} s_models[HPS_SENSOR_MODEL_COUNT] = {
  [HPS_SENSOR_010GSF] = { 25000, -12500, -10000, 10000 },
  [HPS_SENSOR_040GSF] = { 100000, -50000, -40000, 40000 },
  [HPS_SENSOR_100GSF] = { 250000, -125000, -100000, 100000 },
  [HPS_SENSOR_200GSF] = { 500000, -250000, -200000, 200000 },
  [HPS_SENSOR_100GSU] = { 125000, -12500, 0, 100000 },
  [HPS_SENSOR_200GSU] = { 250000, -25000, 0, 200000 },
}; /* s_models：models。 */

struct hps_sensor
{
  i2c_master_dev_handle_t device; /* device：设备。 */
  SemaphoreHandle_t mutex;        /* mutex：互斥锁。 */
  hps_sensor_model_t model;       /* model：模型。 */
  bool conversion_pending;        /* conversion_pending：转换 待处理。 */
  int64_t conversion_deadline_us; /* conversion_deadline_us：转换 截止时间 微秒。 */
};

/**
 * @brief 通过 I2C 从指定 HPS 寄存器开始连续读取数据，使用驱动设定的传输超时。
 * @param[in] sensor 传感器。
 * @param[in] reg 寄存器。
 * @param[in,out] data 数据。
 * @param[in] size 大小。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t read_registers(hps_sensor_handle_t sensor, uint8_t reg, uint8_t *data, size_t size)
{
  /* Repeated START between register address and data, final byte NACK. */
  return i2c_master_transmit_receive(sensor->device, &reg, 1, data, size, HPS_I2C_TIMEOUT_MS);
}

/**
 * @brief 将 HPS 寄存器地址和新值组成一次 I2C 写事务，更新指定寄存器。
 * @param[in] sensor 传感器。
 * @param[in] reg 寄存器。
 * @param[in] value 数值。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t write_register(hps_sensor_handle_t sensor, uint8_t reg, uint8_t value)
{
  const uint8_t data[] = { reg, value }; /* data：数据。 */
  return i2c_master_transmit(sensor->device, data, sizeof(data), HPS_I2C_TIMEOUT_MS);
}

/**
 * @brief 读取 HPS 寄存器旧值，仅替换掩码选中的位并写回。
 * @param[in] sensor 传感器。
 * @param[in] reg 寄存器。
 * @param[in] mask 位掩码。
 * @param[in] value 数值。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t update_register(
  hps_sensor_handle_t sensor, uint8_t reg, uint8_t mask, uint8_t value)
{
  uint8_t previous;                                          /* previous：上次。 */
  esp_err_t err = read_registers(sensor, reg, &previous, 1); /* err：错误码。 */
  if (err != ESP_OK)
  {
    return err;
  }
  return write_register(sensor, reg, (previous & (uint8_t)~mask) | (value & mask));
}

/**
 * @brief 分配 HPS 实例和互斥锁，挂载 I2C 设备并配置压力、温度过采样及输出模式。
 * @param[in] bus 总线。
 * @param[in] model 模型。
 * @param[in,out] out_sensor 输出 传感器。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t hps_sensor_create(
  i2c_master_bus_handle_t bus, hps_sensor_model_t model, hps_sensor_handle_t *out_sensor)
{
  if (!out_sensor)
  {
    return ESP_ERR_INVALID_ARG;
  }
  *out_sensor = NULL;
  if (!bus || (unsigned)model >= HPS_SENSOR_MODEL_COUNT)
  {
    return ESP_ERR_INVALID_ARG;
  }

  hps_sensor_handle_t sensor = calloc(1, sizeof(*sensor)); /* sensor：传感器。 */
  if (!sensor)
  {
    return ESP_ERR_NO_MEM;
  }
  sensor->model = model;
  sensor->mutex = xSemaphoreCreateMutex();
  if (!sensor->mutex)
  {
    free(sensor);
    return ESP_ERR_NO_MEM;
  }
  const i2c_device_config_t config = {
    .dev_addr_length = I2C_ADDR_BIT_LEN_7,
    .device_address = HPS_SENSOR_I2C_ADDRESS,
    .scl_speed_hz = 100000,
  }; /* config：配置。 */
  esp_err_t err = i2c_master_bus_add_device(bus, &config, &sensor->device); /* err：错误码。 */
  if (err != ESP_OK)
  {
    goto fail;
  }
  /* Never overwrite reserved bits of A6/A7; clear raw_data_on (A5 bit 1). */
  err = update_register(sensor, HPS_REG_PRESSURE_OSR, 0x07, HPS_OSR_1024);
  if (err != ESP_OK)
  {
    goto fail;
  }
  err = update_register(sensor, HPS_REG_TEMP_OSR, 0x07, HPS_OSR_1024);
  if (err != ESP_OK)
  {
    goto fail;
  }
  err = update_register(sensor, HPS_REG_OUTPUT, 0x02, 0);
  if (err != ESP_OK)
  {
    goto fail;
  }
  *out_sensor = sensor;
  return ESP_OK;

fail:
  if (sensor->device)
  {
    i2c_master_bus_rm_device(sensor->device);
  }
  vSemaphoreDelete(sensor->mutex);
  free(sensor);
  return err;
}

/**
 * @brief 移除 HPS 的 I2C 设备，删除互斥锁并释放传感器实例。
 * @param[in] sensor 传感器。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t hps_sensor_delete(hps_sensor_handle_t sensor)
{
  if (!sensor)
  {
    return ESP_ERR_INVALID_ARG;
  }
  esp_err_t err = i2c_master_bus_rm_device(sensor->device); /* err：错误码。 */
  if (err != ESP_OK)
  {
    return err;
  }
  vSemaphoreDelete(sensor->mutex);
  free(sensor);
  return ESP_OK;
}

/* Caller holds the handle mutex and has selected the physical sensor route. */
/**
 * @brief 发送 HPS 压力和温度联合转换命令，记录转换期限和待取样状态。
 * @param[in] sensor 传感器。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t start_conversion_locked(hps_sensor_handle_t sensor)
{
  /* Invalidate old data, including a result abandoned after a mux failure. */
  sensor->conversion_pending = false;
  esp_err_t err = write_register(sensor, HPS_REG_CONTROL, HPS_START_COMBINED); /* err：错误码。 */
  if (err == ESP_OK)
  {
    sensor->conversion_deadline_us = esp_timer_get_time() + HPS_CONVERSION_US;
    sensor->conversion_pending = true;
  }
  return err;
}

/**
 * @brief 轮询 HPS 转换完成状态，读取并解码压力和温度，换算工程量并标记量程有效性。
 * @param[in] sensor 传感器。
 * @param[in,out] sample 样本。
 * @param[in] allow_late_collection allow late collection。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static esp_err_t read_result_locked(
  hps_sensor_handle_t sensor, hps_sensor_sample_t *sample, bool allow_late_collection)
{
  if (!sensor->conversion_pending)
  {
    return ESP_ERR_INVALID_STATE;
  }
  /* Consume pending state on every exit; retries must start a new conversion. */
  sensor->conversion_pending = false;
  esp_err_t err; /* err：错误码。 */
  for (;;)
  {
    uint8_t status; /* status：状态。 */
    err = read_registers(sensor, HPS_REG_CONTROL, &status, 1);
    if (err != ESP_OK)
    {
      return err;
    }
    /* A later channel may already be ready after an earlier channel spent
     * its timeout. Do not discard that ready result due to collection delay. */
    if (esp_timer_get_time() >= sensor->conversion_deadline_us &&
      (!allow_late_collection || (status & HPS_BUSY)))
    {
      return ESP_ERR_TIMEOUT;
    }
    if (!(status & HPS_BUSY))
    {
      break;
    }
    vTaskDelay(pdMS_TO_TICKS(10) + 1);
  }

  uint8_t data[5]; /* data：数据。 */
  err = read_registers(sensor, HPS_REG_DATA, data, sizeof(data));
  if (err == ESP_OK)
  {
    int32_t raw_pressure = ((uint32_t)data[0] << 16) | ((uint32_t)data[1] << 8) |
      data[2]; /* raw_pressure：原始值 压力。 */
    if (raw_pressure & 0x800000)
    {
      raw_pressure -= 0x1000000;
    }
    int32_t raw_temp = ((uint32_t)data[3] << 8) | data[4]; /* raw_temp：原始值 温度。 */
    if (raw_temp & 0x8000)
    {
      raw_temp -= 0x10000;
    }
    /* Use 64-bit intermediate arithmetic and round to the nearest Pa. */
    int64_t numerator =
      (int64_t)s_models[sensor->model].a_pa * raw_pressure; /* numerator：分子。 */
    numerator += numerator >= 0 ? 4194304 : -4194304;
    int32_t pressure = numerator / 8388608 + s_models[sensor->model].b_pa; /* pressure：压力。 */
    *sample = (hps_sensor_sample_t){
      .pressure_pa = pressure,
      .temperature_millic = raw_temp * 1000 / 256,
      /* Split reads may be delayed by another channel's timeout. Use
       * the trigger time conservatively so old data is not made fresh
       * merely by collecting it later. Keep legacy timestamp behavior. */
      .timestamp_us = allow_late_collection ? sensor->conversion_deadline_us - HPS_CONVERSION_US :
                                              esp_timer_get_time(),
      .pressure_in_range =
        pressure >= s_models[sensor->model].min_pa && pressure <= s_models[sensor->model].max_pa,
    };
  }
  return err;
}

/**
 * @brief 获取实例互斥锁后启动一次 HPS 联合转换，记录供后续读取使用的转换状态。
 * @param[in] sensor 传感器。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t hps_sensor_start_conversion(hps_sensor_handle_t sensor)
{
  if (!sensor)
  {
    return ESP_ERR_INVALID_ARG;
  }
  if (xSemaphoreTake(sensor->mutex, pdMS_TO_TICKS(200) + 1) != pdTRUE)
  {
    return ESP_ERR_TIMEOUT;
  }
  esp_err_t err = start_conversion_locked(sensor); /* err：错误码。 */
  xSemaphoreGive(sensor->mutex);
  return err;
}

/**
 * @brief 在互斥保护下收取已启动的 HPS 转换结果，允许转换完成后的延迟取样。
 * @param[in] sensor 传感器。
 * @param[in,out] sample 样本。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t hps_sensor_read_result(hps_sensor_handle_t sensor, hps_sensor_sample_t *sample)
{
  if (!sensor || !sample)
  {
    return ESP_ERR_INVALID_ARG;
  }
  if (xSemaphoreTake(sensor->mutex, pdMS_TO_TICKS(200) + 1) != pdTRUE)
  {
    return ESP_ERR_TIMEOUT;
  }
  esp_err_t err = read_result_locked(sensor, sample, true); /* err：错误码。 */
  xSemaphoreGive(sensor->mutex);
  return err;
}

/**
 * @brief 在同一次互斥操作中启动并等待 HPS 联合转换，返回压力与温度样本。
 * @param[in] sensor 传感器。
 * @param[in,out] sample 样本。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t hps_sensor_read(hps_sensor_handle_t sensor, hps_sensor_sample_t *sample)
{
  if (!sensor || !sample)
  {
    return ESP_ERR_INVALID_ARG;
  }
  if (xSemaphoreTake(sensor->mutex, pdMS_TO_TICKS(200) + 1) != pdTRUE)
  {
    return ESP_ERR_TIMEOUT;
  }
  /* Legacy mode keeps start/wait/read together under one mutex. */
  esp_err_t err = start_conversion_locked(sensor); /* err：错误码。 */
  if (err == ESP_OK)
  {
    err = read_result_locked(sensor, sample, false);
  }
  xSemaphoreGive(sensor->mutex);
  return err;
}
