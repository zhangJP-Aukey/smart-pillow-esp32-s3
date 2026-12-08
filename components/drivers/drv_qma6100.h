/**
 * @file drv_qma6100.h
 * @brief qma6100接口声明。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#pragma once

/* Matrix Airbag Pillow V0.0.4 schematic. Edit physical pins here. */
#define DRV_QMA6100_INT_GPIO 40

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "board_init.h"

typedef enum
{
  QMA6100_POLLING,
  QMA6100_INTERRUPT
} qma6100_mode_t;

typedef struct
{
  int16_t raw[3];                   /* raw：原始值。 */
  float acceleration_g[3];          /* acceleration_g：加速度。 */
  uint8_t new_data_mask;            /* new_data_mask：新值 数据 位掩码。 */
  uint8_t range_g;                  /* range_g：量程。 */
  uint8_t bw_register, pm_register; /* bw_register：bw 注册；pm_register：pm 注册。 */
  uint32_t sequence, odr_millihz;   /* sequence：序号；odr_millihz：odr 毫赫兹。 */
  int64_t acquired_us;              /* acquired_us：采集 微秒。 */
  bool valid;                       /* valid：有效标志。 */
  esp_err_t error;                  /* error：错误。 */
} qma6100_sample_t;

/* Single owner: imu_acquire on Core1. Consumers use the service snapshot.
 * QMA6100P Datasheet Rev E; MCLK fixed at 51.2kHz for documented ODRs. */
/**
 * @brief 加载配置并准备输入资源，在总线锁内初始化 QMA6100，按需启用中断并记录就绪时间。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_qma6100_init(void);
/**
 * @brief 检查输出指针并加载板级配置，在总线锁保护下读取 QMA6100 芯片 ID。
 * @param[in,out] id 标识。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_qma6100_read_chip_id(uint8_t *id);
/**
 * @brief 检查驱动就绪和稳定等待时间，采集三轴样本并填入配置、时间戳、有效性及错误码。
 * @param[out] out 输出。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_qma6100_read(qma6100_sample_t *out);
/**
 * @brief 校验新量程，更新量程状态并重新初始化 QMA6100，使配置写入传感器。
 * @param[in] range_g 量程。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_qma6100_set_range(uint8_t range_g);
/**
 * @brief 校验轮询或中断模式，关闭旧中断并清除待处理信号，然后按新模式重新初始化。
 * @param[in] mode 模式。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_qma6100_set_mode(qma6100_mode_t mode);
/* mHz supports 12500 (12.5Hz), 25000, 50000, 100000 .. 1600000. */
/**
 * @brief 校验毫赫兹采样率是否具有寄存器编码，更新 ODR 并重新初始化传感器。
 * @param[in] millihz 毫赫兹。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_qma6100_set_odr_millihz(uint32_t millihz);
/**
 * @brief 检查整数赫兹范围，将采样率转换为毫赫兹后调用 ODR 配置入口。
 * @param[in] hz 赫兹。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_qma6100_set_odr_hz(uint32_t hz);
/* Wait for a DRDY edge or polling interval. Call only from acquisition owner. */
/**
 * @brief 中断模式下等待数据就绪信号，其他状态按板级轮询周期延时。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void drv_qma6100_wait(void);

typedef struct
{
  uint8_t address;    /* address：地址。 */
  int interrupt_pin;  /* interrupt_pin：中断 引脚。 */
  uint8_t range_g;    /* range_g：量程。 */
  bool use_interrupt; /* use_interrupt：use 中断。 */
  bool int1_open_drain, int1_active_low,
    falling_edge; /* int1_open_drain：int1 open drain；int1_active_low：int1 活动标志
                     低侧；falling_edge：falling 边沿。 */
  uint32_t poll_ms, stale_ms,
    odr_millihz; /* poll_ms：轮询 毫秒；stale_ms：过期标志 毫秒；odr_millihz：odr 毫赫兹。 */
  board_validation_t validation; /* validation：校验。 */
} drv_qma6100_config_t;

/**
 * @brief 返回 QMA6100 地址、量程、ODR、中断电气属性及轮询和超龄参数。
 * @param[out] out 输出。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t drv_qma6100_get_config(drv_qma6100_config_t *out);
