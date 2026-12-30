/**
 * @file pressure_target.h
 * @brief 三种通信来源的目标压力请求及 S3 Core1 调压所有者接口。
 * @author zhang
 * @date 2026-12-08
 */
#pragma once
#include "pressure_data.h"
#include "pillow_types.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* 仅初测使用容差，动作截止后不复测。 */
#define PILLOW_TARGET_MIN_PA 100
#define PILLOW_TARGET_MAX_PA 10000
#define PILLOW_TARGET_TOLERANCE_PA 100
#define PILLOW_VENT_TOLERANCE_PA 200 /* 仅放气后两次静态复测使用，单位 Pa。 */
/* 全部调压入口共用选通时刻，等待稳定和启泵均占用本路时间。 */
#define PILLOW_TARGET_TIMEOUT_MS 120000
#define PILLOW_TARGET_DEADLINE_US(selected_us) \
  ((selected_us) + (int64_t)PILLOW_TARGET_TIMEOUT_MS * 1000)

typedef enum
{
  TARGET_UART = 0, /* 上位机 P1。 */
  TARGET_BLE,      /* 蓝牙 V2。 */
  TARGET_MQTT,     /* 云端 V2。 */
  TARGET_SOURCES   /* 来源数量。 */
} target_source_t;

typedef struct
{
  target_source_t source; /* 原通信来源。 */
  uint32_t session;       /* 会话代次，串口为零。 */
  bool stop;              /* 停止请求不携带目标。 */
  uint32_t id;            /* 上位机请求编号或 V2 序号。 */
  uint8_t mask;           /* 选择的八路通道位图。 */
  int32_t target_pa[8];   /* 各通道静态目标，单位Pa。 */
} pressure_target_request_t;

typedef struct
{
  target_source_t source; /* 原通信来源。 */
  uint32_t session;       /* 会话代次，串口为零。 */
  bool stop;              /* 停止请求不携带目标。 */
  uint32_t id;            /* 关联的请求编号。 */
  const char *status;     /* 静态结果文本，与C3 P1协议一致。 */
} pressure_target_result_t;

/**
 * @brief 创建命令和结果队列及结果容量预约，串口提交请求前完成初始化。
 * @return ESP_OK 成功，其他值表示资源不足或重复初始化。
 * @note Core0启动阶段调用，不访问功率硬件。
 */
esp_err_t pressure_target_init(void);
/**
 * @brief 在Core1登记调压所有者并读取泵运行上限，确认泵阀已初始化且可用。
 * @return ESP_OK 可执行，其他值为驱动不可用。
 * @note 必须由初始化泵阀的同一任务调用。
 */
esp_err_t pressure_target_bind_owner(void);
/**
 * @brief 验证请求并预约结果容量，非阻塞投递至Core1，由所有者执行抢占及输出切换。
 * @param[in] request 单路或八路目标请求。
 * @return ESP_OK 已接收，其他值为参数错误、尚未就绪或队列满。
 * @note 三种通信来源共用板级通道范围；共享测压气路允许 G1～G8，不操作泵阀。
 */
esp_err_t boot_fill_set_targets(const pressure_target_request_t *request);
/**
 * @brief 非阻塞取出目标状态，取到终态时归还该请求预约的结果容量。
 * @param[out] result 请求编号与状态文本。
 * @return true收到结果，false无结果。
 * @note 此兼容入口仅取串口结果，RUNNING不是终态。
 */
bool boot_fill_take_result(pressure_target_result_t *result);
/**
 * @brief 只取出指定通信来源的结果，终态释放该来源的预约。
 * @param[in] source 请求来源。
 * @param[out] result 请求标识、会话和状态。
 * @return 是否取到结果。
 * @note 每个来源仅由各自的发送任务消费。
 */
bool target_take_result(target_source_t source, pressure_target_result_t *result);
/**
 * @brief 由唯一所有者处理抢占、连续充放气，所有命令结束或异常都关闭泵阀。
 * @return true表示目标命令已接管启动充气流程，false表示仍由原启动流程运行。
 * @note 由Core1周期调用，目标命令一旦接管不恢复上电自动充气。
 */
bool pressure_target_poll(void);
/**
 * @brief 读取目标调压状态码，区分未接管、正在调压、完成及故障。
 * @return -2未接管，0调压中，1完成，-1故障。
 * @note 跨核只读查询，通过临界区复制状态。
 */
int pressure_target_sampling_state(void);

/**
 * @brief Terminate active and queued targets using existing OUTPUT_ERROR results.
 * @return None.
 * @note Core1 owner only; boot_fill maintenance branch performs shutdown.
 */
void pressure_target_cancel_for_maintenance(void);

/**
 * @brief 温度联锁期间取消全部目标，禁止旧目标在降温后继续执行。
 * @return 无返回值。
 * @note 仅由执行器所有者调用。
 */
void pressure_target_cancel_for_temperature(void);
