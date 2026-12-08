/**
 * @file pillow_services.h
 * @brief 服务集合接口声明。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#pragma once
#include "esp_err.h"
/**
 * @brief 初始化服务并记录可用状态，创建除网络和 BLE 外的框架任务，等待统一启动屏障释放。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t pillow_services_start(void);
/**
 * @brief 调用压力采集服务初始化入口，准备互斥资源并建立驱动就绪状态。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t pillow_sensor_service_init(void);
/**
 * @brief 调用服务层阀初始化入口，返回当前阀服务后端的可用状态。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t pillow_valve_service_init(void);
/**
 * @brief 保留服务层泵控制初始化入口；当前为未实现的占位接口，返回
 * ESP_ERR_NOT_SUPPORTED，不操作硬件。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t pillow_pump_service_init(void);
/**
 * @brief 保留气囊业务服务初始化入口；当前为未实现的占位接口，返回
 * ESP_ERR_NOT_SUPPORTED，不操作硬件。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t pillow_airbag_service_init(void);
/**
 * @brief 调用安全管理初始化入口，锁存当前未就绪状态并向调用方返回初始化结果。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t pillow_safety_service_init(void);
/**
 * @brief 创建存储服务资源，资源初始化成功后仍报告当前持久化后端不支持。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t pillow_storage_service_init(void);
