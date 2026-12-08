/**
 * @file valve_service.h
 * @brief 阀 服务接口声明。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#define PILLOW_VALVE_COUNT 12
/* Old direction/expander indices have no validated S3 mapping. */
/**
 * @brief 保留服务层阀控制初始化入口；当前为未实现的占位接口，返回
 * ESP_ERR_NOT_SUPPORTED，不操作硬件。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t valve_service_init(void);
/**
 * @brief 校验阀编号；当前服务层阀后端未实现，对合法编号返回不支持。
 * @param[in] valve 阀。
 * @param[in] energized energized。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t valve_service_set(uint8_t valve, bool energized);
/**
 * @brief 保留服务层充放气方向切换入口；当前为未实现的占位接口，返回
 * ESP_ERR_NOT_SUPPORTED，不操作硬件。
 * @param[in] inflate 充气。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t valve_service_set_flow_direction(bool inflate);
/**
 * @brief 校验阀位图是否超出通道范围；当前位图输出后端未实现，返回不支持。
 * @param[in] mask 位掩码。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t valve_service_set_bitmap(uint16_t mask);
/**
 * @brief 保留服务层全部阀关闭入口；当前为未实现的占位接口，返回 ESP_ERR_NOT_SUPPORTED，不操作硬件。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t valve_service_all_off(void);
/**
 * @brief 校验输出指针；当前服务层未提供阀状态读取后端，返回不支持。
 * @param[in,out] mask 位掩码。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t valve_service_get_bitmap(uint16_t *mask);
/**
 * @brief 保留服务层阀输出状态校验入口；当前为未实现的占位接口，返回
 * ESP_ERR_NOT_SUPPORTED，不操作硬件。
 * @param[in] mask 位掩码。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t valve_service_verify_outputs(uint16_t mask);
