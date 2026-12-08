/**
 * @file app_service.h
 * @brief 应用 服务接口声明。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#pragma once
#include "pillow_types.h"

/**
 * @brief 保留 APP 命令服务初始化入口；当前为未实现的占位接口，返回
 * ESP_ERR_NOT_SUPPORTED，不操作硬件。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t app_service_init(void);
/**
 * @brief 保留 APP 周期处理入口；当前函数体为空，不接收或分发业务命令。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void app_service_poll(void);
/* Authenticated STOP signals the independent stop path before posting its audit event. */
/**
 * @brief 校验命令来源、序号、动作及期限，经会话路由检查后向控制总线投递命令事件。
 * @param[in] command 命令。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t app_service_submit_command(const pillow_app_command_t *command);
/**
 * @brief 检查手动请求指针；当前手动请求直通接口未实现，返回不支持。
 * @param[in] request 请求。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t app_service_submit_manual_request(const pillow_actuator_request_t *request);
/**
 * @brief 检查命令指针；当前未实现 APP 命令结果回传，返回不支持。
 * @param[in] command 命令。
 * @param[in] result 结果。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t app_service_report_command(const pillow_app_command_t *command, esp_err_t result);
/**
 * @brief 检查执行结果指针；当前未实现 APP 执行器结果回传，返回不支持。
 * @param[in] result 结果。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t app_service_report_actuator(const pillow_actuator_result_t *result);
