/**
 * @file sensor_service.h
 * @brief 传感器 服务接口声明。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#pragma once
#include "pillow_types.h"
#include "pressure_data.h"
/**
 * @brief 创建压力服务互斥锁，初始化压力驱动并记录就绪、错误及下次重试时刻。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t sensor_service_init(void);
/**
 * @brief 将驱动压力帧转换为业务快照，映射逐路压力、时间戳和质量，报告是否八路全部有效。
 * @param[in,out] snapshot 快照。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t sensor_service_read(pillow_sensor_snapshot_t *snapshot);
/**
 * @brief 保留六轴 IMU 兼容读取入口；当前为未实现的占位接口，返回
 * ESP_ERR_NOT_SUPPORTED，不操作硬件。
 * @param[in,out] ax ax。
 * @param[in,out] ay ay。
 * @param[in,out] az az。
 * @param[in,out] gx gx。
 * @param[in,out] gy gy。
 * @param[in,out] gz gz。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t sensor_service_read_imu(float *ax, float *ay, float *az, float *gx, float *gy, float *gz);
/* QMA6100P is acceleration-only; units are g, chip axes, no mounting rotation. */
/**
 * @brief 读取 IMU 服务的有效样本，将三轴加速度以 g 为单位复制到输出参数。
 * @param[in,out] ax ax。
 * @param[in,out] ay ay。
 * @param[in,out] az az。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t sensor_service_read_acceleration(float *ax, float *ay, float *az);
/* Called only by the Core1 pressure acquisition task; consumers only copy snapshots. */
/**
 * @brief 非阻塞取得采集锁，按期限重试驱动初始化，读取八路压力并发布缓存和设备状态。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void sensor_service_poll(void);
/**
 * @brief 在互斥保护下复制最新压力帧，重新检查逐路采样龄期并清除过期通道有效位。
 * @param[out] out 输出。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t sensor_service_get_pressure_frame(pillow_pressure_frame_t *out);
/* Manual volatile zero calibration; caller must confirm all selected ports are at ambient.
 * It never operates valves, persists offsets, or silently calibrates at startup. */
/**
 * @brief 在压力服务锁内检查启动充气阶段，允许时向驱动提交指定通道的零点校准请求。
 * @param[in] mask 位掩码。
 * @param[in] samples samples。
 * @param[in] ambient_confirmed ambient 确认标志。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t sensor_service_zero_calibrate(uint8_t mask, uint16_t samples, bool ambient_confirmed);
/**
 * @brief 在压力服务互斥保护下复制零点校准进度，超时或输出指针无效时返回错误。
 * @param[out] out 输出。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t sensor_service_zero_status(pillow_zero_status_t *out);
