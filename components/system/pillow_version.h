/**
 * @file pillow_version.h
 * @brief 公共固件版本定义，供应用上报及构建系统共用。
 * @author zhang
 * @date 2026-12-14
 */
#pragma once

/* 设备型号，当前产品固定为 P1。 */
#define PILLOW_DEVICE_MODEL "P1"
/* 硬件主版本号，当前由项目指定，尚待实板对应确认。 */
#define PILLOW_HW_VERSION_MAJOR 1
/* 硬件次版本号；硬件版本仅使用主、次两段。 */
#define PILLOW_HW_VERSION_MINOR 0
/* 当前硬件版本字符串。 */
#define PILLOW_HW_VERSION_STRING \
  "V" PILLOW_VERSION_STRINGIFY(PILLOW_HW_VERSION_MAJOR) "." PILLOW_VERSION_STRINGIFY( \
    PILLOW_HW_VERSION_MINOR)

/* 主版本号：不兼容的功能或接口变更。 */
#define PILLOW_FW_VERSION_MAJOR 1
/* 次版本号：兼容的功能新增。 */
#define PILLOW_FW_VERSION_MINOR 0
/* 修订版本号：兼容的问题修复。 */
#define PILLOW_FW_VERSION_PATCH 1

/* 将宏展开后的数字转换为字符串。 */
#define PILLOW_VERSION_STRINGIFY_IMPL(value) #value
#define PILLOW_VERSION_STRINGIFY(value) PILLOW_VERSION_STRINGIFY_IMPL(value)

/* 完整固件版本字符串，格式为 V主版本.次版本.修订版本。 */
#define PILLOW_FW_VERSION_STRING \
  "V" PILLOW_VERSION_STRINGIFY(PILLOW_FW_VERSION_MAJOR) "." PILLOW_VERSION_STRINGIFY( \
    PILLOW_FW_VERSION_MINOR) "." PILLOW_VERSION_STRINGIFY(PILLOW_FW_VERSION_PATCH)
