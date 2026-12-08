/**
 * @file pressure_mode.h
 * @brief S3目标压力放气模式的唯一编译开关，默认使用抽气放气。
 * @author Pillow 项目维护者
 * @date 2026-12-08
 */
#pragma once
/* 1：ZV+GV02开、GV01和VENT关、泵开；0：ZV+VENT开、GV01/GV02关、泵关。 */
#ifndef PILLOW_ENABLE_ACTIVE_DEFLATE
#define PILLOW_ENABLE_ACTIVE_DEFLATE 1
#endif
#if PILLOW_ENABLE_ACTIVE_DEFLATE != 0 && PILLOW_ENABLE_ACTIVE_DEFLATE != 1
#error "PILLOW_ENABLE_ACTIVE_DEFLATE must be 0 (vent) or 1 (extract)"
#endif
