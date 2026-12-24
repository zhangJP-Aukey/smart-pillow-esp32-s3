# 仅在功能宏启用时引入算法组件。
file(STRINGS "${CMAKE_CURRENT_LIST_DIR}/../algorithm/posture_service.h" algorithm_enabled
    REGEX "^ *#define +PILLOW_ENABLE_ALGORITHM *$")
set(algorithm_dependency "")
set(algorithm_include "")
if(algorithm_enabled)
    set(algorithm_dependency algorithm)
else()
    # 关闭算法时仍需读取睡姿头文件中的开关。
    set(algorithm_include "../algorithm")
endif()

idf_component_register(SRCS "framework_tasks.c" "sensor_service.c" "imu_service.c" "valve_service.c"
    "boot_fill.c" "safety_service.c" "storage_service.c"
    "pressure_target.c" "uart_acquisition.c" "adc_service.c" "fault_mapping.c"
    INCLUDE_DIRS "." REQUIRES esp_common system drivers
    PRIV_INCLUDE_DIRS ${algorithm_include}
    PRIV_REQUIRES bsp ${algorithm_dependency} esp_timer freertos)
