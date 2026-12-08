idf_component_register(SRCS "framework_tasks.c" "sensor_service.c" "imu_service.c" "valve_service.c"
    "pump_service.c" "airbag_service.c" "boot_fill.c" "safety_service.c" "storage_service.c"
    "actuator_service.c" "app_service.c" "control_service.c" "pressure_target.c" "uart_acquisition.c"
    INCLUDE_DIRS "." REQUIRES esp_common system drivers
    PRIV_REQUIRES bsp algorithm esp_timer freertos)
