idf_component_register(SRCS "task_manager.c" "event_manager.c" "device_state.c"
    "fault_manager.c" "diagnostics.c" "system_bus.c" INCLUDE_DIRS "."
    REQUIRES freertos esp_common
    PRIV_REQUIRES bsp esp_timer esp_hw_support spi_flash esp_psram heap app_update esp_partition)
