idf_component_register(
    SRCS "sleep_algo.c" "posture_service.c"
    INCLUDE_DIRS "."
    REQUIRES esp_common system
    PRIV_REQUIRES esp_timer freertos nvs_flash bsp
)
