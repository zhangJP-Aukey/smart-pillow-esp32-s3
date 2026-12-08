idf_component_register(SRCS "pillow_algorithm.c" "algrithm.c" "posture_service.c"
    INCLUDE_DIRS "." REQUIRES esp_common system PRIV_REQUIRES esp_timer freertos)
