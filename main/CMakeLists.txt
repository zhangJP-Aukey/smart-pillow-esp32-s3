idf_component_register(SRCS "app_main.c" "pump_sweep.c" INCLUDE_DIRS "."
    PRIV_REQUIRES drivers esp_timer bsp system services communication)
