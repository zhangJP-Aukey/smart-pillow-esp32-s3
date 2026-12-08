idf_component_register(SRCS "board_init.c" "board_safe.c"
    INCLUDE_DIRS "."
    PRIV_INCLUDE_DIRS "../drivers"
    REQUIRES esp_common)
