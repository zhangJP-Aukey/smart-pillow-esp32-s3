# Compile the S3 acquisition path only; legacy C3 chip drivers remain reference sources.
idf_component_register(SRCS "drv_i2c.c" "drv_tca9548a.c" "drv_gzp5859_sensor.c" "drv_xs142_sensor.c"
    "drv_adc.c" "drv_qma6100.c" "drv_valve.c" "drv_pump.c" "drv_buzzer.c" "drv_rgb.c" "drv_host_uart.c"
    INCLUDE_DIRS "." REQUIRES esp_common esp_driver_i2c system bsp
    PRIV_REQUIRES esp_driver_ledc esp_driver_rmt esp_timer freertos esp_driver_gpio esp_rom esp_driver_mcpwm esp_adc esp_driver_uart)
