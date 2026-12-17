idf_component_register(SRCS "ota_service.c" "ota_report.c" "ota_storage.c" "ble_advertising.c" "ble_gatt.c" "ble_security.c"
    "mqtt_service.c" "command_executor.c" INCLUDE_DIRS "."
    REQUIRES protocol esp_common
    PRIV_REQUIRES bsp drivers system bt nvs_flash esp_hw_support esp_timer lwip esp_wifi
        esp_netif esp_event mqtt mbedtls freertos services app_update esp_http_client)
