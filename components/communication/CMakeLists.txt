idf_component_register(SRCS "ble_service.c" "ble_advertising.c" "ble_gatt.c" "ble_security.c"
    "mqtt_service.c" "wifi_service.c" "ota_service.c" INCLUDE_DIRS "."
    REQUIRES protocol esp_common
    PRIV_REQUIRES system bt nvs_flash esp_hw_support esp_timer lwip esp_wifi
        esp_netif esp_event mqtt mbedtls freertos)
