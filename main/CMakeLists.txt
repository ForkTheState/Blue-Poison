idf_component_register(SRCS "main.c"
                    INCLUDE_DIRS "."
                    REQUIRES bt nvs_flash esp_driver_gpio bootloader_support esp_wifi esp_netif esp_event esp_http_server app_update esp_app_format)
