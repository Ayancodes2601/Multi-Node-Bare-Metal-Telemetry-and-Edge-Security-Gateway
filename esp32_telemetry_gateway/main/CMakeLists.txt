idf_component_register(SRCS "main.c"
                    INCLUDE_DIRS "."
                    REQUIRES esp_driver_uart esp_driver_gpio freertos
                             esp_wifi esp_event esp_netif nvs_flash esp_http_server)