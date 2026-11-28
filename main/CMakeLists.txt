idf_component_register(SRCS "main.c"
                        INCLUDE_DIRS "."
                        REQUIRES sx126x bt nvs_flash esp_timer
                                 esp_wifi esp_netif esp_event
                                 esp_https_ota esp_http_client app_update mbedtls)
