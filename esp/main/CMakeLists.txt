idf_component_register(SRCS "anchor.c" "sn_voice_relay.c"
                    INCLUDE_DIRS "."
                    PRIV_REQUIRES sn_esp_core esp_driver_uart esp_driver_gpio esp_wifi
                                  esp_netif esp_event esp_timer)
