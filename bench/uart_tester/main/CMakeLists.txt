idf_component_register(SRCS "uart_tester.c"
                    INCLUDE_DIRS "."
                    PRIV_REQUIRES esp_driver_uart esp_timer esp_rom)
