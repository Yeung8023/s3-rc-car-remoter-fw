idf_component_register(
    SRCS "nrf24_tx.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_spi esp_driver_gpio esp_timer freertos log esp_common
)
