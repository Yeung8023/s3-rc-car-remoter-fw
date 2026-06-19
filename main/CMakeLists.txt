idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES shared drv_nrf24_tx drv_adc_joy drv_ssd1306
             esp_driver_i2c freertos log
)
