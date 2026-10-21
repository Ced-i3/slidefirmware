idf_component_register(
    SRCS "main.c" "slide_network.c" "slide_gps.c" "slide_alerts.c"
    EMBED_TXTFILES "web/index.html"
    PRIV_REQUIRES
        bootloader_support
        esp_adc
        esp_driver_gpio
        esp_driver_i2c
        esp_driver_rmt
        esp_driver_sdspi
        esp_driver_spi
        esp_driver_uart
        esp_event
        esp_http_server
        esp_netif
        esp_rom
        esp_timer
        esp_wifi
        fatfs
        freertos
        log
        nvs_flash
        sdmmc
)
