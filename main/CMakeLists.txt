idf_component_register(SRCS "camera.c" "stream.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES esp_timer esp_psram esp_wifi esp_netif esp_event lwip
                  esp_driver_usb_serial_jtag esp_hal_usb)
