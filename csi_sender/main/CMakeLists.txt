idf_component_register(
    SRCS "csi_sender_main.c"
    INCLUDE_DIRS "."
    REQUIRES
        esp_wifi
        esp_now
        esp_timer
        nvs_flash
        freertos
)
