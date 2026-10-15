# The selected firmware is dispatched from main.c; collector helpers are built
# as separate sources in every profile, as in the source project.
file(GLOB app_sources ${CMAKE_CURRENT_LIST_DIR}/*.c)

idf_component_register(
    SRCS ${app_sources}
    INCLUDE_DIRS "." "../include" ".."
    PRIV_REQUIRES
        console
        driver
        fatfs
        sdmmc
        esp_timer
        nvs_flash
        esp_wifi
        esp_netif
        esp_event
        esp_http_server
        esp_system
        lwip
)
