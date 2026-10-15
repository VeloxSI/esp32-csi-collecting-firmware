#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "esp_err.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_wifi.h"
#include "esp_wifi_types_generic.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"

#define WIFI_CHANNEL 1
#define WIFI_BANDWIDTH WIFI_BW20
#define WIFI_TX_PHY_MODE WIFI_PHY_MODE_HT20
#define WIFI_TX_RATE WIFI_PHY_RATE_MCS0_LGI

#ifndef DATA_PACKET_RATE_HZ
#define DATA_PACKET_RATE_HZ 100U
#endif

#if DATA_PACKET_RATE_HZ == 0
#error "DATA_PACKET_RATE_HZ must be greater than zero"
#endif

static const char *TAG = "csi_sender";

/* A fixed, locally administered unicast MAC lets every receiver use one filter. */
static const uint8_t CSI_SENDER_MAC[6] = {
    0x1a, 0x00, 0x00, 0x00, 0x00, 0x00
};

static const uint8_t BROADCAST_MAC[ESP_NOW_ETH_ALEN] = {
    0xff, 0xff, 0xff, 0xff, 0xff, 0xff
};

static void init_nvs(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES ||
        ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
}

static void init_wifi(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    wifi_init_config_t config = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&config));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));

    /* esp_wifi_set_mac() must be called while the STA interface is disabled. */
    ESP_ERROR_CHECK(esp_wifi_set_mac(WIFI_IF_STA, CSI_SENDER_MAC));
    ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BANDWIDTH));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK(esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE));
}

static void init_esp_now(void)
{
    ESP_ERROR_CHECK(esp_now_init());

    esp_now_peer_info_t peer = {
        .channel = WIFI_CHANNEL,
        .ifidx = WIFI_IF_STA,
        .encrypt = false,
    };
    memcpy(peer.peer_addr, BROADCAST_MAC, sizeof(BROADCAST_MAC));
    ESP_ERROR_CHECK(esp_now_add_peer(&peer));

    esp_now_rate_config_t rate_config = {
        .phymode = WIFI_TX_PHY_MODE,
        .rate = WIFI_TX_RATE,
        .ersu = false,
        .dcm = false,
    };
    ESP_ERROR_CHECK(
        esp_now_set_peer_rate_config(BROADCAST_MAC, &rate_config)
    );
}

void app_main(void)
{
    init_nvs();
    init_wifi();
    init_esp_now();

    ESP_LOGI(
        TAG,
        "Broadcasting one HT20 MCS0 frame on channel %u at %u Hz",
        (unsigned)WIFI_CHANNEL,
        (unsigned)DATA_PACKET_RATE_HZ
    );

    const TickType_t period = pdMS_TO_TICKS(
        (1000U + DATA_PACKET_RATE_HZ - 1U) / DATA_PACKET_RATE_HZ
    );
    TickType_t next_send_time = xTaskGetTickCount();

    for (uint32_t sequence = 0; ; sequence++) {
        esp_err_t ret = esp_now_send(
            BROADCAST_MAC,
            (const uint8_t *)&sequence,
            sizeof(sequence)
        );
        if (ret != ESP_OK) {
            ESP_LOGW(TAG, "ESP-NOW send failed: %s", esp_err_to_name(ret));
        }

        vTaskDelayUntil(&next_send_time, period > 0 ? period : 1);
    }
}
