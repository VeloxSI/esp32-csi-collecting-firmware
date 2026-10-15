/* Standalone signal-strength receiver: no CSI extraction or SPI collector. */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "esp_err.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "esp_wifi_types_native.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "nvs_flash.h"

#define WIFI_CHANNEL 1
#define SIGNAL_PRINT_PERIOD_MS 1000U
#define WIFI_MGMT_HEADER_LENGTH 24U
#define WIFI_SOURCE_MAC_OFFSET 10U
#define WIFI_ACTION_FRAME 0xd0U

/* Match the existing wifi_tx_node.c transmitter. */
static const uint8_t SIGNAL_SENDER_MAC[6] = {
    0x1a, 0x00, 0x00, 0x00, 0x00, 0x00
};

typedef struct {
    uint32_t received_packets;
    int8_t rssi;
    int8_t noise_floor;
} signal_sample_t;

static QueueHandle_t s_signal_queue;
/* Only the Wi-Fi callback updates this counter; the queue carries snapshots. */
static uint32_t s_received_packets;

static void wifi_signal_cb(void *buffer, wifi_promiscuous_pkt_type_t type)
{
    if (buffer == NULL || type != WIFI_PKT_MGMT) {
        return;
    }

    const wifi_promiscuous_pkt_t *packet = buffer;
    if (packet->rx_ctrl.rx_state != 0 ||
        packet->rx_ctrl.sig_len < WIFI_MGMT_HEADER_LENGTH) {
        return;
    }

    /* ESP-NOW broadcasts are 802.11 action management frames. Address 2 is
     * their transmitter MAC. Ignore traffic from every other Wi-Fi device. */
    if ((packet->payload[0] & 0xfcU) != WIFI_ACTION_FRAME ||
        memcmp(packet->payload + WIFI_SOURCE_MAC_OFFSET,
               SIGNAL_SENDER_MAC, sizeof(SIGNAL_SENDER_MAC)) != 0) {
        return;
    }

    const signal_sample_t sample = {
        .received_packets = ++s_received_packets,
        .rssi = packet->rx_ctrl.rssi,
        .noise_floor = packet->rx_ctrl.noise_floor,
    };

    /* Keep only the newest reading. Serial printing stays outside the
     * high-priority Wi-Fi callback, and this never waits for the printer. */
    xQueueOverwrite(s_signal_queue, &sample);
}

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
    config.csi_enable = 0;
    ESP_ERROR_CHECK(esp_wifi_init(&config));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW20));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK(esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE));

    const wifi_promiscuous_filter_t filter = {
        .filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT,
    };
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous_filter(&filter));
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous_rx_cb(wifi_signal_cb));
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous(true));
}

void app_main(void)
{
    init_nvs();
    s_signal_queue = xQueueCreate(1, sizeof(signal_sample_t));
    ESP_ERROR_CHECK(s_signal_queue != NULL ? ESP_OK : ESP_ERR_NO_MEM);
    init_wifi();

    printf("Signal-strength RX ready: channel %u, sender "
           "1a:00:00:00:00:00; signal and RX rate every %u ms\n",
           (unsigned)WIFI_CHANNEL, (unsigned)SIGNAL_PRINT_PERIOD_MS);

    TickType_t next_print = xTaskGetTickCount();
    int64_t previous_report_us = esp_timer_get_time();
    uint32_t previous_received_packets = 0;
    for (;;) {
        vTaskDelayUntil(&next_print, pdMS_TO_TICKS(SIGNAL_PRINT_PERIOD_MS));

        signal_sample_t sample;
        const bool has_sample = xQueueReceive(s_signal_queue, &sample, 0) == pdTRUE;
        const int64_t report_us = esp_timer_get_time();
        const int64_t elapsed_us = report_us - previous_report_us;
        uint32_t received_packets = 0;
        if (has_sample) {
            /* Unsigned subtraction also handles the cumulative counter wrapping.
             * Count every matching frame, even when newer readings overwrite
             * the one-entry queue between reports. */
            received_packets = sample.received_packets - previous_received_packets;
            previous_received_packets = sample.received_packets;
        }
        const uint32_t rate_tenths = elapsed_us > 0 ? (uint32_t)(
            ((uint64_t)received_packets * UINT64_C(10000000) +
             (uint64_t)elapsed_us / 2U) / (uint64_t)elapsed_us
        ) : 0U;
        previous_report_us = report_us;

        if (has_sample) {
            printf("RSSI: %d dBm, Noise floor: %d dBm, RX rate: %lu.%lu packets/s\n",
                   (int)sample.rssi, (int)sample.noise_floor,
                   (unsigned long)(rate_tenths / 10U),
                   (unsigned long)(rate_tenths % 10U));
        } else {
            printf("RX rate: 0.0 packets/s; waiting for sender\n");
        }
        fflush(stdout);
    }
}
