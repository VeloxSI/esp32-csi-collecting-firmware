#include "collector_net.h"

#include <errno.h>
#include <netinet/in.h>
#include <stdint.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

#include "esp_err.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"

#ifndef CSI_COLLECTOR_AP_SSID
#define CSI_COLLECTOR_AP_SSID "CSI-Collector"
#endif
#ifndef CSI_COLLECTOR_AP_PASSWORD
#define CSI_COLLECTOR_AP_PASSWORD "csi-collector"
#endif

#define REQUEST_SIZE 16
#define CONTROL_REQUEST_SIZE 96
#define CLOCK_REPLY_SIZE 36
#define STATUS_REPLY_SIZE 256

static const char *TAG = "collector_net";
static uint64_t s_boot_id;
static collector_status_reader_t s_read_status;
static collector_controller_t s_control;

static uint64_t read_be64(const uint8_t *p)
{
    uint64_t value = 0;
    for (unsigned i = 0; i < 8; ++i) value = (value << 8) | p[i];
    return value;
}

static uint32_t read_be32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | p[3];
}

static void write_be16(uint8_t *p, uint16_t value)
{
    p[0] = (uint8_t)(value >> 8);
    p[1] = (uint8_t)value;
}

static void write_be32(uint8_t *p, uint32_t value)
{
    p[0] = (uint8_t)(value >> 24);
    p[1] = (uint8_t)(value >> 16);
    p[2] = (uint8_t)(value >> 8);
    p[3] = (uint8_t)value;
}

static void write_be64(uint8_t *p, uint64_t value)
{
    for (int i = 7; i >= 0; --i) {
        p[i] = (uint8_t)value;
        value >>= 8;
    }
}

static void encode_status(uint8_t *reply)
{
    collector_status_t status = {0};
    s_read_status(&status);
    reply[36] = status.receiver_count;
    reply[37] = (status.mock_storage ? 1U : 0U) |
                (status.storage_ready ? 2U : 0U) |
                (status.files_busy ? 4U : 0U) |
                (status.file_manager_supported ? 8U : 0U);
    write_be16(reply + 38, status.writer_queue_depth);
    write_be32(reply + 40, 5000U); /* Reader rate window in milliseconds. */
    for (unsigned i = 0; i < COLLECTOR_NET_RX_SLOTS; ++i) {
        const collector_rx_status_t *rx = &status.rx[i];
        uint8_t *slot = reply + 44 + i * 40;
        slot[0] = rx->id;
        slot[1] = rx->link_valid ? 1U : 0U;
        write_be32(slot + 4, rx->data_rate_tenths);
        write_be32(slot + 8, rx->poll_rate_tenths);
        write_be32(slot + 12, rx->records_written);
        write_be32(slot + 16, rx->records_synced);
        write_be32(slot + 20, rx->receiver_drops);
        write_be32(slot + 24, rx->collector_drops);
        write_be32(slot + 28, rx->invalid_frames);
        write_be32(slot + 32, rx->write_errors);
        write_be32(slot + 36, rx->last_valid_age_ms);
    }
    reply[164] = status.session.state;
    reply[165] = status.session.result;
    write_be16(reply + 166, status.writer_queue_capacity);
    write_be32(reply + 168, status.session.generation);
    write_be32(reply + 172, status.session.command_id);
    write_be64(reply + 176, status.session.started_us);
    write_be64(reply + 184, status.session.stopped_us);
    memcpy(reply + 192, status.session.name, COLLECTOR_SESSION_NAME_SIZE);
}

static void server_task(void *arg)
{
    (void)arg;
    for (;;) {
        int fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        if (fd < 0) {
            ESP_LOGE(TAG, "socket failed: %d", errno);
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }
        struct sockaddr_in local = {
            .sin_family = AF_INET,
            .sin_port = htons(COLLECTOR_NET_PORT),
            .sin_addr.s_addr = htonl(INADDR_ANY),
        };
        if (bind(fd, (struct sockaddr *)&local, sizeof(local)) < 0) {
            ESP_LOGE(TAG, "bind failed: %d", errno);
            close(fd);
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }
        ESP_LOGI(TAG, "Clock and status service listening on UDP %d",
                 COLLECTOR_NET_PORT);
        for (;;) {
            /* One extra byte makes oversized datagrams fail the length check. */
            uint8_t request[CONTROL_REQUEST_SIZE + 1];
            struct sockaddr_in peer;
            socklen_t peer_len = sizeof(peer);
            ssize_t length = recvfrom(fd, request, sizeof(request), 0,
                                      (struct sockaddr *)&peer, &peer_len);
            uint64_t received_us = (uint64_t)esp_timer_get_time();
            if (length < 0) {
                ESP_LOGE(TAG, "recvfrom failed: %d", errno);
                break;
            }
            if (length < REQUEST_SIZE || memcmp(request, "ECLK", 4) != 0 ||
                request[4] != 1 || request[6] != 0 || request[7] != 0 ||
                request[5] < 1 || request[5] > COLLECTOR_CONTROL_STOP) {
                continue;
            }
            bool control_request = request[5] >= COLLECTOR_CONTROL_START;
            if (length != (control_request ? CONTROL_REQUEST_SIZE : REQUEST_SIZE)) continue;
            collector_control_result_t result = COLLECTOR_OK;
            if (control_request) {
                collector_control_t control = {
                    .action = request[5],
                    .command_id = read_be32(request + 24),
                    .generation = read_be32(request + 28),
                };
                memcpy(control.name, request + 32, sizeof(control.name));
                result = read_be64(request + 16) != s_boot_id
                    ? COLLECTOR_WRONG_BOOT : s_control(&control);
            }
            uint8_t reply[STATUS_REPLY_SIZE] = {0};
            memcpy(reply, "ECLK", 4);
            reply[4] = 1;
            reply[5] = request[5] | 0x80;
            write_be32(reply + 8, read_be32(request + 8));
            write_be64(reply + 12, s_boot_id);
            write_be64(reply + 20, received_us);
            if (request[5] >= 3) {
                encode_status(reply);
                if (control_request) {
                    reply[165] = result;
                    write_be32(reply + 172, read_be32(request + 24));
                }
            }
            write_be64(reply + 28, (uint64_t)esp_timer_get_time());
            size_t reply_length = request[5] >= 3 ? STATUS_REPLY_SIZE : CLOCK_REPLY_SIZE;
            if (sendto(fd, reply, reply_length, 0,
                       (struct sockaddr *)&peer, peer_len) < 0) {
                ESP_LOGW(TAG, "sendto failed: %d", errno);
            }
        }
        close(fd);
        vTaskDelay(pdMS_TO_TICKS(250));
    }
}

void collector_net_start(collector_status_reader_t read_status, collector_controller_t control)
{
    s_read_status = read_status;
    s_control = control;
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_t *ap = esp_netif_create_default_wifi_ap();
    ESP_ERROR_CHECK(ap != NULL ? ESP_OK : ESP_ERR_NO_MEM);

    const size_t ssid_length = strlen(CSI_COLLECTOR_AP_SSID);
    const size_t password_length = strlen(CSI_COLLECTOR_AP_PASSWORD);
    ESP_ERROR_CHECK(ssid_length > 0 && ssid_length <= 32 &&
                    (password_length == 0 ||
                     (password_length >= 8 && password_length <= 63))
                        ? ESP_OK : ESP_ERR_INVALID_ARG);

    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    wifi_config_t config = {0};
    memcpy(config.ap.ssid, CSI_COLLECTOR_AP_SSID, ssid_length);
    config.ap.ssid_len = ssid_length;
    memcpy(config.ap.password, CSI_COLLECTOR_AP_PASSWORD, password_length);
    config.ap.channel = 1; /* Match the existing transmitter and CSI receivers. */
    config.ap.max_connection = 1;
    config.ap.authmode = password_length == 0 ? WIFI_AUTH_OPEN : WIFI_AUTH_WPA2_PSK;
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &config));
    ESP_ERROR_CHECK(esp_wifi_start());
    s_boot_id = ((uint64_t)esp_random() << 32) | esp_random();
    if (s_boot_id == 0U) {
        s_boot_id = 1U;
    }

    esp_netif_ip_info_t ip;
    ESP_ERROR_CHECK(esp_netif_get_ip_info(ap, &ip));
    ESP_LOGI(TAG, "Phone AP '%s' on channel 1 at " IPSTR,
             CSI_COLLECTOR_AP_SSID, IP2STR(&ip.ip));
    BaseType_t created = xTaskCreate(server_task, "collector_net", 4096,
                                     NULL, 3, NULL);
    ESP_ERROR_CHECK(created == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
}

uint64_t collector_net_boot_id(void)
{
    return s_boot_id;
}
