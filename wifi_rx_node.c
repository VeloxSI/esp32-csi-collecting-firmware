#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "csi_spi_protocol.h"
#include "driver/gpio.h"
#include "driver/spi_slave.h"
#include "esp_attr.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "esp_wifi_types_generic.h"
#include "esp_wifi_types_native.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "nvs_flash.h"

#define WIFI_CHANNEL 1
#define WIFI_BANDWIDTH WIFI_BW20
#define CSI_QUEUE_LENGTH 32U
#define CSI_SPI_TASK_STACK_SIZE 4096U
#define CSI_SPI_TASK_PRIORITY 5U
#define CSI_STATS_TASK_STACK_SIZE 3072U
#define CSI_STATS_TASK_PRIORITY 2U
#define CSI_STATS_PERIOD_MS 5000U

#define CSI_SPI_HOST SPI2_HOST
#define CSI_SPI_MOSI_PIN GPIO_NUM_23
#define CSI_SPI_MISO_PIN GPIO_NUM_26
#define CSI_SPI_CLOCK_PIN GPIO_NUM_27
#define CSI_SPI_CS_PIN GPIO_NUM_16
#define CLOCK_SYNC_SAMPLES 9U
#define CLOCK_SYNC_MIN_SAMPLES 3U
#define CLOCK_SYNC_MAX_AGE_US UINT64_C(2000000)
#define CLOCK_SYNC_OUTLIER_US INT64_C(1000)
#define CLOCK_DRIFT_INTERVAL_US UINT64_C(5000000)
#define CLOCK_MAX_DRIFT_PPB INT64_C(500000)

static const char *TAG = "csi_spi_receiver";

static const uint8_t CSI_SENDER_MAC[6] = {
    0x1a, 0x00, 0x00, 0x00, 0x00, 0x00
};

static QueueHandle_t s_csi_queue;
static StaticQueue_t s_csi_queue_state;
static uint8_t s_csi_queue_storage[
    CSI_QUEUE_LENGTH * sizeof(csi_spi_frame_t)
];
static uint32_t s_dropped_csi_records;
static uint32_t s_next_record_number;
static uint32_t s_completed_spi_transactions;
static uint32_t s_sent_csi_records;
static uint32_t s_partial_spi_transactions;
static uint32_t s_next_spi_transfer_sequence;
static volatile uint32_t s_last_complete_spi_sequence;
static volatile uint64_t s_last_complete_spi_end_us;
static DMA_ATTR csi_spi_frame_t s_spi_tx_frame;
static DMA_ATTR uint8_t s_spi_rx_buffer[CSI_SPI_FRAME_SIZE_BYTES]
    __attribute__((aligned(4)));

typedef struct {
    int64_t offset_us;
    int64_t samples[CLOCK_SYNC_SAMPLES];
    uint64_t collector_boot_id;
    uint64_t last_sync_rx_us;
    uint64_t drift_anchor_rx_us;
    int64_t drift_anchor_offset_us;
    int32_t drift_ppb;
    uint8_t sample_count;
    uint8_t next_sample;
} rx_clock_model_t;

static portMUX_TYPE s_clock_lock = portMUX_INITIALIZER_UNLOCKED;
static rx_clock_model_t s_clock_model;

static void reset_clock_model(uint64_t boot_id)
{
    portENTER_CRITICAL(&s_clock_lock);
    memset(&s_clock_model, 0, sizeof(s_clock_model));
    s_clock_model.collector_boot_id = boot_id;
    portEXIT_CRITICAL(&s_clock_lock);
}

static int64_t median_offset_locked(void)
{
    int64_t sorted[CLOCK_SYNC_SAMPLES];
    for (unsigned i = 0; i < s_clock_model.sample_count; i++) {
        int64_t value = s_clock_model.samples[i];
        unsigned j = i;
        while (j > 0 && sorted[j - 1U] > value) {
            sorted[j] = sorted[j - 1U];
            j--;
        }
        sorted[j] = value;
    }
    return sorted[s_clock_model.sample_count / 2U];
}

static void add_clock_sample(uint64_t rx_end_us, uint64_t collector_end_us,
                             uint64_t boot_id)
{
    if (rx_end_us == 0U || collector_end_us == 0U ||
        rx_end_us > INT64_MAX || collector_end_us > INT64_MAX) {
        return;
    }

    if (s_clock_model.collector_boot_id != boot_id) {
        reset_clock_model(boot_id);
    }

    const int64_t sample = (int64_t)collector_end_us - (int64_t)rx_end_us;
    portENTER_CRITICAL(&s_clock_lock);
    if (s_clock_model.last_sync_rx_us != 0U &&
        (rx_end_us <= s_clock_model.last_sync_rx_us ||
         rx_end_us - s_clock_model.last_sync_rx_us >
             CLOCK_SYNC_MAX_AGE_US)) {
        /* Reacquire after a long SPI outage instead of rejecting every new
         * offset as an outlier against an expired model. */
        uint64_t saved_boot_id = s_clock_model.collector_boot_id;
        memset(&s_clock_model, 0, sizeof(s_clock_model));
        s_clock_model.collector_boot_id = saved_boot_id;
    }
    if (s_clock_model.sample_count >= CLOCK_SYNC_MIN_SAMPLES &&
        (sample > s_clock_model.offset_us + CLOCK_SYNC_OUTLIER_US ||
         sample < s_clock_model.offset_us - CLOCK_SYNC_OUTLIER_US)) {
        portEXIT_CRITICAL(&s_clock_lock);
        return;
    }

    s_clock_model.samples[s_clock_model.next_sample] = sample;
    s_clock_model.next_sample =
        (s_clock_model.next_sample + 1U) % CLOCK_SYNC_SAMPLES;
    if (s_clock_model.sample_count < CLOCK_SYNC_SAMPLES) {
        s_clock_model.sample_count++;
    }
    s_clock_model.offset_us = median_offset_locked();
    s_clock_model.last_sync_rx_us = rx_end_us;

    if (s_clock_model.drift_anchor_rx_us == 0U) {
        s_clock_model.drift_anchor_rx_us = rx_end_us;
        s_clock_model.drift_anchor_offset_us = s_clock_model.offset_us;
    } else if (rx_end_us > s_clock_model.drift_anchor_rx_us &&
               rx_end_us - s_clock_model.drift_anchor_rx_us >=
                   CLOCK_DRIFT_INTERVAL_US) {
        const int64_t elapsed = (int64_t)(rx_end_us -
                                            s_clock_model.drift_anchor_rx_us);
        int64_t measured_ppb =
            (s_clock_model.offset_us - s_clock_model.drift_anchor_offset_us) *
            INT64_C(1000000000) / elapsed;
        if (measured_ppb > CLOCK_MAX_DRIFT_PPB) {
            measured_ppb = CLOCK_MAX_DRIFT_PPB;
        } else if (measured_ppb < -CLOCK_MAX_DRIFT_PPB) {
            measured_ppb = -CLOCK_MAX_DRIFT_PPB;
        }
        s_clock_model.drift_ppb =
            (int32_t)((3 * (int64_t)s_clock_model.drift_ppb + measured_ppb) / 4);
        s_clock_model.drift_anchor_rx_us = rx_end_us;
        s_clock_model.drift_anchor_offset_us = s_clock_model.offset_us;
    }
    portEXIT_CRITICAL(&s_clock_lock);
}

static void stamp_collector_time(csi_spi_frame_t *record, uint64_t rx_us)
{
    int64_t offset_us;
    int32_t drift_ppb;
    uint64_t last_sync_rx_us;
    uint64_t collector_boot_id;
    uint8_t sample_count;
    portENTER_CRITICAL(&s_clock_lock);
    offset_us = s_clock_model.offset_us;
    drift_ppb = s_clock_model.drift_ppb;
    last_sync_rx_us = s_clock_model.last_sync_rx_us;
    collector_boot_id = s_clock_model.collector_boot_id;
    sample_count = s_clock_model.sample_count;
    portEXIT_CRITICAL(&s_clock_lock);

    if (sample_count < CLOCK_SYNC_MIN_SAMPLES || rx_us < last_sync_rx_us ||
        rx_us - last_sync_rx_us > CLOCK_SYNC_MAX_AGE_US) {
        return;
    }

    const uint64_t age_us = rx_us - last_sync_rx_us;
    const int64_t estimate = (int64_t)rx_us + offset_us +
        (int64_t)drift_ppb * (int64_t)age_us / INT64_C(1000000000);
    if (estimate <= 0) {
        return;
    }
    record->collector_callback_us = (uint64_t)estimate;
    record->collector_boot_id = collector_boot_id;
    record->clock_sync_age_us = (uint32_t)age_us;
    record->clock_drift_ppb = drift_ppb;
    record->clock_synced = 1U;
}

static void IRAM_ATTR spi_transfer_finished(spi_slave_transaction_t *transaction)
{
    if (transaction->trans_len != transaction->length) {
        return;
    }

    /* The collector timestamps this same transfer in its SPI post callback. */
    s_last_complete_spi_end_us = (uint64_t)esp_timer_get_time();
    s_last_complete_spi_sequence =
        ((const csi_spi_frame_t *)transaction->user)->spi_transfer_sequence;
}

static uint32_t calculate_rate_tenths(
    uint32_t count_delta,
    TickType_t elapsed_ticks
)
{
    uint32_t elapsed_ms = (uint32_t)pdTICKS_TO_MS(elapsed_ticks);
    if (elapsed_ms == 0U) {
        return 0U;
    }

    return (uint32_t)(
        ((uint64_t)count_delta * UINT64_C(10000)) / elapsed_ms
    );
}

static void csi_spi_task(void *arg)
{
    (void)arg;

    for (;;) {
        bool has_csi_record = xQueueReceive(
                s_csi_queue,
                &s_spi_tx_frame,
                0
            ) == pdTRUE;
        if (!has_csi_record) {
            memset(&s_spi_tx_frame, 0, sizeof(s_spi_tx_frame));
            s_spi_tx_frame.magic = CSI_SPI_FRAME_MAGIC;
            s_spi_tx_frame.protocol_version = CSI_SPI_PROTOCOL_VERSION;
            s_spi_tx_frame.frame_size = sizeof(csi_spi_frame_t);
            s_spi_tx_frame.frame_type = CSI_SPI_FRAME_EMPTY;
            /* Report current clock status even while the CSI queue is idle. */
            s_spi_tx_frame.rx_callback_us = (uint64_t)esp_timer_get_time();
            stamp_collector_time(&s_spi_tx_frame,
                                 s_spi_tx_frame.rx_callback_us);
        }

        const uint32_t previous_sequence = s_last_complete_spi_sequence;
        const uint64_t previous_end_rx_us = s_last_complete_spi_end_us;
        s_spi_tx_frame.spi_transfer_sequence = ++s_next_spi_transfer_sequence;
        s_spi_tx_frame.previous_spi_transfer_sequence = previous_sequence;
        s_spi_tx_frame.previous_spi_end_rx_us = previous_end_rx_us;

        s_spi_tx_frame.crc32 = csi_spi_frame_crc32(&s_spi_tx_frame);
        memset(s_spi_rx_buffer, 0, sizeof(csi_spi_clock_command_t));
        spi_slave_transaction_t transaction = {
            .length = sizeof(s_spi_tx_frame) * 8U,
            .tx_buffer = &s_spi_tx_frame,
            .rx_buffer = s_spi_rx_buffer,
            .user = &s_spi_tx_frame,
        };

        esp_err_t ret = spi_slave_transmit(
            CSI_SPI_HOST,
            &transaction,
            portMAX_DELAY
        );
        bool transfer_complete = ret == ESP_OK &&
                                 transaction.trans_len == transaction.length;
        if (!transfer_complete) {
            __atomic_add_fetch(
                &s_partial_spi_transactions,
                1U,
                __ATOMIC_RELAXED
            );
            if (has_csi_record) {
                __atomic_add_fetch(
                    &s_dropped_csi_records,
                    1U,
                    __ATOMIC_RELAXED
                );
            }
            continue;
        }

        csi_spi_clock_command_t command;
        memcpy(&command, s_spi_rx_buffer, sizeof(command));
        if (command.magic == CSI_SPI_CLOCK_COMMAND_MAGIC &&
            command.protocol_version == CSI_SPI_PROTOCOL_VERSION &&
            command.command_size == sizeof(command) &&
            command.crc32 == csi_spi_clock_command_crc32(&command)) {
            if (s_clock_model.collector_boot_id !=
                command.collector_boot_id) {
                reset_clock_model(command.collector_boot_id);
            }
            if (command.previous_spi_transfer_sequence == previous_sequence &&
                previous_sequence != 0U && previous_end_rx_us != 0U) {
                add_clock_sample(previous_end_rx_us,
                                 command.previous_spi_end_collector_us,
                                 command.collector_boot_id);
            }
        }

        __atomic_add_fetch(
            &s_completed_spi_transactions,
            1U,
            __ATOMIC_RELAXED
        );
        if (has_csi_record) {
            __atomic_add_fetch(
                &s_sent_csi_records,
                1U,
                __ATOMIC_RELAXED
            );
        }
    }
}

static void csi_stats_task(void *arg)
{
    (void)arg;

    uint32_t previous_produced = 0;
    uint32_t previous_sent = 0;
    TickType_t last_stats = xTaskGetTickCount();

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(CSI_STATS_PERIOD_MS));

        TickType_t now = xTaskGetTickCount();
        TickType_t elapsed = now - last_stats;
        uint32_t produced = __atomic_load_n(
            &s_next_record_number,
            __ATOMIC_RELAXED
        );
        uint32_t sent = __atomic_load_n(
            &s_sent_csi_records,
            __ATOMIC_RELAXED
        );
        uint32_t dropped = __atomic_load_n(
            &s_dropped_csi_records,
            __ATOMIC_RELAXED
        );
        uint32_t completed = __atomic_load_n(
            &s_completed_spi_transactions,
            __ATOMIC_RELAXED
        );
        uint32_t partial = __atomic_load_n(
            &s_partial_spi_transactions,
            __ATOMIC_RELAXED
        );
        uint32_t produced_rate = calculate_rate_tenths(
            produced - previous_produced,
            elapsed
        );
        uint32_t sent_rate = calculate_rate_tenths(
            sent - previous_sent,
            elapsed
        );
        ESP_LOGI(
            TAG,
            "CSI produced=%lu.%lu/s sent=%lu.%lu/s "
            "queue=%u/%u dropped=%lu spi_complete=%lu spi_partial=%lu",
            (unsigned long)(produced_rate / 10U),
            (unsigned long)(produced_rate % 10U),
            (unsigned long)(sent_rate / 10U),
            (unsigned long)(sent_rate % 10U),
            (unsigned)uxQueueMessagesWaiting(s_csi_queue),
            (unsigned)CSI_QUEUE_LENGTH,
            (unsigned long)dropped,
            (unsigned long)completed,
            (unsigned long)partial
        );
        previous_produced = produced;
        previous_sent = sent;
        last_stats = now;
    }
}

static void init_csi_queue(void)
{
    s_csi_queue = xQueueCreateStatic(
        CSI_QUEUE_LENGTH,
        sizeof(csi_spi_frame_t),
        s_csi_queue_storage,
        &s_csi_queue_state
    );
    ESP_ERROR_CHECK(s_csi_queue != NULL ? ESP_OK : ESP_ERR_NO_MEM);
}

static void init_spi_slave(void)
{
    spi_bus_config_t bus_config = {
        .mosi_io_num = CSI_SPI_MOSI_PIN,
        .miso_io_num = CSI_SPI_MISO_PIN,
        .sclk_io_num = CSI_SPI_CLOCK_PIN,
        .quadwp_io_num = GPIO_NUM_NC,
        .quadhd_io_num = GPIO_NUM_NC,
        .max_transfer_sz = sizeof(csi_spi_frame_t),
    };
    spi_slave_interface_config_t slave_config = {
        .spics_io_num = CSI_SPI_CS_PIN,
        .flags = 0,
        .queue_size = 1,
        /* Match Espressif's ESP32 SPI master/slave example timing. */
        .mode = 0,
        .post_trans_cb = spi_transfer_finished,
    };

    ESP_ERROR_CHECK(spi_slave_initialize(
        CSI_SPI_HOST,
        &bus_config,
        &slave_config,
        SPI_DMA_CH_AUTO
    ));

    ESP_ERROR_CHECK(gpio_set_pull_mode(CSI_SPI_CLOCK_PIN, GPIO_PULLUP_ONLY));
    ESP_ERROR_CHECK(gpio_set_pull_mode(CSI_SPI_CS_PIN, GPIO_PULLUP_ONLY));

    BaseType_t task_created = xTaskCreate(
        csi_spi_task,
        "csi_spi",
        CSI_SPI_TASK_STACK_SIZE,
        NULL,
        CSI_SPI_TASK_PRIORITY,
        NULL
    );
    ESP_ERROR_CHECK(task_created == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);

    task_created = xTaskCreate(
        csi_stats_task,
        "csi_stats",
        CSI_STATS_TASK_STACK_SIZE,
        NULL,
        CSI_STATS_TASK_PRIORITY,
        NULL
    );
    ESP_ERROR_CHECK(task_created == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
}

static void wifi_csi_cb(void *ctx, wifi_csi_info_t *data)
{
    (void)ctx;
    const uint64_t callback_us = (uint64_t)esp_timer_get_time();

    if (data == NULL || data->buf == NULL ||
        memcmp(data->mac, CSI_SENDER_MAC, sizeof(CSI_SENDER_MAC)) != 0) {
        return;
    }

    if (data->len > CSI_SPI_MAX_CSI_DATA_LEN) {
        __atomic_add_fetch(&s_dropped_csi_records, 1U, __ATOMIC_RELAXED);
        return;
    }

    csi_spi_frame_t record = {
        .magic = CSI_SPI_FRAME_MAGIC,
        .protocol_version = CSI_SPI_PROTOCOL_VERSION,
        .frame_size = sizeof(csi_spi_frame_t),
        .record_number = __atomic_fetch_add(
            &s_next_record_number,
            1U,
            __ATOMIC_RELAXED
        ),
        .dropped_records = __atomic_load_n(
            &s_dropped_csi_records,
            __ATOMIC_RELAXED
        ),
        .tx_sequence = 0,
        .timestamp_us = data->rx_ctrl.timestamp,
        .rx_callback_us = callback_us,
        .rx_sequence = data->rx_seq,
        .csi_len = data->len,
        .signal_length = data->rx_ctrl.sig_len,
        .rssi = data->rx_ctrl.rssi,
        .noise_floor = data->rx_ctrl.noise_floor,
        .rate = data->rx_ctrl.rate,
        .signal_mode = data->rx_ctrl.sig_mode,
        .channel_bandwidth = data->rx_ctrl.cwb,
        .mcs = data->rx_ctrl.mcs,
        .smoothing = data->rx_ctrl.smoothing,
        .not_sounding = data->rx_ctrl.not_sounding,
        .aggregation = data->rx_ctrl.aggregation,
        .stbc = data->rx_ctrl.stbc,
        .fec_coding = data->rx_ctrl.fec_coding,
        .short_guard_interval = data->rx_ctrl.sgi,
        .ampdu_count = data->rx_ctrl.ampdu_cnt,
        .channel = data->rx_ctrl.channel,
        .secondary_channel = data->rx_ctrl.secondary_channel,
        .antenna = data->rx_ctrl.ant,
        .rx_state = data->rx_ctrl.rx_state,
        .first_word_invalid = data->first_word_invalid,
        .has_tx_sequence = 0,
        .frame_type = CSI_SPI_FRAME_DATA,
    };
    stamp_collector_time(&record, callback_us);
    memcpy(record.source_mac, data->mac, sizeof(record.source_mac));
    memcpy(
        record.destination_mac,
        data->dmac,
        sizeof(record.destination_mac)
    );
    memcpy(record.csi_data, data->buf, record.csi_len);

    /* Espressif's ESP-NOW CSI frame places our 4-byte payload at offset 15. */
    record.has_tx_sequence = (uint8_t)(
        data->payload != NULL &&
        data->payload_len >= 15U + sizeof(record.tx_sequence)
    );
    if (record.has_tx_sequence) {
        memcpy(
            &record.tx_sequence,
            data->payload + 15,
            sizeof(record.tx_sequence)
        );
    }

    /* Never block the high-priority Wi-Fi task when the consumer falls behind. */
    if (xQueueSend(s_csi_queue, &record, 0) != pdTRUE) {
        __atomic_add_fetch(&s_dropped_csi_records, 1U, __ATOMIC_RELAXED);
    }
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
    ESP_ERROR_CHECK(esp_wifi_init(&config));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BANDWIDTH));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK(esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE));

    /* Promiscuous mode is required because this receiver is not associated. */
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous(true));
}

static void init_csi(void)
{
    wifi_csi_config_t csi_config = {
        .lltf_en = true,
        .htltf_en = true,
        .stbc_htltf2_en = false,
        .ltf_merge_en = false,
        .channel_filter_en = false,
        .manu_scale = false,
        .shift = 0,
        .dump_ack_en = false,
    };

    ESP_ERROR_CHECK(esp_wifi_set_csi_config(&csi_config));
    ESP_ERROR_CHECK(esp_wifi_set_csi_rx_cb(wifi_csi_cb, NULL));
    ESP_ERROR_CHECK(esp_wifi_set_csi(true));
}

void app_main(void)
{
    init_nvs();
    init_csi_queue();
    init_spi_slave();
    init_wifi();

    /* Initialize ESP-NOW so its broadcast action frames are handled by Wi-Fi. */
    ESP_ERROR_CHECK(esp_now_init());
    init_csi();

    printf(
        "CSI SPI receiver ready: Wi-Fi channel %u, SPI2 mode=0 MOSI=%d MISO=%d "
        "CLOCK=%d CS=%d; queue=%u; "
        "waiting for sender 1a:00:00:00:00:00\n",
        (unsigned)WIFI_CHANNEL,
        CSI_SPI_MOSI_PIN,
        CSI_SPI_MISO_PIN,
        CSI_SPI_CLOCK_PIN,
        CSI_SPI_CS_PIN,
        (unsigned)CSI_QUEUE_LENGTH
    );
}
