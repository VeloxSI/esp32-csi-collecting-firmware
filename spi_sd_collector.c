#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/stat.h>

#include "csi_spi_protocol.h"
#include "src/collector_net.h"
#include "src/collector_files.h"
#include "src/collector_session_guard.h"
#include "driver/gpio.h"
#include "driver/sdspi_host.h"
#include "driver/spi_master.h"
#include "esp_attr.h"
#include "esp_check.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_rom_gpio.h"
#include "esp_timer.h"
#include "esp_vfs_fat.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "sdmmc_cmd.h"
#include "soc/gpio_sig_map.h"
#include "soc/spi_periph.h"

/* Production is the safe default outside the explicit mock build profile. */
#ifndef CSI_MOCK_SD
#define CSI_MOCK_SD 0
#endif
#if CSI_MOCK_SD != 0 && CSI_MOCK_SD != 1
#error "CSI_MOCK_SD must be 0 (real SD) or 1 (discarding mock)"
#endif

/* Serial samples are sparse so the UART cannot throttle the CSI stream. */
#ifndef CSI_MOCK_CSV_SAMPLE_EVERY
#define CSI_MOCK_CSV_SAMPLE_EVERY 500U
#endif

/* Build with -DCSI_RX_NODE_COUNT=3 when the other two receivers are added. */
#ifndef CSI_RX_NODE_COUNT
#define CSI_RX_NODE_COUNT 3
#endif

#if CSI_RX_NODE_COUNT < 1 || CSI_RX_NODE_COUNT > 3
#error "CSI_RX_NODE_COUNT must be between 1 and 3"
#endif

#define RX_SPI_HOST SPI2_HOST
/* Each receiver has dedicated clock, MISO, MOSI, and CS wiring. SPI2 routes
 * CLK/MISO to one RX at a time and fans MOSI out to all three RX inputs. */
#ifndef CSI_RX1_CLOCK_GPIO
#define CSI_RX1_CLOCK_GPIO 27
#endif
#ifndef CSI_RX1_MISO_GPIO
#define CSI_RX1_MISO_GPIO 26
#endif
#ifndef CSI_RX1_CS_GPIO
#define CSI_RX1_CS_GPIO 16
#endif
#ifndef CSI_RX1_MOSI_GPIO
#define CSI_RX1_MOSI_GPIO 22
#endif
#ifndef CSI_RX2_CLOCK_GPIO
#define CSI_RX2_CLOCK_GPIO 25
#endif
#ifndef CSI_RX2_MISO_GPIO
#define CSI_RX2_MISO_GPIO 33
#endif
#ifndef CSI_RX2_CS_GPIO
#define CSI_RX2_CS_GPIO 17
#endif
#ifndef CSI_RX2_MOSI_GPIO
#define CSI_RX2_MOSI_GPIO 13
#endif
#ifndef CSI_RX3_CLOCK_GPIO
#define CSI_RX3_CLOCK_GPIO 32
#endif
#ifndef CSI_RX3_MISO_GPIO
#define CSI_RX3_MISO_GPIO 35
#endif
#ifndef CSI_RX3_CS_GPIO
#define CSI_RX3_CS_GPIO 21
#endif
#ifndef CSI_RX3_MOSI_GPIO
#define CSI_RX3_MOSI_GPIO 14
#endif
#ifndef CSI_RX_SPI_CLOCK_HZ
#define CSI_RX_SPI_CLOCK_HZ 4000000U
#endif
#define RX_SPI_CLOCK_HZ CSI_RX_SPI_CLOCK_HZ
/* Poll every receiver at up to 200 Hz, leaving 2x margin over 100 Hz CSI. */
#ifndef CSI_RX_POLL_PERIOD_US
#define CSI_RX_POLL_PERIOD_US 5000U
#endif
#define RX_POLL_ROUND_PERIOD_US CSI_RX_POLL_PERIOD_US
#if CSI_RX_SPI_CLOCK_HZ < 1 || CSI_RX_POLL_PERIOD_US < 1
#error "CSI SPI clock and poll period must be positive"
#endif

#define SD_SPI_HOST SPI3_HOST
#define SD_SPI_MOSI_PIN GPIO_NUM_23
#define SD_SPI_MISO_PIN GPIO_NUM_19
#define SD_SPI_CLOCK_PIN GPIO_NUM_18
#define SD_SPI_CS_PIN GPIO_NUM_5
#define SD_MOUNT_POINT "/sdcard"
/* SDSPI_HOST_DEFAULT supports the SD default-speed ceiling of 20 MHz. */
#ifndef CSI_SD_MAX_FREQUENCY_KHZ
#define CSI_SD_MAX_FREQUENCY_KHZ 20000
#endif
#define SD_MAX_FREQUENCY_KHZ CSI_SD_MAX_FREQUENCY_KHZ
#define SD_STARTUP_DELAY_MS 250U
#define SD_MOUNT_RETRY_DELAY_MS 1000U

#define CSV_FILE_BUFFER_SIZE 16384U
#define CSV_LINE_BUFFER_SIZE 4096U
#define CSV_FLUSH_PERIOD_MS 1000U
#define PIPELINE_STATS_PERIOD_MS 5000U

#define SD_WRITE_QUEUE_LENGTH 96U
#define SPI_READER_TASK_STACK_SIZE 4096U
#define SPI_READER_TASK_PRIORITY 6U
#define SD_WRITER_TASK_STACK_SIZE 6144U
#define SD_WRITER_TASK_PRIORITY 5U

static const char *TAG = "csi_sd_collector";

typedef struct {
    unsigned id;
    gpio_num_t clock_pin;
    gpio_num_t miso_pin;
    gpio_num_t mosi_pin;
    gpio_num_t chip_select_pin;
    char csv_path[128];
    spi_device_handle_t spi_device;
    FILE *csv_file;
    uint32_t received_records;
    uint32_t synced_records;
    uint32_t spi_transactions;
    uint32_t spi_data_frames;
    uint32_t spi_empty_frames;
    uint32_t invalid_frames;
    uint32_t collector_queue_drops;
    uint32_t latest_receiver_drops;
    uint32_t write_errors;
    uint32_t last_valid_ms;
    uint32_t data_rate_tenths;
    uint32_t poll_rate_tenths;
    volatile int64_t master_spi_end_us;
    uint64_t clock_command_end_us;
    uint32_t clock_command_sequence;
    bool clock_command_valid;
    bool rx_clock_synced;
    int32_t rx_clock_drift_ppb;
#if CSI_MOCK_SD
    uint64_t mock_bytes;
    uint32_t mock_writes;
    uint32_t mock_flushes;
#endif
    bool valid_link_logged;
    char file_buffer[CSV_FILE_BUFFER_SIZE];
} receiver_node_t;

typedef struct {
    uint32_t generation;
    uint8_t receiver_index;
    uint8_t clock_synced;
    uint32_t sync_age_us;
    uint64_t collector_callback_us;
    uint64_t collector_spi_read_us;
    csi_spi_frame_t frame;
} sd_write_record_t;

static receiver_node_t s_receivers[3] = {
    {
        .id = 1,
        .clock_pin = (gpio_num_t)CSI_RX1_CLOCK_GPIO,
        .miso_pin = (gpio_num_t)CSI_RX1_MISO_GPIO,
        .mosi_pin = (gpio_num_t)CSI_RX1_MOSI_GPIO,
        .chip_select_pin = (gpio_num_t)CSI_RX1_CS_GPIO,
    },
    {
        .id = 2,
        .clock_pin = (gpio_num_t)CSI_RX2_CLOCK_GPIO,
        .miso_pin = (gpio_num_t)CSI_RX2_MISO_GPIO,
        .mosi_pin = (gpio_num_t)CSI_RX2_MOSI_GPIO,
        .chip_select_pin = (gpio_num_t)CSI_RX2_CS_GPIO,
    },
    {
        .id = 3,
        .clock_pin = (gpio_num_t)CSI_RX3_CLOCK_GPIO,
        .miso_pin = (gpio_num_t)CSI_RX3_MISO_GPIO,
        .mosi_pin = (gpio_num_t)CSI_RX3_MOSI_GPIO,
        .chip_select_pin = (gpio_num_t)CSI_RX3_CS_GPIO,
    },
};

static DMA_ATTR csi_spi_frame_t s_rx_frame;
static DMA_ATTR uint8_t s_tx_clock_buffer[CSI_SPI_FRAME_SIZE_BYTES]
    __attribute__((aligned(4)));
static receiver_node_t *s_active_receiver;
static char s_csv_line[CSV_LINE_BUFFER_SIZE];
static QueueHandle_t s_sd_write_queue;
static bool s_storage_ready;
static bool s_file_manager_supported;
static QueueHandle_t s_control_queue;
static portMUX_TYPE s_session_lock = portMUX_INITIALIZER_UNLOCKED;
static collector_session_guard_t s_guard;
/* Zero means monitor only. Each new session has a different queue epoch. */
static uint32_t s_collecting_generation;

static collector_control_result_t request_session_control(const collector_control_t *control)
{
    bool enqueue;
    portENTER_CRITICAL(&s_session_lock);
    collector_control_result_t result = collector_session_admit(&s_guard, control,
        __atomic_load_n(&s_storage_ready, __ATOMIC_ACQUIRE),
        (uint64_t)esp_timer_get_time(), &enqueue);
    if (enqueue && control->action == COLLECTOR_CONTROL_STOP)
        __atomic_store_n(&s_collecting_generation, 0, __ATOMIC_RELEASE);
    portEXIT_CRITICAL(&s_session_lock);
    /* The single producer only admits another command after the writer completes. */
    if (enqueue) configASSERT(xQueueSend(s_control_queue, control, 0) == pdTRUE);
    return result;
}

static collector_files_access_t reserve_sd_files(void)
{
#if CSI_MOCK_SD
    return COLLECTOR_FILES_UNAVAILABLE;
#else
    portENTER_CRITICAL(&s_session_lock);
    collector_files_access_t result = COLLECTOR_FILES_UNAVAILABLE;
    if (__atomic_load_n(&s_storage_ready, __ATOMIC_ACQUIRE))
        result = collector_session_reserve_files(&s_guard)
            ? COLLECTOR_FILES_READY : COLLECTOR_FILES_BUSY;
    portEXIT_CRITICAL(&s_session_lock);
    return result;
#endif
}

static void release_sd_files(void)
{
    portENTER_CRITICAL(&s_session_lock);
    collector_session_release_files(&s_guard);
    portEXIT_CRITICAL(&s_session_lock);
}

static uint64_t s_csv_bytes_written;
static StaticQueue_t s_sd_write_queue_state;
static uint8_t s_sd_write_queue_storage[
    SD_WRITE_QUEUE_LENGTH * sizeof(sd_write_record_t)
] __attribute__((aligned(4)));

static void IRAM_ATTR master_transfer_finished(spi_transaction_t *transaction)
{
    receiver_node_t *receiver = (receiver_node_t *)transaction->user;
    receiver->master_spi_end_us = esp_timer_get_time();
}

static void init_sd_write_queue(void)
{
    s_sd_write_queue = xQueueCreateStatic(
        SD_WRITE_QUEUE_LENGTH,
        sizeof(sd_write_record_t),
        s_sd_write_queue_storage,
        &s_sd_write_queue_state
    );
    ESP_ERROR_CHECK(s_sd_write_queue != NULL ? ESP_OK : ESP_ERR_NO_MEM);
}

#if !CSI_MOCK_SD
static esp_err_t init_sd_spi_bus(void)
{
    /* Keep the card deselected while the ESP32 and SD module stabilize. */
    ESP_RETURN_ON_ERROR(
        gpio_set_pull_mode(SD_SPI_CS_PIN, GPIO_PULLUP_ONLY),
        TAG,
        "Could not enable the SD CS pull-up"
    );
    ESP_RETURN_ON_ERROR(
        gpio_set_pull_mode(SD_SPI_MISO_PIN, GPIO_PULLUP_ONLY),
        TAG,
        "Could not enable the SD MISO pull-up"
    );
    ESP_RETURN_ON_ERROR(
        gpio_set_direction(SD_SPI_CS_PIN, GPIO_MODE_OUTPUT),
        TAG,
        "Could not configure the SD CS pin"
    );
    ESP_RETURN_ON_ERROR(
        gpio_set_level(SD_SPI_CS_PIN, 1),
        TAG,
        "Could not deselect the SD card"
    );
    vTaskDelay(pdMS_TO_TICKS(SD_STARTUP_DELAY_MS));

    spi_bus_config_t bus_config = {
        .mosi_io_num = SD_SPI_MOSI_PIN,
        .miso_io_num = SD_SPI_MISO_PIN,
        .sclk_io_num = SD_SPI_CLOCK_PIN,
        .quadwp_io_num = GPIO_NUM_NC,
        .quadhd_io_num = GPIO_NUM_NC,
        .max_transfer_sz = 4096,
    };
    ESP_RETURN_ON_ERROR(
        spi_bus_initialize(SD_SPI_HOST, &bus_config, SPI_DMA_CH_AUTO),
        TAG,
        "Could not initialize the SD SPI bus"
    );

    return ESP_OK;
}

static esp_err_t mount_sd_card(void)
{
    /* app_main initializes both DMA buses before any receiver transfers.
     * Mount/retry only attaches the card to the already initialized SD bus. */

    sdmmc_host_t host = SDSPI_HOST_DEFAULT();
    host.slot = SD_SPI_HOST;
    host.max_freq_khz = SD_MAX_FREQUENCY_KHZ;

    sdspi_device_config_t device_config = SDSPI_DEVICE_CONFIG_DEFAULT();
    device_config.host_id = SD_SPI_HOST;
    device_config.gpio_cs = SD_SPI_CS_PIN;

    esp_vfs_fat_mount_config_t mount_config = {
        .format_if_mount_failed = false,
        .max_files = CSI_RX_NODE_COUNT,
        .allocation_unit_size = 16 * 1024,
    };
    sdmmc_card_t *card = NULL;
    uint32_t attempt = 1U;
    for (;;) {
        esp_err_t ret = esp_vfs_fat_sdspi_mount(
            SD_MOUNT_POINT,
            &host,
            &device_config,
            &mount_config,
            &card
        );
        if (ret == ESP_OK) {
            break;
        }

        ESP_LOGW(
            TAG,
            "SD mount attempt %lu failed: %s; retrying in %u ms. "
            "If this continues, power-cycle the collector and re-seat the card.",
            (unsigned long)attempt,
            esp_err_to_name(ret),
            (unsigned)SD_MOUNT_RETRY_DELAY_MS
        );
        attempt++;
        ESP_ERROR_CHECK(gpio_set_level(SD_SPI_CS_PIN, 1));
        vTaskDelay(pdMS_TO_TICKS(SD_MOUNT_RETRY_DELAY_MS));
    }

    sdmmc_card_print_info(stdout, card);
    return ESP_OK;
}
#else
/* A bounded-memory stdio sink: exercise fprintf/fwrite/buffering/fflush.
 * No SD GPIOs, flash writes, filesystem, or permanent storage are used. */
static int mock_csv_write(void *cookie, const char *data, int size)
{
    (void)data;
    receiver_node_t *receiver = cookie;
    receiver->mock_bytes += (unsigned)size;
    receiver->mock_writes++;
    return size;
}
#endif

static int sync_csv_file(FILE *file)
{
    if (fflush(file) != 0) {
        return -1;
    }
#if CSI_MOCK_SD
    return 0; /* There is no file descriptor or durable medium in mock mode. */
#else
    return fsync(fileno(file));
#endif
}

static esp_err_t write_csv_header(FILE *file)
{
    int result = fprintf(
        file,
        "receiver_id,record_number,dropped_records,has_tx_sequence,"
        "tx_sequence,timestamp_us,rx_callback_us,collector_callback_us,"
        "collector_boot_id,"
        "collector_spi_read_us,clock_synced,sync_age_us,clock_drift_ppb,"
        "rx_sequence,csi_len,signal_length,"
        "rssi,noise_floor,source_mac,destination_mac,rate,signal_mode,"
        "channel_bandwidth,mcs,smoothing,not_sounding,aggregation,stbc,"
        "fec_coding,short_guard_interval,ampdu_count,channel,"
        "secondary_channel,antenna,rx_state,first_word_invalid"
    );
    if (result < 0) {
        return ESP_FAIL;
    }

    for (unsigned i = 0; i < CSI_SPI_MAX_CSI_DATA_LEN; i++) {
        if (fprintf(file, ",csi_%u", i) < 0) {
            return ESP_FAIL;
        }
    }

    return fputc('\n', file) == EOF ? ESP_FAIL : ESP_OK;
}

static esp_err_t open_receiver_csv(receiver_node_t *receiver)
{
#if CSI_MOCK_SD
    receiver->csv_file = funopen(receiver, NULL, mock_csv_write, NULL, NULL);
#else
    /* Exclusive creation preserves existing sessions, even across collector reboots. */
    int fd = open(receiver->csv_path, O_WRONLY | O_CREAT | O_EXCL, 0666);
    if (fd < 0) return errno == EEXIST ? ESP_ERR_INVALID_STATE : ESP_FAIL;
    receiver->csv_file = fdopen(fd, "w");
    if (receiver->csv_file == NULL) {
        close(fd);
        unlink(receiver->csv_path); /* This fd was exclusively created by this attempt. */
    }
#endif
    if (receiver->csv_file == NULL) {
        ESP_LOGE(TAG, "Could not open %s", receiver->csv_path);
        return ESP_FAIL;
    }

    if (setvbuf(
            receiver->csv_file,
            receiver->file_buffer,
            _IOFBF,
            sizeof(receiver->file_buffer)
        ) != 0) {
        ESP_LOGE(TAG, "Could not configure buffering for %s", receiver->csv_path);
        return ESP_FAIL;
    }

    ESP_RETURN_ON_ERROR(write_csv_header(receiver->csv_file), TAG,
                        "Could not write the CSV header");
    if (sync_csv_file(receiver->csv_file) != 0) return ESP_FAIL;

    return ESP_OK;
}

static esp_err_t validate_receiver_pins(void)
{
    const gpio_num_t sd_pins[] = {
        SD_SPI_MOSI_PIN, SD_SPI_MISO_PIN, SD_SPI_CLOCK_PIN, SD_SPI_CS_PIN,
    };
    gpio_num_t used_pins[4U * CSI_RX_NODE_COUNT];
    unsigned used_count = 0;

    for (unsigned i = 0; i < CSI_RX_NODE_COUNT; i++) {
        const receiver_node_t *receiver = &s_receivers[i];
        if (!GPIO_IS_VALID_OUTPUT_GPIO(receiver->clock_pin) ||
            !GPIO_IS_VALID_GPIO(receiver->miso_pin) ||
            !GPIO_IS_VALID_OUTPUT_GPIO(receiver->mosi_pin) ||
            !GPIO_IS_VALID_OUTPUT_GPIO(receiver->chip_select_pin)) {
            ESP_LOGE(TAG, "RX%u has an invalid CLK/MISO/MOSI/CS GPIO", receiver->id);
            return ESP_ERR_INVALID_ARG;
        }

        const gpio_num_t pins[] = {
            receiver->clock_pin, receiver->miso_pin,
            receiver->mosi_pin, receiver->chip_select_pin,
        };
        for (unsigned p = 0; p < 4U; p++) {
            for (unsigned s = 0; s < sizeof(sd_pins) / sizeof(sd_pins[0]); s++) {
                if (pins[p] == sd_pins[s]) {
                    ESP_LOGE(TAG, "RX%u GPIO%d conflicts with SD SPI", receiver->id, pins[p]);
                    return ESP_ERR_INVALID_ARG;
                }
            }
            for (unsigned u = 0; u < used_count; u++) {
                if (pins[p] == used_pins[u]) {
                    ESP_LOGE(TAG, "RX%u GPIO%d is assigned more than once", receiver->id, pins[p]);
                    return ESP_ERR_INVALID_ARG;
                }
            }
            used_pins[used_count++] = pins[p];
        }
    }
    return ESP_OK;
}

static esp_err_t init_receiver_spi_bus(void)
{
    spi_bus_config_t bus_config = {
        .mosi_io_num = s_receivers[0].mosi_pin,
        .miso_io_num = s_receivers[0].miso_pin,
        .sclk_io_num = s_receivers[0].clock_pin,
        .quadwp_io_num = GPIO_NUM_NC,
        .quadhd_io_num = GPIO_NUM_NC,
        .max_transfer_sz = sizeof(csi_spi_frame_t),
    };
    ESP_RETURN_ON_ERROR(
        spi_bus_initialize(RX_SPI_HOST, &bus_config, SPI_DMA_CH_AUTO),
        TAG,
        "Could not initialize the receiver SPI bus"
    );

    /* The extra clock wires are ordinary LOW outputs until their receiver is
     * selected. In particular, polling RX1 must not clock RX2 or RX3. */
    for (unsigned i = 1; i < CSI_RX_NODE_COUNT; i++) {
        ESP_RETURN_ON_ERROR(gpio_set_level(s_receivers[i].clock_pin, 0), TAG,
                            "Could not set RX%u clock LOW", s_receivers[i].id);
        ESP_RETURN_ON_ERROR(gpio_set_direction(s_receivers[i].clock_pin, GPIO_MODE_OUTPUT),
                            TAG, "Could not configure RX%u clock", s_receivers[i].id);
        ESP_RETURN_ON_ERROR(gpio_set_direction(s_receivers[i].miso_pin, GPIO_MODE_INPUT),
                            TAG, "Could not configure RX%u MISO", s_receivers[i].id);
        ESP_RETURN_ON_ERROR(gpio_set_direction(s_receivers[i].mosi_pin, GPIO_MODE_OUTPUT),
                            TAG, "Could not configure RX%u MOSI", s_receivers[i].id);
        esp_rom_gpio_connect_out_signal(s_receivers[i].mosi_pin,
                                        spi_periph_signal[RX_SPI_HOST].spid_out,
                                        false, false);
    }

    s_active_receiver = &s_receivers[0];

    for (unsigned i = 0; i < CSI_RX_NODE_COUNT; i++) {
        spi_device_interface_config_t device_config = {
            /* Mode 0 matches the receiver and Espressif's SPI example. */
            .mode = 0,
            .clock_speed_hz = RX_SPI_CLOCK_HZ,
            .spics_io_num = s_receivers[i].chip_select_pin,
            .queue_size = 1,
            /* Prevent the slave from losing the final bit of the frame. */
            .cs_ena_posttrans = 3,
            .post_cb = master_transfer_finished,
        };
        ESP_RETURN_ON_ERROR(
            spi_bus_add_device(
                RX_SPI_HOST,
                &device_config,
                &s_receivers[i].spi_device
            ),
            TAG,
            "Could not add CSI receiver %u to SPI bus",
            s_receivers[i].id
        );
        ESP_LOGI(TAG, "RX%u pins: CLK GPIO%d, MISO GPIO%d, MOSI GPIO%d, CS GPIO%d",
                 s_receivers[i].id, s_receivers[i].clock_pin,
                 s_receivers[i].miso_pin, s_receivers[i].mosi_pin,
                 s_receivers[i].chip_select_pin);
    }

    return ESP_OK;
}

static void select_receiver_signals(receiver_node_t *receiver)
{
    if (receiver == s_active_receiver) {
        return;
    }

    /* No SPI transaction is active here; this task is the only SPI2 user.
     * Preload LOW and release the previous clock from SPI2. Chip selects stay
     * HIGH until spi_device_transmit() starts the next transaction. */
    gpio_set_level(s_active_receiver->clock_pin, 0);
    esp_rom_gpio_connect_out_signal(s_active_receiver->clock_pin,
                                    SIG_GPIO_OUT_IDX, false, false);
    esp_rom_gpio_connect_in_signal(receiver->miso_pin,
                                   spi_periph_signal[RX_SPI_HOST].spiq_in, false);
    esp_rom_gpio_connect_out_signal(receiver->clock_pin,
                                    spi_periph_signal[RX_SPI_HOST].spiclk_out,
                                    false, false);
    s_active_receiver = receiver;
}

static esp_err_t read_receiver_frame(receiver_node_t *receiver)
{
    select_receiver_signals(receiver);
    memset(&s_rx_frame, 0, sizeof(s_rx_frame));
    csi_spi_clock_command_t command = {
        .magic = CSI_SPI_CLOCK_COMMAND_MAGIC,
        .protocol_version = CSI_SPI_PROTOCOL_VERSION,
        .command_size = sizeof(csi_spi_clock_command_t),
        .collector_boot_id = collector_net_boot_id(),
    };
    if (receiver->clock_command_valid) {
        command.previous_spi_transfer_sequence =
            receiver->clock_command_sequence;
        command.previous_spi_end_collector_us =
            receiver->clock_command_end_us;
    }
    command.crc32 = csi_spi_clock_command_crc32(&command);
    memcpy(s_tx_clock_buffer, &command, sizeof(command));
    spi_transaction_t transaction = {
        .length = sizeof(s_rx_frame) * 8U,
        .rx_buffer = &s_rx_frame,
        .tx_buffer = s_tx_clock_buffer,
        .user = receiver,
    };

    return spi_device_transmit(receiver->spi_device, &transaction);
}

static bool frame_is_valid(const csi_spi_frame_t *frame)
{
    if (frame->magic != CSI_SPI_FRAME_MAGIC ||
        frame->protocol_version != CSI_SPI_PROTOCOL_VERSION ||
        frame->frame_size != sizeof(csi_spi_frame_t) ||
        frame->crc32 != csi_spi_frame_crc32(frame) ||
        frame->spi_transfer_sequence == 0U ||
        frame->clock_synced > 1U ||
        (frame->previous_spi_transfer_sequence == 0U) !=
            (frame->previous_spi_end_rx_us == 0U)) {
        return false;
    }

    if (frame->frame_type == CSI_SPI_FRAME_EMPTY) {
        return frame->csi_len == 0;
    }

    return frame->frame_type == CSI_SPI_FRAME_DATA &&
           frame->csi_len > 0 &&
           frame->csi_len <= CSI_SPI_MAX_CSI_DATA_LEN &&
           frame->rx_callback_us > 0U &&
           ((frame->clock_synced == 0U &&
             frame->collector_callback_us == 0U &&
             frame->collector_boot_id == 0U) ||
            (frame->clock_synced == 1U &&
             frame->collector_callback_us > 0U &&
             frame->collector_boot_id != 0U));
}

static bool append_csi_value(
    char *line,
    size_t capacity,
    size_t *length,
    bool has_value,
    int8_t value
)
{
    if (*length + 1U >= capacity) {
        return false;
    }
    line[(*length)++] = ',';

    if (!has_value) {
        return true;
    }

    int number = value;
    if (number < 0) {
        if (*length + 1U >= capacity) {
            return false;
        }
        line[(*length)++] = '-';
        number = -number;
    }

    char digits[3];
    unsigned digit_count = 0;
    do {
        digits[digit_count++] = (char)('0' + number % 10);
        number /= 10;
    } while (number > 0);

    if (*length + digit_count >= capacity) {
        return false;
    }
    while (digit_count > 0) {
        line[(*length)++] = digits[--digit_count];
    }
    return true;
}

static esp_err_t write_csv_record(
    receiver_node_t *receiver,
    const sd_write_record_t *record
)
{
    const csi_spi_frame_t *frame = &record->frame;
    int prefix_length = snprintf(
        s_csv_line,
        sizeof(s_csv_line),
        "%u,%lu,%lu,%u,%lu,%lu,%llu,%llu,%llu,%llu,%u,%lu,"
        "%ld,%u,%u,%u,%d,%d,"
        "%02x:%02x:%02x:%02x:%02x:%02x,"
        "%02x:%02x:%02x:%02x:%02x:%02x,"
        "%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u",
        receiver->id,
        (unsigned long)frame->record_number,
        (unsigned long)frame->dropped_records,
        (unsigned)frame->has_tx_sequence,
        (unsigned long)frame->tx_sequence,
        (unsigned long)frame->timestamp_us,
        (unsigned long long)frame->rx_callback_us,
        (unsigned long long)record->collector_callback_us,
        (unsigned long long)frame->collector_boot_id,
        (unsigned long long)record->collector_spi_read_us,
        (unsigned)record->clock_synced,
        (unsigned long)record->sync_age_us,
        (long)frame->clock_drift_ppb,
        (unsigned)frame->rx_sequence,
        (unsigned)frame->csi_len,
        (unsigned)frame->signal_length,
        frame->rssi,
        frame->noise_floor,
        frame->source_mac[0], frame->source_mac[1],
        frame->source_mac[2], frame->source_mac[3],
        frame->source_mac[4], frame->source_mac[5],
        frame->destination_mac[0], frame->destination_mac[1],
        frame->destination_mac[2], frame->destination_mac[3],
        frame->destination_mac[4], frame->destination_mac[5],
        (unsigned)frame->rate,
        (unsigned)frame->signal_mode,
        (unsigned)frame->channel_bandwidth,
        (unsigned)frame->mcs,
        (unsigned)frame->smoothing,
        (unsigned)frame->not_sounding,
        (unsigned)frame->aggregation,
        (unsigned)frame->stbc,
        (unsigned)frame->fec_coding,
        (unsigned)frame->short_guard_interval,
        (unsigned)frame->ampdu_count,
        (unsigned)frame->channel,
        (unsigned)frame->secondary_channel,
        (unsigned)frame->antenna,
        (unsigned)frame->rx_state,
        (unsigned)frame->first_word_invalid
    );
    if (prefix_length < 0 || (size_t)prefix_length >= sizeof(s_csv_line)) {
        return ESP_ERR_INVALID_SIZE;
    }

    size_t line_length = (size_t)prefix_length;
    for (unsigned i = 0; i < CSI_SPI_MAX_CSI_DATA_LEN; i++) {
        if (!append_csi_value(
                s_csv_line,
                sizeof(s_csv_line),
                &line_length,
                i < frame->csi_len,
                frame->csi_data[i]
            )) {
            return ESP_ERR_INVALID_SIZE;
        }
    }

    if (line_length + 1U > sizeof(s_csv_line)) {
        return ESP_ERR_INVALID_SIZE;
    }
    s_csv_line[line_length++] = '\n';

    if (fwrite(
        s_csv_line,
        1,
        line_length,
        receiver->csv_file
    ) != line_length) {
        return ESP_FAIL;
    }
    s_csv_bytes_written += line_length;
#if CSI_MOCK_SD && CSI_MOCK_CSV_SAMPLE_EVERY > 0
    if (receiver->received_records % CSI_MOCK_CSV_SAMPLE_EVERY == 0U) {
        printf("MOCK_CSV,%.*s", (int)line_length, s_csv_line);
    }
#endif
    return ESP_OK;
}

static void flush_csv_files(void)
{
    for (unsigned i = 0; i < CSI_RX_NODE_COUNT; i++) {
        receiver_node_t *receiver = &s_receivers[i];
        /*
         * fflush() only drains the stdio buffer. fsync() calls FatFs f_sync(),
         * which commits both file data and the directory entry/file size.
         */
        if (receiver->csv_file == NULL) continue;
        if (sync_csv_file(receiver->csv_file) != 0) {
            receiver->write_errors++;
            ESP_LOGE(
                TAG,
                "Failed to synchronize %s: %s",
                receiver->csv_path,
                strerror(errno)
            );
            clearerr(receiver->csv_file);
            continue;
        }

#if CSI_MOCK_SD
        receiver->mock_flushes++;
#else
        uint32_t previously_synced = receiver->synced_records;
        receiver->synced_records = receiver->received_records;
        if (receiver->synced_records > 0U &&
            (previously_synced == 0U ||
             receiver->synced_records / 1000U != previously_synced / 1000U)) {
            ESP_LOGI(
                TAG,
                "Receiver %u SD sync complete: %lu CSV records durable",
                receiver->id,
                (unsigned long)receiver->synced_records
            );
        }
#endif
    }
}

static void collect_receiver_frame(unsigned receiver_index)
{
    uint32_t generation = __atomic_load_n(&s_collecting_generation, __ATOMIC_ACQUIRE);
    receiver_node_t *receiver = &s_receivers[receiver_index];
    receiver->master_spi_end_us = 0;
    esp_err_t ret = read_receiver_frame(receiver);
    receiver->spi_transactions++;

    if (ret != ESP_OK) {
        receiver->clock_command_valid = false;
        ESP_LOGE(
            TAG,
            "SPI read from receiver %u failed: %s",
            receiver->id,
            esp_err_to_name(ret)
        );
        return;
    }

    if (!frame_is_valid(&s_rx_frame)) {
        receiver->clock_command_valid = false;
        receiver->invalid_frames++;
        if (receiver->invalid_frames == 1U) {
            const uint8_t *raw = (const uint8_t *)&s_rx_frame;
            ESP_LOGW(
                TAG,
                "First raw response: "
                "%02x %02x %02x %02x %02x %02x %02x %02x "
                "%02x %02x %02x %02x %02x %02x %02x %02x",
                raw[0], raw[1], raw[2], raw[3],
                raw[4], raw[5], raw[6], raw[7],
                raw[8], raw[9], raw[10], raw[11],
                raw[12], raw[13], raw[14], raw[15]
            );
        }
        if (receiver->invalid_frames == 1U ||
            receiver->invalid_frames % 1000U == 0U) {
            ESP_LOGW(
                TAG,
                "Invalid/no response from receiver %u (count=%lu)",
                receiver->id,
                (unsigned long)receiver->invalid_frames
            );
        }
        return;
    }

    __atomic_store_n(&receiver->last_valid_ms,
                     (uint32_t)(esp_timer_get_time() / 1000), __ATOMIC_RELAXED);

    const int64_t master_end_us = receiver->master_spi_end_us;
    receiver->clock_command_valid = master_end_us > 0;
    receiver->clock_command_end_us = master_end_us > 0
        ? (uint64_t)master_end_us : 0U;
    receiver->clock_command_sequence = s_rx_frame.spi_transfer_sequence;
    bool boot_matches = s_rx_frame.collector_boot_id ==
                        collector_net_boot_id();
    receiver->rx_clock_synced = s_rx_frame.clock_synced != 0U &&
                                boot_matches;
    receiver->rx_clock_drift_ppb = s_rx_frame.clock_drift_ppb;

    if (!receiver->valid_link_logged) {
        receiver->valid_link_logged = true;
        ESP_LOGI(
            TAG,
            "Receiver %u SPI link valid%s",
            receiver->id,
            s_rx_frame.frame_type == CSI_SPI_FRAME_EMPTY
                ? "; CSI queue is currently empty"
                : "; CSI data received"
        );
    }

    if (s_rx_frame.frame_type == CSI_SPI_FRAME_EMPTY) {
        receiver->spi_empty_frames++;
        return;
    }

    receiver->spi_data_frames++;
    receiver->latest_receiver_drops = s_rx_frame.dropped_records;

    /* Poll and update all link/rate counters even when no files are open. */
    if (generation == 0 || generation !=
        __atomic_load_n(&s_collecting_generation, __ATOMIC_ACQUIRE)) return;
    uint64_t started_us;
    portENTER_CRITICAL(&s_session_lock);
    started_us = s_guard.session.started_us;
    portEXIT_CRITICAL(&s_session_lock);
    /* Exclude receiver backlog captured before this session's start boundary. */
    if (receiver->rx_clock_synced && s_rx_frame.collector_callback_us < started_us) return;

    sd_write_record_t record = {
        .generation = generation,
        .receiver_index = (uint8_t)receiver_index,
        .clock_synced = s_rx_frame.clock_synced,
        .sync_age_us = s_rx_frame.clock_sync_age_us,
        .collector_callback_us = s_rx_frame.collector_callback_us,
        .collector_spi_read_us = master_end_us > 0
            ? (uint64_t)master_end_us : 0U,
    };
    memcpy(&record.frame, &s_rx_frame, sizeof(record.frame));
    if (!boot_matches) {
        /* Old queued records can arrive after the collector reboots. Their
         * collector uptime is from the previous boot and must not be joined
         * to a new video recording. Preserve the raw RX/Wi-Fi timestamps. */
        record.clock_synced = 0U;
        record.sync_age_us = 0U;
        record.collector_callback_us = 0U;
        record.frame.clock_synced = 0U;
        record.frame.clock_sync_age_us = 0U;
        record.frame.clock_drift_ppb = 0;
        record.frame.collector_callback_us = 0U;
        record.frame.collector_boot_id = 0U;
    }
    if (xQueueSend(s_sd_write_queue, &record, 0) != pdTRUE) {
        receiver->collector_queue_drops++;
    }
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

static void poll_timer_callback(void *arg)
{
    xTaskNotifyGive((TaskHandle_t)arg);
}

static void spi_reader_task(void *arg)
{
    (void)arg;

    uint32_t previous_data_frames[3] = {0};
    uint32_t previous_transactions[3] = {0};
    TickType_t last_stats = xTaskGetTickCount();

    /* A microsecond timer works even with a 10 ms FreeRTOS tick. Blocking here
     * leaves CPU time for the CSV writer and watchdog-monitored idle tasks. */
    esp_timer_handle_t poll_timer;
    const esp_timer_create_args_t timer_args = {
        .callback = poll_timer_callback,
        .arg = xTaskGetCurrentTaskHandle(),
        .name = "csi_poll",
        .skip_unhandled_events = true,
    };
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &poll_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(poll_timer, RX_POLL_ROUND_PERIOD_US));

    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        for (unsigned i = 0; i < CSI_RX_NODE_COUNT; i++) {
            collect_receiver_frame(i);
        }

        TickType_t now = xTaskGetTickCount();
        TickType_t elapsed = now - last_stats;
        if (elapsed >= pdMS_TO_TICKS(PIPELINE_STATS_PERIOD_MS)) {
            UBaseType_t queued_records = uxQueueMessagesWaiting(
                s_sd_write_queue
            );
            for (unsigned i = 0; i < CSI_RX_NODE_COUNT; i++) {
                receiver_node_t *receiver = &s_receivers[i];
                uint32_t data_rate = calculate_rate_tenths(
                    receiver->spi_data_frames - previous_data_frames[i],
                    elapsed
                );
                uint32_t poll_rate = calculate_rate_tenths(
                    receiver->spi_transactions - previous_transactions[i],
                    elapsed
                );
                __atomic_store_n(&receiver->data_rate_tenths, data_rate,
                                 __ATOMIC_RELAXED);
                __atomic_store_n(&receiver->poll_rate_tenths, poll_rate,
                                 __ATOMIC_RELAXED);
                ESP_LOGI(
                    TAG,
                    "RX%u data=%lu.%lu/s polls=%lu.%lu/s "
                    "writer_queue=%u/%u receiver_drops=%lu "
                    "collector_drops=%lu invalid=%lu clock_sync=%s "
                    "rx_drift=%ldppb",
                    receiver->id,
                    (unsigned long)(data_rate / 10U),
                    (unsigned long)(data_rate % 10U),
                    (unsigned long)(poll_rate / 10U),
                    (unsigned long)(poll_rate % 10U),
                    (unsigned)queued_records,
                    (unsigned)SD_WRITE_QUEUE_LENGTH,
                    (unsigned long)receiver->latest_receiver_drops,
                    (unsigned long)receiver->collector_queue_drops,
                    (unsigned long)receiver->invalid_frames,
                    receiver->rx_clock_synced ? "yes" : "no",
                    (long)receiver->rx_clock_drift_ppb
                );
                previous_data_frames[i] = receiver->spi_data_frames;
                previous_transactions[i] = receiver->spi_transactions;
            }
            last_stats = now;
        }
    }
}

static bool close_session_files(void)
{
    bool ok = true;
    flush_csv_files();
    for (unsigned i = 0; i < CSI_RX_NODE_COUNT; ++i) {
        receiver_node_t *receiver = &s_receivers[i];
        if (receiver->csv_file == NULL) continue;
        if (fclose(receiver->csv_file) != 0) {
            receiver->write_errors++;
            ok = false;
        }
        receiver->csv_file = NULL;
    }
    return ok;
}

static void write_queued_record(const sd_write_record_t *record)
{
    collector_session_t session;
    portENTER_CRITICAL(&s_session_lock);
    session = s_guard.session;
    portEXIT_CRITICAL(&s_session_lock);
    if (record->receiver_index >= CSI_RX_NODE_COUNT ||
        !collector_session_record_belongs(&session, record->generation,
                                          record->collector_spi_read_us)) return;
    receiver_node_t *receiver = &s_receivers[record->receiver_index];
    if (receiver->csv_file == NULL) return;
    if (write_csv_record(receiver, record) == ESP_OK) receiver->received_records++;
    else {
        receiver->write_errors++;
        ESP_LOGE(TAG, "CSV write failed for %s", receiver->csv_path);
    }
}

static void apply_session_control(const collector_control_t *control)
{
    collector_control_result_t result = COLLECTOR_OK;
    if (control->action == COLLECTOR_CONTROL_START) {
        unsigned created = 0;
        for (unsigned i = 0; i < CSI_RX_NODE_COUNT; ++i) {
            receiver_node_t *receiver = &s_receivers[i];
            snprintf(receiver->csv_path, sizeof(receiver->csv_path),
                     SD_MOUNT_POINT "/%s_rx%u.csv", control->name, receiver->id);
        }
#if !CSI_MOCK_SD
        /* Preflight every RX path before creating any of them. */
        for (unsigned i = 0; i < CSI_RX_NODE_COUNT; ++i) {
            struct stat info;
            if (stat(s_receivers[i].csv_path, &info) == 0) {
                result = COLLECTOR_NAME_EXISTS;
                break;
            }
            if (errno != ENOENT) { result = COLLECTOR_IO_ERROR; break; }
        }
#endif
        if (result == COLLECTOR_OK) {
            for (unsigned i = 0; i < CSI_RX_NODE_COUNT; ++i) {
                esp_err_t err = open_receiver_csv(&s_receivers[i]);
                if (s_receivers[i].csv_file != NULL) created = i + 1;
                if (err != ESP_OK) {
                    result = err == ESP_ERR_INVALID_STATE ? COLLECTOR_NAME_EXISTS : COLLECTOR_IO_ERROR;
                    break;
                }
            }
        }
        if (result != COLLECTOR_OK) {
            close_session_files();
#if !CSI_MOCK_SD
            /* Only remove new, unsuccessful session headers, never existing files. */
            for (unsigned i = 0; i < created; ++i) unlink(s_receivers[i].csv_path);
#else
            (void)created;
#endif
        } else {
            for (unsigned i = 0; i < CSI_RX_NODE_COUNT; ++i) {
                s_receivers[i].received_records = 0;
                s_receivers[i].synced_records = 0;
                s_receivers[i].write_errors = 0;
            }
        }
        portENTER_CRITICAL(&s_session_lock);
        collector_session_complete(&s_guard, result, (uint64_t)esp_timer_get_time());
        if (result == COLLECTOR_OK)
            __atomic_store_n(&s_collecting_generation, s_guard.session.generation, __ATOMIC_RELEASE);
        portEXIT_CRITICAL(&s_session_lock);
    } else {
        sd_write_record_t record;
        while (xQueueReceive(s_sd_write_queue, &record, 0) == pdTRUE)
            write_queued_record(&record);
        uint32_t errors = 0;
        for (unsigned i = 0; i < CSI_RX_NODE_COUNT; ++i) errors += s_receivers[i].write_errors;
        bool closed = close_session_files();
        uint32_t errors_after = 0;
        for (unsigned i = 0; i < CSI_RX_NODE_COUNT; ++i) errors_after += s_receivers[i].write_errors;
        result = closed && errors_after == errors && errors == 0 ? COLLECTOR_OK : COLLECTOR_IO_ERROR;
        portENTER_CRITICAL(&s_session_lock);
        collector_session_complete(&s_guard, result, (uint64_t)esp_timer_get_time());
        portEXIT_CRITICAL(&s_session_lock);
    }
    ESP_LOGI(TAG, "Session %s command %u result %u", control->name, control->action, result);
}

static void sd_writer_task(void *arg)
{
    (void)arg;

#if !CSI_MOCK_SD
    ESP_ERROR_CHECK(mount_sd_card());
#endif
    __atomic_store_n(&s_storage_ready, true, __ATOMIC_RELEASE);
    sd_write_record_t record;
    TickType_t last_flush = xTaskGetTickCount();
    TickType_t last_stats = last_flush;
    uint64_t last_csv_bytes = 0U;
    uint64_t csv_work_us = 0U;
    uint64_t sync_work_us = 0U;
    uint32_t max_csv_us = 0U;
    uint32_t max_sync_us = 0U;

    for (;;) {
        collector_control_t control;
        if (xQueueReceive(s_control_queue, &control, 0) == pdTRUE)
            apply_session_control(&control);
        if (xQueueReceive(s_sd_write_queue, &record, pdMS_TO_TICKS(20U)) == pdTRUE) {
            int64_t write_start_us = esp_timer_get_time();
            write_queued_record(&record);
            uint32_t write_us = (uint32_t)(esp_timer_get_time() - write_start_us);
            csv_work_us += write_us;
            if (write_us > max_csv_us) max_csv_us = write_us;
        }

        TickType_t now = xTaskGetTickCount();
        if ((now - last_flush) >= pdMS_TO_TICKS(CSV_FLUSH_PERIOD_MS)) {
            int64_t sync_start_us = esp_timer_get_time();
            flush_csv_files();
            uint32_t sync_us =
                (uint32_t)(esp_timer_get_time() - sync_start_us);
            sync_work_us += sync_us;
            if (sync_us > max_sync_us) {
                max_sync_us = sync_us;
            }
            last_flush = xTaskGetTickCount();
            now = last_flush;
        }
        if ((now - last_stats) >= pdMS_TO_TICKS(PIPELINE_STATS_PERIOD_MS)) {
            uint32_t elapsed_ms = (uint32_t)pdTICKS_TO_MS(now - last_stats);
            uint64_t bytes_delta = s_csv_bytes_written - last_csv_bytes;
            ESP_LOGI(TAG,
                "SD writer bytes=%llu/s csv_work=%llums sync_work=%llums "
                "max_row=%luus max_sync=%luus queue=%u/%u",
                (unsigned long long)(elapsed_ms > 0U
                    ? bytes_delta * 1000U / elapsed_ms : 0U),
                (unsigned long long)(csv_work_us / 1000U),
                (unsigned long long)(sync_work_us / 1000U),
                (unsigned long)max_csv_us,
                (unsigned long)max_sync_us,
                (unsigned)uxQueueMessagesWaiting(s_sd_write_queue),
                (unsigned)SD_WRITE_QUEUE_LENGTH);
            for (unsigned i = 0; i < CSI_RX_NODE_COUNT; i++) {
                receiver_node_t *receiver = &s_receivers[i];
#if CSI_MOCK_SD
                ESP_LOGI(TAG,
                    "RX%u storage=MOCK records=%lu bytes=%llu writes=%lu "
                    "flushes=%lu write_errors=%lu (discarded, NOT saved)",
                    receiver->id, (unsigned long)receiver->received_records,
                    (unsigned long long)receiver->mock_bytes,
                    (unsigned long)receiver->mock_writes,
                    (unsigned long)receiver->mock_flushes,
                    (unsigned long)receiver->write_errors);
#else
                ESP_LOGI(TAG, "RX%u storage=SD records=%lu synced=%lu write_errors=%lu",
                    receiver->id, (unsigned long)receiver->received_records,
                    (unsigned long)receiver->synced_records,
                    (unsigned long)receiver->write_errors);
#endif
            }
            last_csv_bytes = s_csv_bytes_written;
            csv_work_us = 0U;
            sync_work_us = 0U;
            max_csv_us = 0U;
            max_sync_us = 0U;
            last_stats = now;
        }
    }
}

static void read_collector_status(collector_status_t *status)
{
    portENTER_CRITICAL(&s_session_lock);
    status->session = s_guard.session;
    status->files_busy = s_guard.files_reserved;
    status->file_manager_supported = __atomic_load_n(&s_file_manager_supported, __ATOMIC_ACQUIRE);
    portEXIT_CRITICAL(&s_session_lock);
    status->writer_queue_capacity = SD_WRITE_QUEUE_LENGTH;
    status->receiver_count = CSI_RX_NODE_COUNT;
    status->mock_storage = CSI_MOCK_SD != 0;
    status->storage_ready = __atomic_load_n(&s_storage_ready, __ATOMIC_RELAXED);
    if (s_sd_write_queue != NULL) {
        status->writer_queue_depth = (uint16_t)uxQueueMessagesWaiting(s_sd_write_queue);
    }
    uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
    for (unsigned i = 0; i < CSI_RX_NODE_COUNT; i++) {
        const receiver_node_t *receiver = &s_receivers[i];
        collector_rx_status_t *rx = &status->rx[i];
        rx->id = (uint8_t)receiver->id;
        uint32_t last_ms = __atomic_load_n(&receiver->last_valid_ms, __ATOMIC_RELAXED);
        rx->last_valid_age_ms = last_ms == 0 ? UINT32_MAX : now_ms - last_ms;
        rx->link_valid = last_ms != 0 && rx->last_valid_age_ms < 3000U;
        rx->data_rate_tenths = __atomic_load_n(&receiver->data_rate_tenths,
                                                __ATOMIC_RELAXED);
        rx->poll_rate_tenths = __atomic_load_n(&receiver->poll_rate_tenths,
                                                __ATOMIC_RELAXED);
        rx->records_written = __atomic_load_n(&receiver->received_records,
                                               __ATOMIC_RELAXED);
        rx->records_synced = __atomic_load_n(&receiver->synced_records,
                                              __ATOMIC_RELAXED);
        rx->receiver_drops = __atomic_load_n(&receiver->latest_receiver_drops,
                                              __ATOMIC_RELAXED);
        rx->collector_drops = __atomic_load_n(&receiver->collector_queue_drops,
                                               __ATOMIC_RELAXED);
        rx->invalid_frames = __atomic_load_n(&receiver->invalid_frames,
                                              __ATOMIC_RELAXED);
        rx->write_errors = __atomic_load_n(&receiver->write_errors,
                                           __ATOMIC_RELAXED);
    }
}

void app_main(void)
{
    ESP_ERROR_CHECK(validate_receiver_pins());
    init_sd_write_queue();
    s_control_queue = xQueueCreate(1, sizeof(collector_control_t));
    ESP_ERROR_CHECK(s_control_queue != NULL ? ESP_OK : ESP_ERR_NO_MEM);
    collector_net_start(read_collector_status, request_session_control);
    esp_err_t files_result = collector_files_start(reserve_sd_files, release_sd_files);
    __atomic_store_n(&s_file_manager_supported, files_result == ESP_OK, __ATOMIC_RELEASE);
    if (files_result != ESP_OK)
        ESP_LOGE(TAG, "SD file service unavailable: %s; collector monitoring remains active", esp_err_to_name(files_result));
#if CSI_MOCK_SD
    ESP_LOGW(TAG, "CSI_MOCK_SD=1: SD hardware disabled; CSV data is discarded, NOT saved");
#if CSI_MOCK_CSV_SAMPLE_EVERY > 0
    printf("MOCK_HEADER,");
    ESP_ERROR_CHECK(write_csv_header(stdout));
#endif
#else
    ESP_LOGI(TAG, "CSI_MOCK_SD=0: real SD storage required");
    /* ESP32's two SPI buses share DMA reset hardware. Initialize SD first,
     * then RX, while neither bus is transferring. Mounting stays in the
     * writer task so a missing card cannot block receiver monitoring. */
    ESP_ERROR_CHECK(init_sd_spi_bus());
#endif
    ESP_ERROR_CHECK(init_receiver_spi_bus());

    ESP_LOGI(
        TAG,
        "Monitoring %u CSI receiver(s) at %lu Hz SPI; "
        "SD queue=%u records",
        (unsigned)CSI_RX_NODE_COUNT,
        (unsigned long)RX_SPI_CLOCK_HZ,
        (unsigned)SD_WRITE_QUEUE_LENGTH
    );

    BaseType_t task_created = xTaskCreate(
        sd_writer_task,
        "csi_sd_writer",
        SD_WRITER_TASK_STACK_SIZE,
        NULL,
        SD_WRITER_TASK_PRIORITY,
        NULL
    );
    ESP_ERROR_CHECK(task_created == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);

    task_created = xTaskCreate(
        spi_reader_task,
        "csi_spi_reader",
        SPI_READER_TASK_STACK_SIZE,
        NULL,
        SPI_READER_TASK_PRIORITY,
        NULL
    );
    ESP_ERROR_CHECK(task_created == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
}
