#ifndef CSI_SPI_PROTOCOL_H
#define CSI_SPI_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>

#define CSI_SPI_FRAME_MAGIC UINT32_C(0x31495343)
#define CSI_SPI_PROTOCOL_VERSION 3U
#define CSI_SPI_MAX_CSI_DATA_LEN 612U
#define CSI_SPI_FRAME_SIZE_BYTES 732U
#define CSI_SPI_CLOCK_COMMAND_MAGIC UINT32_C(0x334b4c43)
#define CSI_SPI_FRAME_EMPTY 0U
#define CSI_SPI_FRAME_DATA 1U

/*
 * Fixed-size wire format shared by every CSI receiver and the SD collector.
 * All devices are ESP32s and therefore use the same little-endian byte order.
 */
typedef struct __attribute__((packed, aligned(4))) {
    uint32_t magic;
    uint16_t protocol_version;
    uint16_t frame_size;
    uint32_t record_number;
    uint32_t dropped_records;
    uint32_t tx_sequence;
    uint32_t timestamp_us;
    /* esp_timer domain of the RX CSI callback, before SPI queueing. */
    uint64_t rx_callback_us;
    /* Estimate made by the RX at the CSI callback, in collector uptime. */
    uint64_t collector_callback_us;
    uint64_t collector_boot_id;
    uint32_t clock_sync_age_us;
    int32_t clock_drift_ppb;
    uint8_t clock_synced;
    uint8_t clock_reserved[3];
    /* End of the previous complete SPI transfer, measured by the RX ISR. */
    uint64_t previous_spi_end_rx_us;
    uint32_t spi_transfer_sequence;
    uint32_t previous_spi_transfer_sequence;
    uint16_t rx_sequence;
    uint16_t csi_len;
    uint16_t signal_length;
    int8_t rssi;
    int8_t noise_floor;
    uint8_t source_mac[6];
    uint8_t destination_mac[6];
    uint8_t rate;
    uint8_t signal_mode;
    uint8_t channel_bandwidth;
    uint8_t mcs;
    uint8_t smoothing;
    uint8_t not_sounding;
    uint8_t aggregation;
    uint8_t stbc;
    uint8_t fec_coding;
    uint8_t short_guard_interval;
    uint8_t ampdu_count;
    uint8_t channel;
    uint8_t secondary_channel;
    uint8_t antenna;
    uint8_t rx_state;
    uint8_t first_word_invalid;
    uint8_t has_tx_sequence;
    uint8_t frame_type;
    uint8_t reserved[2];
    int8_t csi_data[CSI_SPI_MAX_CSI_DATA_LEN];
    uint32_t crc32;
} csi_spi_frame_t;

/* Sent on MOSI alongside each full-size receiver frame. The time and sequence
 * refer to the previous transfer, whose end each board timestamped locally. */
typedef struct __attribute__((packed, aligned(4))) {
    uint32_t magic;
    uint16_t protocol_version;
    uint16_t command_size;
    uint64_t collector_boot_id;
    uint32_t previous_spi_transfer_sequence;
    uint64_t previous_spi_end_collector_us;
    uint32_t crc32;
} csi_spi_clock_command_t;

_Static_assert(
    sizeof(csi_spi_frame_t) == CSI_SPI_FRAME_SIZE_BYTES,
    "Unexpected CSI SPI frame size"
);
_Static_assert(sizeof(csi_spi_clock_command_t) == 32U,
               "Unexpected clock command size");

static inline uint32_t csi_spi_crc32_bytes(const void *data, size_t length)
{
    const uint8_t *bytes = (const uint8_t *)data;
    uint32_t crc = UINT32_C(0xffffffff);

    for (size_t i = 0; i < length; i++) {
        crc ^= bytes[i];
        for (unsigned bit = 0; bit < 8U; bit++) {
            const uint32_t mask = 0U - (crc & 1U);
            crc = (crc >> 1U) ^ (UINT32_C(0xedb88320) & mask);
        }
    }

    return ~crc;
}

static inline uint32_t csi_spi_frame_crc32(const csi_spi_frame_t *frame)
{
    return csi_spi_crc32_bytes(frame, offsetof(csi_spi_frame_t, crc32));
}

static inline uint32_t csi_spi_clock_command_crc32(
    const csi_spi_clock_command_t *command
)
{
    return csi_spi_crc32_bytes(command,
                               offsetof(csi_spi_clock_command_t, crc32));
}

#endif
