#pragma once

#include <stdbool.h>
#include <stdint.h>

#define COLLECTOR_NET_PORT 47777
#define COLLECTOR_NET_RX_SLOTS 3
#define COLLECTOR_SESSION_NAME_SIZE 64
#define COLLECTOR_CONTROL_START 4
#define COLLECTOR_CONTROL_STOP 5

typedef enum {
    COLLECTOR_IDLE, COLLECTOR_STARTING, COLLECTOR_ACTIVE,
    COLLECTOR_STOPPING, COLLECTOR_ERROR
} collector_session_state_t;

typedef enum {
    COLLECTOR_OK, COLLECTOR_PENDING, COLLECTOR_BUSY, COLLECTOR_BAD_NAME,
    COLLECTOR_STORAGE_UNAVAILABLE, COLLECTOR_NAME_EXISTS, COLLECTOR_IO_ERROR,
    COLLECTOR_WRONG_SESSION, COLLECTOR_WRONG_BOOT
} collector_control_result_t;

typedef struct {
    uint8_t action;
    uint32_t command_id;
    uint32_t generation;
    char name[COLLECTOR_SESSION_NAME_SIZE];
} collector_control_t;

typedef struct {
    uint8_t state;
    uint8_t result;
    uint32_t generation;
    uint32_t command_id;
    uint64_t started_us;
    uint64_t stopped_us;
    char name[COLLECTOR_SESSION_NAME_SIZE];
} collector_session_t;

typedef struct {
    uint8_t id;
    bool link_valid;
    uint32_t data_rate_tenths;
    uint32_t poll_rate_tenths;
    uint32_t records_written;
    uint32_t records_synced;
    uint32_t receiver_drops;
    uint32_t collector_drops;
    uint32_t invalid_frames;
    uint32_t write_errors;
    uint32_t last_valid_age_ms;
} collector_rx_status_t;

typedef struct {
    uint8_t receiver_count;
    bool mock_storage;
    bool storage_ready;
    bool files_busy;
    bool file_manager_supported;
    uint16_t writer_queue_depth;
    uint16_t writer_queue_capacity;
    collector_session_t session;
    collector_rx_status_t rx[COLLECTOR_NET_RX_SLOTS];
} collector_status_t;

typedef void (*collector_status_reader_t)(collector_status_t *status);
typedef collector_control_result_t (*collector_controller_t)(const collector_control_t *control);

void collector_net_start(collector_status_reader_t read_status, collector_controller_t control);
uint64_t collector_net_boot_id(void);
