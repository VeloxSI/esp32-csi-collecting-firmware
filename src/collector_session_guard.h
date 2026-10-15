#pragma once
#include "collector_net.h"
#include <stddef.h>

#define COLLECTOR_COMMAND_HISTORY 8

typedef struct {
    collector_control_t control;
    uint8_t result;
    bool valid;
} collector_command_cache_t;

typedef struct {
    collector_session_t session;
    bool files_reserved;
    collector_command_cache_t history[COLLECTOR_COMMAND_HISTORY];
    size_t next;
} collector_session_guard_t;

/* Caller serializes access. This module has no filesystem or RTOS dependencies. */
collector_control_result_t collector_session_admit(collector_session_guard_t *guard,
    const collector_control_t *control, bool storage_ready, uint64_t now_us, bool *enqueue);
void collector_session_complete(collector_session_guard_t *guard,
    collector_control_result_t result, uint64_t now_us);

bool collector_session_record_belongs(const collector_session_t *session,
    uint32_t generation, uint64_t spi_read_us);

/* Caller uses the same lock as session admission. A lease blocks Start until released. */
bool collector_session_reserve_files(collector_session_guard_t *guard);
void collector_session_release_files(collector_session_guard_t *guard);
