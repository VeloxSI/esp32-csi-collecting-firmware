#pragma once

#include "esp_err.h"

typedef enum {
    COLLECTOR_FILES_READY,
    COLLECTOR_FILES_BUSY,
    COLLECTOR_FILES_UNAVAILABLE,
} collector_files_access_t;

/* reserve must atomically refuse ACTIVE/STARTING/STOPPING or unavailable storage.
 * A successful reservation excludes session Start until release is called.
 * Both callbacks run without any filesystem work and must be thread safe. */
typedef collector_files_access_t (*collector_files_reserve_t)(void);
typedef void (*collector_files_release_t)(void);

/* Starts an independent low-priority HTTP task, port 80. The UDP clock task and
 * receiver polling remain independent. No filesystem work is done at startup. */
esp_err_t collector_files_start(collector_files_reserve_t reserve,
    collector_files_release_t release);
