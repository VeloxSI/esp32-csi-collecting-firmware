#pragma once

#include <stddef.h>
#include <stdint.h>
#include <sys/types.h>

#define COLLECTOR_DOWNLOAD_BLOCK_SIZE 8192U
#define COLLECTOR_DOWNLOAD_WORK_BUDGET_US UINT64_C(50000)

typedef struct {
    void *context;
    ssize_t (*read)(void *context, char *buffer, size_t capacity);
    int (*send)(void *context, const char *buffer, size_t length);
    uint64_t (*now_us)(void *context);
    void (*pause)(void *context);
} collector_download_io_t;

typedef enum {
    COLLECTOR_DOWNLOAD_OK,
    COLLECTOR_DOWNLOAD_READ_ERROR,
    COLLECTOR_DOWNLOAD_SEND_ERROR,
    COLLECTOR_DOWNLOAD_INVALID_IO,
} collector_download_result_t;

/* Allocation-free copy. Short reads are data, not EOF. Yield by elapsed time
 * rather than by block count so fast downloads still let idle tasks run. */
collector_download_result_t collector_download_copy(const collector_download_io_t *io,
    char *buffer, size_t capacity, uint64_t *bytes_sent);
