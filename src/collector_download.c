#include "collector_download.h"

#include <errno.h>

collector_download_result_t collector_download_copy(const collector_download_io_t *io,
    char *buffer, size_t capacity, uint64_t *bytes_sent)
{
    if (bytes_sent) *bytes_sent = 0;
    if (!io || !buffer || !capacity || !io->read || !io->send || !io->now_us || !io->pause)
        return COLLECTOR_DOWNLOAD_INVALID_IO;
    uint64_t last_pause_us = io->now_us(io->context);
    for (;;) {
        ssize_t length;
        do { length = io->read(io->context, buffer, capacity); }
        while (length < 0 && errno == EINTR);
        if (length < 0 || (size_t)length > capacity) return COLLECTOR_DOWNLOAD_READ_ERROR;
        if (length == 0) return COLLECTOR_DOWNLOAD_OK;
        if (io->send(io->context, buffer, (size_t)length) != 0)
            return COLLECTOR_DOWNLOAD_SEND_ERROR;
        if (bytes_sent) *bytes_sent += (uint64_t)length;
        uint64_t now_us = io->now_us(io->context);
        if (now_us - last_pause_us >= COLLECTOR_DOWNLOAD_WORK_BUDGET_US) {
            io->pause(io->context);
            last_pause_us = io->now_us(io->context);
        }
    }
}
