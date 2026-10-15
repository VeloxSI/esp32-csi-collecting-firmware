#include "collector_session_guard.h"
#include <string.h>

static bool valid_name(const char *name)
{
    size_t length = strnlen(name, COLLECTOR_SESSION_NAME_SIZE);
    if (length == 0 || length == COLLECTOR_SESSION_NAME_SIZE) return false;
    for (size_t i = 0; i < length; ++i) {
        char c = name[i];
        if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
              (c >= '0' && c <= '9') || c == '_' || c == '-')) return false;
    }
    return true;
}

collector_control_result_t collector_session_admit(collector_session_guard_t *guard,
    const collector_control_t *control, bool storage_ready, uint64_t now_us, bool *enqueue)
{
    *enqueue = false;
    if (!valid_name(control->name) || control->command_id == 0 ||
        (control->action != COLLECTOR_CONTROL_START && control->action != COLLECTOR_CONTROL_STOP))
        return COLLECTOR_BAD_NAME;
    for (size_t i = 0; i < COLLECTOR_COMMAND_HISTORY; ++i) {
        const collector_command_cache_t *cache = &guard->history[i];
        if (!cache->valid || cache->control.command_id != control->command_id) continue;
        return cache->control.action == control->action &&
            cache->control.generation == control->generation &&
            strcmp(cache->control.name, control->name) == 0
                ? cache->result : COLLECTOR_WRONG_SESSION;
    }
    collector_session_t *session = &guard->session;
    if (session->state == COLLECTOR_STARTING || session->state == COLLECTOR_STOPPING)
        return COLLECTOR_BUSY;
    if (control->action == COLLECTOR_CONTROL_START) {
        if (guard->files_reserved) return COLLECTOR_BUSY;
        if (session->state == COLLECTOR_ACTIVE) return COLLECTOR_BUSY;
        if (!storage_ready) return COLLECTOR_STORAGE_UNAVAILABLE;
        if (control->generation != 0) return COLLECTOR_WRONG_SESSION;
        session->state = COLLECTOR_STARTING;
        memcpy(session->name, control->name, sizeof(session->name));
        session->started_us = session->stopped_us = 0;
    } else {
        if (control->generation != session->generation || strcmp(control->name, session->name) != 0)
            return COLLECTOR_WRONG_SESSION;
        if (session->state == COLLECTOR_IDLE || session->state == COLLECTOR_ERROR)
            return session->result == COLLECTOR_IO_ERROR ? COLLECTOR_IO_ERROR : COLLECTOR_OK;
        session->state = COLLECTOR_STOPPING;
        session->stopped_us = now_us;
    }
    session->command_id = control->command_id;
    session->result = COLLECTOR_PENDING;
    guard->history[guard->next] = (collector_command_cache_t){
        .control = *control, .result = COLLECTOR_PENDING, .valid = true
    };
    guard->next = (guard->next + 1) % COLLECTOR_COMMAND_HISTORY;
    *enqueue = true;
    return COLLECTOR_PENDING;
}

void collector_session_complete(collector_session_guard_t *guard,
    collector_control_result_t result, uint64_t now_us)
{
    collector_session_t *session = &guard->session;
    if (result != COLLECTOR_OK) session->state = COLLECTOR_ERROR;
    else if (session->state == COLLECTOR_STARTING) {
        if (++session->generation == 0) ++session->generation;
        session->started_us = now_us;
        session->state = COLLECTOR_ACTIVE;
    } else session->state = COLLECTOR_IDLE;
    session->result = result;
    for (size_t i = 0; i < COLLECTOR_COMMAND_HISTORY; ++i) {
        if (guard->history[i].valid && guard->history[i].control.command_id == session->command_id)
            guard->history[i].result = result;
    }
}

bool collector_session_record_belongs(const collector_session_t *session,
    uint32_t generation, uint64_t spi_read_us)
{
    return generation != 0 && generation == session->generation &&
        session->started_us != 0 && spi_read_us >= session->started_us &&
        (session->stopped_us == 0 || spi_read_us <= session->stopped_us);
}

bool collector_session_reserve_files(collector_session_guard_t *guard)
{
    if (guard->files_reserved || (guard->session.state != COLLECTOR_IDLE &&
                                  guard->session.state != COLLECTOR_ERROR)) return false;
    guard->files_reserved = true;
    return true;
}

void collector_session_release_files(collector_session_guard_t *guard)
{
    guard->files_reserved = false;
}
