/* SD management is permitted only under a reservation granted by the collector.
 * FAT has no symlinks. Host tests also reject symlinks in every path component.
 * HTTP handlers are serialized by ESP-IDF's server task; the lease timer uses a
 * mutex and cannot release the reservation while a handler is accessing SD. */
#include <ctype.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/stat.h>
#include <unistd.h>

#include "collector_download.h"

#define FILES_PATH_LIMIT 512
#define FILES_BODY_LIMIT 1536
#define FILES_PAGE_LIMIT 40
#define FILES_CHUNK_SIZE COLLECTOR_DOWNLOAD_BLOCK_SIZE
#ifndef FILES_MOUNT_POINT
#define FILES_MOUNT_POINT "/sdcard"
#endif
#define FILES_FULL_LIMIT (FILES_PATH_LIMIT + sizeof(FILES_MOUNT_POINT))

/* Reject aliases/traversal and invalid FAT names, while preserving UTF-8. */
static bool valid_utf8(const char *text)
{
    const unsigned char *p = (const unsigned char *)text;
    while (*p) {
        unsigned char c = *p++;
        if (c < 0x80) continue;
        uint32_t code; unsigned extra;
        if (c >= 0xc2 && c <= 0xdf) { code = c & 0x1f; extra = 1; }
        else if (c >= 0xe0 && c <= 0xef) { code = c & 0x0f; extra = 2; }
        else if (c >= 0xf0 && c <= 0xf4) { code = c & 7; extra = 3; }
        else return false;
        for (unsigned i = 0; i < extra; ++i) {
            if ((*p & 0xc0) != 0x80) return false;
            code = (code << 6) | (*p++ & 0x3f);
        }
        if ((extra == 1 && code < 0x80) || (extra == 2 && code < 0x800) ||
            (extra == 3 && code < 0x10000) || code > 0x10ffff ||
            (code >= 0xd800 && code <= 0xdfff)) return false;
    }
    return true;
}

static bool valid_path(const char *path)
{
    size_t length = strnlen(path, FILES_PATH_LIMIT + 1);
    if (length == 0 || length > FILES_PATH_LIMIT || path[0] != '/' || !valid_utf8(path))
        return false;
    if (length == 1) return true;
    const char *component = path + 1;
    for (const char *p = component;; ++p) {
        unsigned char c = (unsigned char)*p;
        if (c && c != '/') {
            if (c < 32 || c == 127 || strchr("\\:*?\"<>|", c)) return false;
            continue;
        }
        size_t n = (size_t)(p - component);
        if (n == 0 || n > 255 || (n == 1 && component[0] == '.') ||
            (n == 2 && component[0] == '.' && component[1] == '.') ||
            component[n - 1] == '.' || component[n - 1] == ' ') return false;
        if (!c) return true;
        component = p + 1;
    }
}

static int checked_stat(const char *path, struct stat *info)
{
#ifdef ESP_PLATFORM
    /* ESP-IDF's FAT VFS exposes stat but not lstat. FAT stores no symlinks. */
    return stat(path, info);
#else
    if (lstat(path, info) != 0) return -1;
    if (S_ISLNK(info->st_mode)) { errno = EACCES; return -1; }
    return 0;
#endif
}

static int resolve_path(const char *path, char *full, bool missing_leaf)
{
    if (!valid_path(path)) { errno = EINVAL; return -1; }
    snprintf(full, FILES_FULL_LIMIT, "%s%s", FILES_MOUNT_POINT, strcmp(path, "/") ? path : "");
    /* Validate intermediate components too, so host tests cannot follow links. */
    size_t start = strlen(FILES_MOUNT_POINT);
    struct stat info;
    for (size_t i = start;; ++i) {
        if (full[i] != '/' && full[i] != '\0') continue;
        char saved = full[i]; full[i] = '\0';
        int result = checked_stat(full, &info); full[i] = saved;
        if (result != 0) {
            if (!saved && missing_leaf && errno == ENOENT) return 0;
            return -1;
        }
        if (saved && !S_ISDIR(info.st_mode)) { errno = ENOTDIR; return -1; }
        if (!saved) return 0;
    }
}

static int append_child(char *full, const char *name)
{
    size_t n = strlen(full), child = strlen(name);
    if (n + 1 + child >= FILES_FULL_LIMIT) { errno = ENAMETOOLONG; return -1; }
    full[n] = '/'; memcpy(full + n + 1, name, child + 1);
    const char *relative = full + strlen(FILES_MOUNT_POINT);
    if (!valid_path(relative)) { full[n] = '\0'; errno = EINVAL; return -1; }
    return 0;
}

#ifndef COLLECTOR_FILES_HOST_TEST
#include "collector_files.h"
#include "collector_net.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "lwip/sockets.h"
static void yield_filesystem(void) { vTaskDelay(1); }
#else
static void yield_filesystem(void) { }
#endif

/* Iterative postorder traversal uses one directory descriptor and one path.
 * Reopening a parent avoids an unbounded recursion stack or descriptor stack.
 * On an error we stop and report it; successful removals remain removed. */
static int remove_tree(char *full, bool preserve_root)
{
    size_t boundary = strlen(full);
    for (;;) {
        struct stat info;
        if (checked_stat(full, &info) != 0) return -1;
        if (S_ISDIR(info.st_mode)) {
            DIR *dir = opendir(full);
            if (!dir) return -1;
            struct dirent *entry; bool found = false;
            errno = 0;
            while ((entry = readdir(dir))) {
                if (!strcmp(entry->d_name, ".") || !strcmp(entry->d_name, "..")) continue;
                if (append_child(full, entry->d_name) != 0) {
                    int saved = errno; closedir(dir); errno = saved; return -1;
                }
                found = true; break;
            }
            int saved = errno;
            if (closedir(dir) != 0 && !saved) saved = errno;
            if (saved) { errno = saved; return -1; }
            if (found) { yield_filesystem(); continue; }
            if (strlen(full) == boundary && preserve_root) return 0;
            if (rmdir(full) != 0) return -1;
        } else {
            if (!S_ISREG(info.st_mode)) { errno = EACCES; return -1; }
            if (unlink(full) != 0) return -1;
        }
        if (strlen(full) == boundary) return 0;
        char *separator = strrchr(full, '/');
        if (!separator || (size_t)(separator - full) < boundary) { errno = EINVAL; return -1; }
        *separator = '\0'; yield_filesystem();
    }
}

static int hex_digit(unsigned char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static bool decode_query_value(const char *start, size_t length, char *out, size_t capacity)
{
    size_t n = 0;
    for (size_t i = 0; i < length; ++i) {
        unsigned char c = (unsigned char)start[i];
        if (c == '%') {
            if (i + 2 >= length) return false;
            int hi = hex_digit(start[i + 1]), lo = hex_digit(start[i + 2]);
            if (hi < 0 || lo < 0) return false;
            c = (unsigned char)((hi << 4) | lo); i += 2;
        } else if (c == '+') c = ' ';
        if (!c || n + 1 >= capacity) return false;
        out[n++] = (char)c;
    }
    out[n] = '\0'; return valid_utf8(out);
}

static void json_space(char **cursor)
{
    while (**cursor == ' ' || **cursor == '\t' || **cursor == '\r' || **cursor == '\n') ++*cursor;
}

static bool json_codepoint(char **cursor, uint32_t *code)
{
    *code = 0;
    for (unsigned i = 0; i < 4; ++i) {
        int value = hex_digit((unsigned char)**cursor);
        if (value < 0) return false;
        *code = (*code << 4) | value; ++*cursor;
    }
    return true;
}

/* Decode strings in place. Only string-valued object fields are accepted by
 * these endpoints, with a maximum of three fields and no duplicate keys. */
static bool json_string(char **cursor, char **value)
{
    if (*(*cursor)++ != '"') return false;
    char *out = *cursor; *value = out;
    while (**cursor && **cursor != '"') {
        unsigned char c = (unsigned char)*(*cursor)++;
        if (c < 32) return false;
        if (c != '\\') { *out++ = (char)c; continue; }
        c = (unsigned char)*(*cursor)++;
        if (!c) return false;
        switch (c) {
        case '"': case '\\': case '/': *out++ = (char)c; break;
        case 'b': *out++ = '\b'; break;
        case 'f': *out++ = '\f'; break;
        case 'n': *out++ = '\n'; break;
        case 'r': *out++ = '\r'; break;
        case 't': *out++ = '\t'; break;
        case 'u': {
            uint32_t code;
            if (!json_codepoint(cursor, &code) || code == 0) return false;
            if (code >= 0xd800 && code <= 0xdbff) {
                if ((*cursor)[0] != '\\' || (*cursor)[1] != 'u') return false;
                *cursor += 2; uint32_t low;
                if (!json_codepoint(cursor, &low) || low < 0xdc00 || low > 0xdfff) return false;
                code = 0x10000 + ((code - 0xd800) << 10) + low - 0xdc00;
            } else if (code >= 0xdc00 && code <= 0xdfff) return false;
            if (code < 0x80) *out++ = (char)code;
            else if (code < 0x800) {
                *out++ = (char)(0xc0 | code >> 6); *out++ = (char)(0x80 | (code & 63));
            } else if (code < 0x10000) {
                *out++ = (char)(0xe0 | code >> 12); *out++ = (char)(0x80 | ((code >> 6) & 63));
                *out++ = (char)(0x80 | (code & 63));
            } else {
                *out++ = (char)(0xf0 | code >> 18); *out++ = (char)(0x80 | ((code >> 12) & 63));
                *out++ = (char)(0x80 | ((code >> 6) & 63)); *out++ = (char)(0x80 | (code & 63));
            }
            break;
        }
        default: return false;
        }
    }
    if (**cursor != '"') return false;
    ++*cursor; *out = '\0'; return valid_utf8(*value);
}

typedef struct { char *key[3]; char *value[3]; size_t count; } json_fields_t;

static bool parse_json_fields(char *body, json_fields_t *fields)
{
    *fields = (json_fields_t){0}; char *cursor = body; json_space(&cursor);
    if (*cursor++ != '{') return false;
    json_space(&cursor);
    if (*cursor == '}') { ++cursor; json_space(&cursor); return !*cursor; }
    for (;;) {
        size_t i = fields->count;
        if (i == 3 || !json_string(&cursor, &fields->key[i])) return false;
        for (size_t j = 0; j < i; ++j)
            if (!strcmp(fields->key[j], fields->key[i])) return false;
        json_space(&cursor); if (*cursor++ != ':') return false;
        json_space(&cursor); if (!json_string(&cursor, &fields->value[i])) return false;
        ++fields->count; json_space(&cursor);
        if (*cursor == '}') { ++cursor; json_space(&cursor); return !*cursor; }
        if (*cursor++ != ',') return false;
        json_space(&cursor);
    }
}

static const char *json_field(const json_fields_t *fields, const char *name)
{
    for (size_t i = 0; i < fields->count; ++i)
        if (!strcmp(fields->key[i], name)) return fields->value[i];
    return NULL;
}

#ifndef COLLECTOR_FILES_HOST_TEST
#define FILES_LEASE_US (60LL * 1000000)
static const char *TAG = "collector_files";
static collector_files_reserve_t s_reserve;
static collector_files_release_t s_release;
static SemaphoreHandle_t s_lease_mutex;
static StaticSemaphore_t s_lease_mutex_storage;
static char s_token[33];
static char s_boot[17];
static int64_t s_expires_us;
static unsigned s_active;
static bool s_leased;
static httpd_handle_t s_server;
static esp_timer_handle_t s_expiry_timer;
/* One server task uses this workspace; storage does not scale with SD size. */
static struct {
    char body[FILES_BODY_LIMIT + 1];
    char query[FILES_PATH_LIMIT * 3 + 96];
    char full[2][FILES_FULL_LIMIT];
    char path[FILES_PATH_LIMIT + 1];
    char chunk[FILES_CHUNK_SIZE] __attribute__((aligned(4)));
} s_work;

static void expire_locked(void)
{
    if (s_leased && !s_active && esp_timer_get_time() >= s_expires_us) {
        s_leased = false; s_token[0] = '\0'; s_release();
    }
}

static void lease_expiry(void *unused)
{
    (void)unused;
    if (xSemaphoreTake(s_lease_mutex, 0) != pdTRUE) return;
    expire_locked(); xSemaphoreGive(s_lease_mutex);
}

static esp_err_t api_error(httpd_req_t *req, const char *status, const char *code, const char *message)
{
    char body[256];
    snprintf(body, sizeof(body), "{\"error\":\"%s\",\"message\":\"%s\"}", code, message);
    httpd_resp_set_status(req, status); httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_sendstr(req, body);
}

static esp_err_t filesystem_error(httpd_req_t *req)
{
    switch (errno) {
    case ENOENT: case ENOTDIR: return api_error(req, "404 Not Found", "not_found", "This item no longer exists. Refresh the folder.");
    case EEXIST: return api_error(req, "409 Conflict", "exists", "An item with this name already exists.");
    case EINVAL: case ENAMETOOLONG: case EACCES:
        return api_error(req, "400 Bad Request", "bad_path", "Use an SD path without invalid names or linked folders.");
    default: return api_error(req, "500 Internal Server Error", "io_error", "SD operation failed. Some items may already have changed. Check the card and refresh.");
    }
}

static bool check_boot(httpd_req_t *req)
{
    char boot[17];
    if (httpd_req_get_hdr_value_str(req, "X-Collector-Boot", boot, sizeof(boot)) != ESP_OK ||
        strcasecmp(boot, s_boot)) {
        api_error(req, "403 Forbidden", "wrong_boot", "Collector restarted. Reconnect before managing SD files.");
        return false;
    }
    return true;
}

static bool token_matches(const char *token)
{
    unsigned difference = 0;
    if (strlen(token) != 32) return false;
    for (unsigned i = 0; i < 32; ++i) difference |= (unsigned char)token[i] ^ (unsigned char)s_token[i];
    return difference == 0;
}

static bool request_begin(httpd_req_t *req)
{
    if (!check_boot(req)) return false;
    char token[33];
    bool supplied = httpd_req_get_hdr_value_str(req, "X-SD-Token", token, sizeof(token)) == ESP_OK;
    xSemaphoreTake(s_lease_mutex, portMAX_DELAY); expire_locked();
    const char *code = NULL;
    if (!s_leased) code = "lease_required";
    else if (!supplied || !token_matches(token)) code = "lease_invalid";
    else { ++s_active; s_expires_us = esp_timer_get_time() + FILES_LEASE_US; }
    xSemaphoreGive(s_lease_mutex);
    if (!code) return true;
    api_error(req, !strcmp(code, "lease_required") ? "401 Unauthorized" : "403 Forbidden", code,
        "SD access expired. Reopen the SD card screen.");
    return false;
}

static void request_end(void)
{
    xSemaphoreTake(s_lease_mutex, portMAX_DELAY);
    if (s_active) --s_active;
    s_expires_us = esp_timer_get_time() + FILES_LEASE_US;
    xSemaphoreGive(s_lease_mutex);
}

static esp_err_t lease_post(httpd_req_t *req)
{
    if (!check_boot(req)) return ESP_OK;
    char token[33];
    bool supplied = httpd_req_get_hdr_value_len(req, "X-SD-Token") != 0;
    bool valid_header = httpd_req_get_hdr_value_str(req, "X-SD-Token", token, sizeof(token)) == ESP_OK;
    const char *status = NULL, *code = NULL, *message = NULL;
    char response[128];
    xSemaphoreTake(s_lease_mutex, portMAX_DELAY); expire_locked();
    if (s_leased && (!valid_header || !token_matches(token))) {
        status = "409 Conflict"; code = "lease_busy"; message = "SD card is already being managed. Close the other SD screen or wait 60 seconds.";
    } else if (!s_leased && supplied) {
        status = "401 Unauthorized"; code = "lease_required"; message = "SD access expired. Reopen the SD card screen.";
    } else if (!s_leased) {
        collector_files_access_t access = s_reserve();
        if (access == COLLECTOR_FILES_BUSY) {
            status = "409 Conflict"; code = "collecting"; message = "Stop CSI collection before opening SD files.";
        } else if (access != COLLECTOR_FILES_READY) {
            status = "503 Service Unavailable"; code = "unavailable"; message = "SD card is not ready. Check the card and reconnect.";
        } else {
            for (unsigned i = 0; i < 4; ++i) snprintf(s_token + i * 8, 9, "%08lx", (unsigned long)esp_random());
            s_leased = true;
        }
    }
    if (!status) {
        s_expires_us = esp_timer_get_time() + FILES_LEASE_US;
        snprintf(response, sizeof(response), "{\"token\":\"%s\",\"bootId\":\"%s\",\"expiresIn\":60}", s_token, s_boot);
    }
    xSemaphoreGive(s_lease_mutex);
    if (status) return api_error(req, status, code, message);
    httpd_resp_set_type(req, "application/json"); httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_sendstr(req, response);
}

static esp_err_t lease_delete(httpd_req_t *req)
{
    if (!request_begin(req)) return ESP_OK;
    /* HTTP handlers are serialized; our own reservation pin is the only active
     * request here. Release only after all filesystem operations have ended. */
    xSemaphoreTake(s_lease_mutex, portMAX_DELAY);
    --s_active; s_leased = false; s_token[0] = '\0'; s_release();
    xSemaphoreGive(s_lease_mutex);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"released\":true}");
}

static bool query_value(httpd_req_t *req, const char *key, char *out, size_t capacity)
{
    size_t length = httpd_req_get_url_query_len(req);
    if (!length || length >= sizeof(s_work.query) ||
        httpd_req_get_url_query_str(req, s_work.query, sizeof(s_work.query)) != ESP_OK) return false;
    const char *p = s_work.query; size_t key_len = strlen(key); bool found = false;
    while (*p) {
        const char *end = strchr(p, '&'); if (!end) end = p + strlen(p);
        const char *equal = memchr(p, '=', (size_t)(end - p));
        if (equal && (size_t)(equal - p) == key_len && !memcmp(p, key, key_len)) {
            if (found || !decode_query_value(equal + 1, (size_t)(end - equal - 1), out, capacity)) return false;
            found = true;
        }
        if (!*end) break;
        p = end + 1;
    }
    return found;
}

static bool query_number(httpd_req_t *req, const char *name, unsigned default_value, unsigned maximum, unsigned *value)
{
    char digits[16]; *value = default_value;
    if (!query_value(req, name, digits, sizeof(digits))) {
        /* A missing optional numeric parameter is fine; malformed/duplicate
         * parameters are rejected, including a present empty value. */
        char needle[24]; snprintf(needle, sizeof(needle), "%s=", name);
        return strstr(s_work.query, needle) == NULL;
    }
    if (!digits[0]) return false;
    unsigned long parsed = 0;
    for (const char *p = digits; *p; ++p) {
        if (*p < '0' || *p > '9') return false;
        unsigned digit = (unsigned)(*p - '0');
        if (parsed > maximum / 10 || (parsed == maximum / 10 && digit > maximum % 10)) return false;
        parsed = parsed * 10 + digit;
    }
    *value = (unsigned)parsed; return true;
}

static esp_err_t list_files(httpd_req_t *req)
{
    if (!request_begin(req)) return ESP_OK;
    esp_err_t result; unsigned offset, limit;
    if (!query_value(req, "path", s_work.path, sizeof(s_work.path)) ||
        !query_number(req, "offset", 0, 0x7fffffffU, &offset) ||
        !query_number(req, "limit", FILES_PAGE_LIMIT, FILES_PAGE_LIMIT, &limit) || !limit ||
        !valid_path(s_work.path)) {
        result = api_error(req, "400 Bad Request", "bad_path", "Choose a valid SD folder and page size."); goto done;
    }
    if (resolve_path(s_work.path, s_work.full[0], false) != 0) { result = filesystem_error(req); goto done; }
    DIR *dir = opendir(s_work.full[0]);
    if (!dir) { result = filesystem_error(req); goto done; }
    httpd_resp_set_type(req, "application/json"); httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    snprintf(s_work.chunk, sizeof(s_work.chunk), "{\"path\":\"%s\",\"entries\":[", s_work.path);
    result = httpd_resp_sendstr_chunk(req, s_work.chunk);
    unsigned skipped = 0, sent = 0; bool more = false; struct dirent *entry;
    while (result == ESP_OK) {
        errno = 0; entry = readdir(dir);
        if (!entry) { if (errno) result = ESP_FAIL; break; }
        if (!strcmp(entry->d_name, ".") || !strcmp(entry->d_name, "..")) continue;
        if (skipped < offset) { ++skipped; if (!(skipped % 40)) yield_filesystem(); continue; }
        if (sent == limit) { more = true; break; }
        strcpy(s_work.full[1], s_work.full[0]);
        if (append_child(s_work.full[1], entry->d_name) != 0) { result = ESP_FAIL; break; }
        struct stat info;
        if (checked_stat(s_work.full[1], &info) != 0 || (!S_ISDIR(info.st_mode) && !S_ISREG(info.st_mode))) { result = ESP_FAIL; break; }
        /* append_child validated the leaf<=255 and full SD path<=512 bytes.
         * Explicit precisions retain those bounds at this formatting boundary. */
        int written = snprintf(s_work.chunk, sizeof(s_work.chunk),
            "%s{\"name\":\"%.*s\",\"path\":\"%.*s\",\"directory\":%s,\"size\":%llu,\"modified\":%lld}",
            sent ? "," : "", 255, entry->d_name, FILES_PATH_LIMIT, s_work.full[1] + strlen(FILES_MOUNT_POINT),
            S_ISDIR(info.st_mode) ? "true" : "false", S_ISDIR(info.st_mode) ? 0ULL : (unsigned long long)info.st_size,
            info.st_mtime > 0 ? (long long)info.st_mtime : 0LL);
        if (written < 0 || (size_t)written >= sizeof(s_work.chunk)) { result = ESP_FAIL; break; }
        result = httpd_resp_sendstr_chunk(req, s_work.chunk); ++sent; yield_filesystem();
    }
    if (closedir(dir) != 0) result = ESP_FAIL;
    if (result == ESP_OK) {
        if (more) snprintf(s_work.chunk, sizeof(s_work.chunk), "],\"nextOffset\":%u}", offset + sent);
        else strcpy(s_work.chunk, "],\"nextOffset\":null}");
        result = httpd_resp_sendstr_chunk(req, s_work.chunk);
        if (result == ESP_OK) result = httpd_resp_send_chunk(req, NULL, 0);
    }
done:
    request_end(); return result;
}

typedef struct {
    httpd_req_t *request;
    int file;
    esp_err_t send_result;
} download_context_t;

static ssize_t download_read(void *context, char *buffer, size_t capacity)
{
    return read(((download_context_t *)context)->file, buffer, capacity);
}

static int download_send(void *context, const char *buffer, size_t length)
{
    download_context_t *download = context;
    download->send_result = httpd_resp_send_chunk(download->request, buffer, (ssize_t)length);
    return download->send_result == ESP_OK ? 0 : -1;
}

static uint64_t download_now_us(void *context)
{
    (void)context;
    return (uint64_t)esp_timer_get_time();
}

static void download_pause(void *context)
{
    (void)context;
    /* Clock/reader/writer tasks already preempt this lower-priority task.
     * One periodic tick also prevents starvation of watchdog-monitored idle tasks. */
    vTaskDelay(1);
}

static esp_err_t download_file(httpd_req_t *req)
{
    if (!request_begin(req)) return ESP_OK;
    esp_err_t result;
    if (!query_value(req, "path", s_work.path, sizeof(s_work.path)) || !valid_path(s_work.path) || !strcmp(s_work.path, "/")) {
        result = api_error(req, "400 Bad Request", "bad_path", "Choose a file to download."); goto done;
    }
    if (resolve_path(s_work.path, s_work.full[0], false) != 0) { result = filesystem_error(req); goto done; }
    struct stat info;
    if (checked_stat(s_work.full[0], &info) != 0) { result = filesystem_error(req); goto done; }
    if (!S_ISREG(info.st_mode)) { result = api_error(req, "400 Bad Request", "bad_path", "Download folders as a ZIP from the app."); goto done; }
    int file = open(s_work.full[0], O_RDONLY);
    if (file < 0) { result = filesystem_error(req); goto done; }
    int socket = httpd_req_to_sockfd(req);
    int original_nodelay = 0;
    socklen_t option_length = sizeof(original_nodelay);
    bool restore_nodelay = getsockopt(socket, IPPROTO_TCP, TCP_NODELAY,
        &original_nodelay, &option_length) == 0;
    if (restore_nodelay && !original_nodelay) {
        int enabled = 1;
        restore_nodelay = setsockopt(socket, IPPROTO_TCP, TCP_NODELAY, &enabled, sizeof(enabled)) == 0;
    }
    httpd_resp_set_type(req, "application/octet-stream"); httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    download_context_t context = {.request = req, .file = file, .send_result = ESP_OK};
    const collector_download_io_t io = {
        .context = &context, .read = download_read, .send = download_send,
        .now_us = download_now_us, .pause = download_pause,
    };
    uint64_t bytes_sent;
    int64_t started_us = esp_timer_get_time();
    collector_download_result_t copy_result = collector_download_copy(&io,
        s_work.chunk, sizeof(s_work.chunk), &bytes_sent);
    result = copy_result == COLLECTOR_DOWNLOAD_OK ? ESP_OK
        : copy_result == COLLECTOR_DOWNLOAD_SEND_ERROR ? context.send_result : ESP_FAIL;
    if (close(file) != 0) result = ESP_FAIL;
    if (result == ESP_OK) result = httpd_resp_send_chunk(req, NULL, 0);
    if (restore_nodelay)
        (void)setsockopt(socket, IPPROTO_TCP, TCP_NODELAY, &original_nodelay, sizeof(original_nodelay));
    uint64_t elapsed_us = (uint64_t)(esp_timer_get_time() - started_us);
    ESP_LOGI(TAG, "SD download %s bytes=%llu elapsed=%llums rate=%lluB/s result=%s",
        s_work.path, (unsigned long long)bytes_sent, (unsigned long long)(elapsed_us / 1000),
        (unsigned long long)(elapsed_us ? bytes_sent * UINT64_C(1000000) / elapsed_us : 0),
        esp_err_to_name(result));
done:
    request_end(); return result;
}

static bool read_json(httpd_req_t *req, json_fields_t *fields)
{
    if (!req->content_len || req->content_len > FILES_BODY_LIMIT) return false;
    size_t received = 0;
    while (received < req->content_len) {
        int count = httpd_req_recv(req, s_work.body + received, req->content_len - received);
        if (count <= 0) return false;
        received += (size_t)count;
    }
    if (memchr(s_work.body, '\0', received)) return false;
    s_work.body[received] = '\0'; return parse_json_fields(s_work.body, fields);
}

static esp_err_t mutate_files(httpd_req_t *req)
{
    if (!request_begin(req)) return ESP_OK;
    esp_err_t result; json_fields_t fields;
    if (!read_json(req, &fields)) {
        result = api_error(req, "400 Bad Request", "bad_request", "Send a JSON object containing the required text fields."); goto done;
    }
    const char *action = (const char *)req->user_ctx;
    const char *path = json_field(&fields, "path"), *new_path = json_field(&fields, "newPath");
    if (!strcmp(action, "clear")) {
        const char *confirm = json_field(&fields, "confirm");
        if (fields.count != 1 || !confirm || strcmp(confirm, "CLEAR SD CARD")) {
            result = api_error(req, "400 Bad Request", "confirmation_required", "Confirm Clear SD card before removing all files."); goto done;
        }
        path = "/";
    } else if (!path || !valid_path(path) || !strcmp(path, "/") ||
        fields.count != (!strcmp(action, "rename") ? 2U : 1U)) {
        result = api_error(req, "400 Bad Request", "bad_path", "Use a valid file or folder name. The SD root cannot be changed."); goto done;
    }
    if (resolve_path(path, s_work.full[0], !strcmp(action, "mkdir")) != 0) { result = filesystem_error(req); goto done; }
    int operation;
    if (!strcmp(action, "mkdir")) operation = mkdir(s_work.full[0], 0777);
    else if (!strcmp(action, "rename")) {
        if (!new_path || !valid_path(new_path) || !strcmp(new_path, "/")) {
            errno = EINVAL; result = filesystem_error(req); goto done;
        }
        if (resolve_path(new_path, s_work.full[1], true) != 0) { result = filesystem_error(req); goto done; }
        struct stat existing;
        if (checked_stat(s_work.full[1], &existing) == 0) {
            errno = EEXIST; result = filesystem_error(req); goto done;
        }
        if (errno != ENOENT) { result = filesystem_error(req); goto done; }
        operation = rename(s_work.full[0], s_work.full[1]);
    } else operation = remove_tree(s_work.full[0], !strcmp(action, "clear"));
    if (operation != 0) { result = filesystem_error(req); goto done; }
    httpd_resp_set_type(req, "application/json");
    result = httpd_resp_sendstr(req, "{\"ok\":true}");
done:
    request_end(); return result;
}

esp_err_t collector_files_start(collector_files_reserve_t reserve, collector_files_release_t release)
{
    if (!reserve || !release || s_server) return ESP_ERR_INVALID_ARG;
    s_reserve = reserve; s_release = release;
    s_lease_mutex = xSemaphoreCreateMutexStatic(&s_lease_mutex_storage);
    snprintf(s_boot, sizeof(s_boot), "%016llx", (unsigned long long)collector_net_boot_id());
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.task_priority = 2; config.stack_size = 6144; config.server_port = 80;
    config.max_open_sockets = 2; config.max_uri_handlers = 8; config.lru_purge_enable = true;
    config.recv_wait_timeout = 5; config.send_wait_timeout = 5;
    esp_err_t result = httpd_start(&s_server, &config);
    if (result != ESP_OK) { s_server = NULL; return result; }
    const httpd_uri_t routes[] = {
        {.uri="/api/sd/lease", .method=HTTP_POST, .handler=lease_post},
        {.uri="/api/sd/lease", .method=HTTP_DELETE, .handler=lease_delete},
        {.uri="/api/sd/list", .method=HTTP_GET, .handler=list_files},
        {.uri="/api/sd/download", .method=HTTP_GET, .handler=download_file},
        {.uri="/api/sd/mkdir", .method=HTTP_POST, .handler=mutate_files, .user_ctx="mkdir"},
        {.uri="/api/sd/rename", .method=HTTP_POST, .handler=mutate_files, .user_ctx="rename"},
        {.uri="/api/sd/delete", .method=HTTP_POST, .handler=mutate_files, .user_ctx="delete"},
        {.uri="/api/sd/clear", .method=HTTP_POST, .handler=mutate_files, .user_ctx="clear"},
    };
    for (size_t i = 0; i < sizeof(routes) / sizeof(routes[0]); ++i) {
        result = httpd_register_uri_handler(s_server, &routes[i]);
        if (result != ESP_OK) goto failed;
    }
    const esp_timer_create_args_t timer = {.callback=lease_expiry, .name="sd_lease"};
    result = esp_timer_create(&timer, &s_expiry_timer);
    if (result != ESP_OK) goto failed;
    result = esp_timer_start_periodic(s_expiry_timer, 1000000);
    if (result != ESP_OK) { esp_timer_delete(s_expiry_timer); s_expiry_timer = NULL; goto failed; }
    ESP_LOGI(TAG, "Idle-only SD file service on HTTP port 80");
    return ESP_OK;
failed:
    httpd_stop(s_server); s_server = NULL;
    xSemaphoreTake(s_lease_mutex, portMAX_DELAY);
    if (s_leased) { s_leased = false; s_token[0] = '\0'; s_release(); }
    xSemaphoreGive(s_lease_mutex);
    return result;
}
#endif
