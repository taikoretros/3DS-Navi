#include "logging.h"
#include <stdarg.h>
#include <stdio.h>
#include "platform.h"

static FILE* log_file = NULL;
static const char* LOG_PATH = PLAT_SD_ROOT "3ds_google_maps_debug.log";

/* PERF: a flush is an SD write, and a log line can come from the frame loop (tile
 * uploads, slow frames). Flushing every line stalled the loop on the card, so the
 * file is flushed at most every LOG_FLUSH_MS. A crash can lose that much of the log. */
#define LOG_FLUSH_MS 500
static uint64_t last_flush_ms = 0;

void log_init(void) {
    if (log_file) return;
    log_file = fopen(LOG_PATH, "w");
    if (!log_file) return;
    log_write("[LOG] === 3DS Navi debug log started ===\n");
}

void log_write(const char* fmt, ...) {
    if (!log_file) return;
    uint64_t ts = plat_time_ms();
    fprintf(log_file, "[%llu] ", (unsigned long long)ts);
    va_list args;
    va_start(args, fmt);
    vfprintf(log_file, fmt, args);
    va_end(args);
    if (ts - last_flush_ms >= LOG_FLUSH_MS) {  // PERF
        fflush(log_file);
        last_flush_ms = ts;
    }
}

void log_close(void) {
    if (log_file) {
        log_write("[LOG] === log ended ===\n");
        fclose(log_file);
        log_file = NULL;
    }
}
