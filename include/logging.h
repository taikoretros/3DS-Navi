#ifndef LOGGING_H
#define LOGGING_H

void log_init(void);
void log_write(const char* fmt, ...);
void log_close(void);

/* Per-tile tracing. log_write flushes to the SD card on every line, which is
 * far too slow to leave on in the tile path, so this compiles away unless the
 * app is built with -DLOG_VERBOSE. */
#ifdef LOG_VERBOSE
#define log_trace(...) log_write(__VA_ARGS__)
#else
#define log_trace(...) ((void)0)
#endif

#endif
