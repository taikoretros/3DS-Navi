#include "perf.h"

#include <stdio.h>
#include <citro3d.h>
#include "logging.h"

#define PERF_WINDOW_FRAMES 120

static u64 g_frame_start;
static u64 g_sum[PERF_SECTIONS];
static u64 g_cur[PERF_SECTIONS];   /* this frame only, for slow-frame lines */
#define PERF_SLOW_MS 40
static u64 g_frame_sum;
static u64 g_max_frame;
static u32 g_frames;
static u32 g_skipped;
static u64 g_window_start_ms;
static float g_gpu_sum;
static u64 g_decode_sum;
static u32 g_decode_count;
static LightLock g_decode_lock = 0;

u64 perf_now(void) { return svcGetSystemTick(); }

void perf_add(int section, u64 ticks) {
    g_sum[section] += ticks;
    g_cur[section] += ticks;
}

void perf_add_decode(u64 ticks) {
    LightLock_Lock(&g_decode_lock);
    g_decode_sum += ticks;
    g_decode_count++;
    LightLock_Unlock(&g_decode_lock);
}

static double ticks_to_ms(u64 ticks) { return (double)ticks / CPU_TICKS_PER_MSEC; }

void perf_frame_begin(void) {
    g_frame_start = perf_now();
    for (int i = 0; i < PERF_SECTIONS; i++) g_cur[i] = 0;
}

void perf_update_done(void) { perf_add(PERF_UPDATE, perf_now() - g_frame_start); }

void perf_frame_end(void) {
    u64 frame = perf_now() - g_frame_start;
    if (g_frames == 0) g_window_start_ms = osGetTime();
    g_frame_sum += frame;
    if (frame > g_max_frame) g_max_frame = frame;
    g_gpu_sum += C3D_GetDrawingTime(); /* GPU time of the frame just finished */
    g_frames++;
    if (frame > PERF_SLOW_MS * CPU_TICKS_PER_MSEC) {
        /* Which part of a slow frame took the time, as it happened. */
        log_write("[PERF] slow frame=%.1f update=%.1f upload=%.1f map=%.1f birdseye=%.1f 3d=%.1f "
                  "ui=%.1f sync=%.1f gpu=%.1f\n",
                  ticks_to_ms(frame), ticks_to_ms(g_cur[PERF_UPDATE]), ticks_to_ms(g_cur[PERF_UPLOAD]),
                  ticks_to_ms(g_cur[PERF_MAP]), ticks_to_ms(g_cur[PERF_BIRDSEYE]), ticks_to_ms(g_cur[PERF_3D]),
                  ticks_to_ms(g_cur[PERF_UI]), ticks_to_ms(g_cur[PERF_SYNC]), (double)C3D_GetDrawingTime());
    }
    if (g_frames < PERF_WINDOW_FRAMES) return;

    double n = (double)g_frames;
    u64 window_ms = osGetTime() - g_window_start_ms;
    LightLock_Lock(&g_decode_lock);
    u64 decode_sum = g_decode_sum;
    u32 decode_count = g_decode_count;
    g_decode_sum = 0;
    g_decode_count = 0;
    LightLock_Unlock(&g_decode_lock);

    log_write("[PERF] frames=%lu skipped=%lu window_ms=%llu fps=%.1f frame=%.2f max=%.2f "
              "update=%.2f upload=%.2f map=%.2f birdseye=%.2f tiles=%.2f 3d=%.2f ui=%.2f sync=%.2f "
              "gpu=%.2f decode_tiles=%lu decode=%.1fms\n",
              (unsigned long)g_frames, (unsigned long)g_skipped, (unsigned long long)window_ms,
              g_frames * 1000.0 / (double)(window_ms ? window_ms : 1),
              ticks_to_ms(g_frame_sum) / n, ticks_to_ms(g_max_frame),
              ticks_to_ms(g_sum[PERF_UPDATE]) / n, ticks_to_ms(g_sum[PERF_UPLOAD]) / n,
              ticks_to_ms(g_sum[PERF_MAP]) / n, ticks_to_ms(g_sum[PERF_BIRDSEYE]) / n,
              ticks_to_ms(g_sum[PERF_TILES]) / n, ticks_to_ms(g_sum[PERF_3D]) / n,
              ticks_to_ms(g_sum[PERF_UI]) / n, ticks_to_ms(g_sum[PERF_SYNC]) / n,
              (double)(g_gpu_sum / n),
              (unsigned long)decode_count,
              decode_count ? ticks_to_ms(decode_sum) / decode_count : 0.0);

    for (int i = 0; i < PERF_SECTIONS; i++) g_sum[i] = 0;
    g_frame_sum = 0;
    g_gpu_sum = 0;
    g_max_frame = 0;
    g_frames = 0;
    g_skipped = 0;
}

void perf_frame_skipped(void) { g_skipped++; }
