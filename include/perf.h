#ifndef PERF_H
#define PERF_H

#include <3ds.h>

/* Per-frame timing for the rendered frames, in ms per frame. Sections nest:
 * UPLOAD is inside UPDATE; BIRDSEYE, TILES and 3D are inside MAP; SYNC is the
 * frame begin/end calls, which wait for vblank and the GPU (not CPU work). DECODE
 * is the worker threads' JPEG/PNG decode, beside the main thread, so it is not
 * part of the frame total. */
enum {
    PERF_UPDATE,   /* frame start to the start of drawing: input, GPS, nav, uploads */
    PERF_UPLOAD,   /* tile texture uploads on the main thread (inside UPDATE) */
    PERF_MAP,      /* top screen, all of it */
    PERF_BIRDSEYE, /* map_birdseye_render (the tilted tile view), inside MAP */
    PERF_TILES,    /* map_tiles_render (flat tile view), inside MAP */
    PERF_3D,       /* map3d_draw, inside MAP */
    PERF_UI,       /* bottom screen */
    PERF_SYNC,     /* C3D_FrameBegin and C3D_FrameEnd: vblank and GPU waits */
    PERF_SECTIONS
};

/* Ticks from the system counter. */
u64 perf_now(void);
void perf_add(int section, u64 ticks);
/* Worker threads report their decode time through this; it is locked. */
void perf_add_decode(u64 ticks);

/* Starts the stopwatch for the loop pass about to run. */
void perf_frame_begin(void);
/* Charges the time since perf_frame_begin() to PERF_UPDATE. Call it where drawing starts. */
void perf_update_done(void);
/* Closes a rendered frame. Every PERF_WINDOW_FRAMES rendered frames, writes the
 * averages to the debug log as a [PERF] line. */
void perf_frame_end(void);
/* Counts a loop pass that drew nothing. */
void perf_frame_skipped(void);

#endif
