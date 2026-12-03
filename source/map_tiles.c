#include "map_tiles.h"
#include "map_view.h"
#include "network.h"
#include "simple_png.h"
#include "stb_image.h"
#include "logging.h"
#include "hw_budget.h"
#include "perf.h" // PERF
#include <citro2d.h>
#include <3ds.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

/* RGB565 tiles take half the linear RAM of RGBA8. Map tiles are opaque, so the
 * only cost is 16-bit colour, which the 3DS panel's 400x240 hides well. */
#define MAX_CACHED_TILES 96
#define TILE_SIZE MAP_TILE_SIZE
#define TILE_TEX_FORMAT GPU_RGB565
#define TILE_TEX_BYTES (TILE_SIZE * TILE_SIZE * 2)

/* Each upload copies a whole texture on the main thread. */
#define MAX_UPLOADS_PER_FRAME 2

/* How long a tile that failed to load is left alone before trying again. */
#define TILE_RETRY_MS 5000

/* A queued tile further than this from the view is no longer worth fetching. */
#define TILE_KEEP_DISTANCE 4

/* How many zoom levels up to look for a tile to stretch over a missing one. */
#define MAX_FALLBACK_LEVELS 4

typedef struct {
    int tile_x;
    int tile_y;
    int zoom;
    C2D_Image image;   /* texture stays allocated across evictions, see free_cached_tile */
    bool valid;
    bool pending;      /* download in-flight — do not evict or re-request */
    u32 request_id;    /* matches a result to the request that is still wanted */
    u64 retry_after_ms;
    u32 last_used;
} CachedTile;

static CachedTile tile_cache[MAX_CACHED_TILES];
static int g_tile_slots = MAX_CACHED_TILES;   /* 96 on New 3DS, 48 on Old 3DS */
static u32 cache_counter = 0;
static bool initialized = false;
static u32 next_request_id = 1;
static u64 frame_now_ms = 0;

typedef struct {
    int tile_x;
    int tile_y;
    int zoom;
} TileCoord;

#define PREFETCH_MAX_QUEUE 256
static TileCoord prefetch_queue[PREFETCH_MAX_QUEUE];
static int prefetch_count = 0;
static int prefetch_index = 0;
static bool prefetch_active = false;
static int prefetch_zoom = -1;
static int prefetch_start_x = 0;
static int prefetch_start_y = 0;
static int prefetch_tiles_x = 0;
static int prefetch_tiles_y = 0;
static int prefetch_ring = 0;

/* Invalidates a slot but keeps its texture. Tiles are all one size, so the
 * texture is simply overwritten by the next tile to use this slot. That avoids
 * linearAlloc churn and the fragmentation that comes with it. */
static void free_cached_tile(CachedTile* tile) {
    if (!tile) return;

    tile->valid = false;
    tile->pending = false;
    tile->request_id = 0;
    tile->retry_after_ms = 0;
    tile->tile_x = 0;
    tile->tile_y = 0;
    tile->zoom = 0;
    tile->last_used = 0;
}

static void destroy_cached_tile(CachedTile* tile) {
    if (!tile) return;

    if (tile->image.tex) {
        C3D_TexDelete(tile->image.tex);
        free(tile->image.tex);
        tile->image.tex = NULL;
    }
    if (tile->image.subtex) {
        free((void*)tile->image.subtex);
        tile->image.subtex = NULL;
    }
    free_cached_tile(tile);
}

void map_tiles_prefetch_reset(void) {
    prefetch_count = 0;
    prefetch_index = 0;
    prefetch_active = false;
    prefetch_zoom = -1;
    prefetch_start_x = 0;
    prefetch_start_y = 0;
    prefetch_tiles_x = 0;
    prefetch_tiles_y = 0;
    prefetch_ring = 0;
}

// Private function prototypes
static CachedTile* find_cached_tile(int tile_x, int tile_y, int zoom);
static CachedTile* get_cache_slot(void);
static u8* linear_to_tiled_rgb565(const u8* src, int channels);
static bool upload_tile_texture(CachedTile* slot, const u8* pixels);

/* -------------------------------------------------------------------------
 * Background download threads
 *
 * Workers fetch and decode tiles. GPU operations (C3D_Tex*) must happen on the
 * main thread, so map_tiles_process_downloads() is called once per frame from
 * main.c to do the texture upload. Workers never touch a CachedTile; they only
 * carry the pointer back, so slot state belongs to the main thread alone.
 * -------------------------------------------------------------------------*/
typedef struct {
    int tile_x, tile_y, zoom;
    CachedTile *slot;
    u32 request_id;
    TileSource source;
} DLRequest;

typedef struct {
    int tile_x, tile_y, zoom;
    CachedTile *slot;
    u32 request_id;
    u8  *decoded_pixels;  /* Morton-tiled RGB565, NULL on failure */
    bool ok;
    bool cancelled;
} DLResult;

#define DL_QUEUE_SIZE 32
#define DL_QUEUE_MASK (DL_QUEUE_SIZE - 1)

/* Newest last, and workers take from the end. When the view moves faster than
 * tiles load, the tiles wanted right now are served first and the ones from a
 * few seconds ago are what gets dropped. */
static DLRequest  dl_req_q[DL_QUEUE_SIZE];
static int        dl_req_count = 0;
static LightLock  dl_req_lock;

static DLResult   dl_res_q[DL_QUEUE_SIZE];
static int        dl_res_head = 0, dl_res_tail = 0;
static LightLock  dl_res_lock;

/* Counts queued requests. A one-shot LightEvent wakes a single waiter and
 * Signal does nothing while already signalled, so it lost wakeups in bursts and
 * could not stop both workers at shutdown. */
static LightSemaphore dl_work_sem;
#define DL_NUM_THREADS 2
static Thread     dl_thread_handles[DL_NUM_THREADS];
static volatile bool dl_thread_running = false;
static volatile int  dl_wanted_zoom = -1;
static volatile int  dl_wanted_far_zoom = -1;   /* lowest zoom in use, bird's-eye bands */
static volatile int  dl_view_tile_x = 0;
static volatile int  dl_view_tile_y = 0;
static void      *dl_curl[DL_NUM_THREADS];  /* persistent curl handle per thread */

static bool dl_push_result(const DLResult *result) {
    for (;;) {
        LightLock_Lock(&dl_res_lock);
        if ((dl_res_tail - dl_res_head) < DL_QUEUE_SIZE) {
            dl_res_q[dl_res_tail & DL_QUEUE_MASK] = *result;
            dl_res_tail++;
            LightLock_Unlock(&dl_res_lock);
            return true;
        }
        LightLock_Unlock(&dl_res_lock);

        /* Main thread is busy, e.g. in a modal screen. Dropping a result here
         * would leave its slot pending forever, so wait for room instead. */
        if (!dl_thread_running) return false;
        svcSleepThread(10000000LL); /* 10 ms */
    }
}

/* A request is stale once its zoom isn't in use or the view has left it behind.
 * The view position is at the top zoom, so it's scaled down for a lower band. */
static bool request_is_stale(const DLRequest *req) {
    int top_zoom = dl_wanted_zoom;
    if (req->zoom > top_zoom || req->zoom < dl_wanted_far_zoom) return true;

    int shift = top_zoom - req->zoom;
    return abs(req->tile_x - (dl_view_tile_x >> shift)) > TILE_KEEP_DISTANCE ||
           abs(req->tile_y - (dl_view_tile_y >> shift)) > TILE_KEEP_DISTANCE;
}

static u8 *decode_tile(int thread_id, u8 *buffer, u32 size) {
    int w = 0, h = 0;
    u8 *tiled = NULL;

    if (buffer[0] == 0xFF && buffer[1] == 0xD8) {
        int channels;
        unsigned char *linear = stbi_load_from_memory(buffer, (int)size, &w, &h, &channels, 3);
        if (linear) {
            if (w == TILE_SIZE && h == TILE_SIZE)
                tiled = linear_to_tiled_rgb565(linear, 3);
            else
                log_write("[THREAD %d] unexpected JPEG size %dx%d\n", thread_id, w, h);
            stbi_image_free(linear);
        } else {
            log_write("[THREAD %d] stbi JPEG decode failed: %s\n", thread_id, stbi_failure_reason());
        }
    } else {
        unsigned char *linear = decode_png(buffer, (int)size, &w, &h);
        if (linear) {
            if (w == TILE_SIZE && h == TILE_SIZE)
                tiled = linear_to_tiled_rgb565(linear, 4);
            else
                log_write("[THREAD %d] unexpected PNG size %dx%d\n", thread_id, w, h);
            free(linear);
        }
    }
    return tiled;
}

static void download_worker(void *arg) {
    int thread_id = (int)(size_t)arg;
    log_trace("[THREAD %d] started\n", thread_id);
    /* One persistent curl handle per thread — reuses the TLS connection between
     * tile requests so we only pay the handshake cost on the first tile. */
    dl_curl[thread_id] = network_alloc_tile_curl();
    log_trace("[THREAD %d] curl handle=%p\n", thread_id, dl_curl[thread_id]);

    while (dl_thread_running) {
        LightSemaphore_Acquire(&dl_work_sem, 1);
        if (!dl_thread_running) break;

        /* Take the newest request */
        LightLock_Lock(&dl_req_lock);
        if (dl_req_count == 0) {
            LightLock_Unlock(&dl_req_lock);
            continue;
        }
        DLRequest req = dl_req_q[--dl_req_count];
        LightLock_Unlock(&dl_req_lock);

        DLResult result = {
            .tile_x     = req.tile_x,
            .tile_y     = req.tile_y,
            .zoom       = req.zoom,
            .slot       = req.slot,
            .request_id = req.request_id,
        };

        /* The view moved on while the request sat in the queue. */
        if (request_is_stale(&req)) {
            result.cancelled = true;
            dl_push_result(&result);
            continue;
        }

        log_trace("[THREAD %d] dequeued tile z=%d x=%d y=%d\n", thread_id, req.zoom, req.tile_x, req.tile_y);

        /* Download raw tile bytes using persistent handle (no GPU ops here) */
        u8 *buffer = NULL;
        u32 size = 0;
        result.ok = download_tile_with_curl(req.source, req.tile_x, req.tile_y, req.zoom,
                                            dl_curl[thread_id], &buffer, &size);
        log_trace("[THREAD %d] tile z=%d x=%d y=%d ok=%d size=%lu\n", thread_id, req.zoom, req.tile_x, req.tile_y, (int)result.ok, size);

        /* Decode on worker thread — JPEG decode and Morton conversion are the
         * bottleneck (~1-2 s on O3DS ARM11).  Only GPU ops need main thread. */
        if (result.ok && buffer && size >= 4) {
            u64 t_decode = perf_now(); // PERF
            result.decoded_pixels = decode_tile(thread_id, buffer, size);
            perf_add_decode(perf_now() - t_decode); // PERF
        }
        if (buffer) free(buffer);

        if (!dl_push_result(&result) && result.decoded_pixels) {
            free(result.decoded_pixels);
        }
    }

    /* Clean up the persistent curl handle when this thread exits */
    network_free_tile_curl(dl_curl[thread_id]);
    dl_curl[thread_id] = NULL;
}

static void enqueue_tile_download(int tile_x, int tile_y, int zoom, CachedTile *slot, bool urgent) {
    log_trace("[TILES] enqueue z=%d x=%d y=%d\n", zoom, tile_x, tile_y);

    slot->pending = true;
    slot->valid   = false;
    slot->tile_x  = tile_x;
    slot->tile_y  = tile_y;
    slot->zoom    = zoom;
    slot->retry_after_ms = 0;
    slot->request_id = next_request_id++;
    slot->last_used = cache_counter++;

    DLRequest req = {
        .tile_x     = tile_x,
        .tile_y     = tile_y,
        .zoom       = zoom,
        .slot       = slot,
        .request_id = slot->request_id,
        .source     = network_get_tile_source(),
    };

    bool queued_more = false;

    LightLock_Lock(&dl_req_lock);
    if (dl_req_count == DL_QUEUE_SIZE) {
        if (!urgent) {
            /* Queue full of real work, so prefetch just gives up. */
            slot->pending = false;
            LightLock_Unlock(&dl_req_lock);
            return;
        }
        /* Forget the oldest request to make room for this one. */
        dl_req_q[0].slot->pending = false;
        memmove(&dl_req_q[0], &dl_req_q[1], sizeof(dl_req_q[0]) * (DL_QUEUE_SIZE - 1));
        dl_req_count--;
    } else {
        queued_more = true;
    }

    if (urgent) {
        dl_req_q[dl_req_count++] = req;
    } else {
        /* Prefetch goes underneath everything the user is actually looking at. */
        memmove(&dl_req_q[1], &dl_req_q[0], sizeof(dl_req_q[0]) * (size_t)dl_req_count);
        dl_req_q[0] = req;
        dl_req_count++;
    }
    LightLock_Unlock(&dl_req_lock);

    if (queued_more) LightSemaphore_Release(&dl_work_sem, 1);
}

bool map_tiles_init(void) {
    if (initialized) return true;

    memset(tile_cache, 0, sizeof(tile_cache));
    g_tile_slots = hw_tile_cache_slots();
    if (g_tile_slots > MAX_CACHED_TILES) g_tile_slots = MAX_CACHED_TILES;

    /* Initialise download thread infrastructure */
    LightLock_Init(&dl_req_lock);
    LightLock_Init(&dl_res_lock);
    LightSemaphore_Init(&dl_work_sem, 0, 1024);
    dl_req_count = 0;
    dl_res_head = dl_res_tail = 0;
    dl_thread_running = true;
    /* Two worker threads — if one is stuck on a slow HTTPS handshake the
     * other can still service queued requests. 128 KB stack each. */
    for (int i = 0; i < DL_NUM_THREADS; i++) {
        /* New 3DS: both workers on core 2. Old 3DS: worker 0 on core 1, the other
         * on the default core, so the main thread on core 0 keeps one thread less. */
        int core = hw_worker_core(i);
        dl_thread_handles[i] = threadCreate(download_worker, (void*)(size_t)i, 128 * 1024, 0x3C, core, false);
        if (!dl_thread_handles[i] && core != -2) {
            dl_thread_handles[i] = threadCreate(download_worker, (void*)(size_t)i, 128 * 1024, 0x3C, -2, false);
        }
        log_write("[TILES] started download thread %d handle=%p core=%d\n", i, (void*)dl_thread_handles[i], core);
    }

    initialized = true;
    return true;
}

u32 map_tiles_get_cache_used(void) {
    u32 used = 0;
    for (int i = 0; i < g_tile_slots; i++) {
        if (tile_cache[i].valid) used++;
    }
    return used;
}

u32 map_tiles_get_cache_capacity(void) {
    return g_tile_slots;
}

u32 map_tiles_get_loading_count(void) {
    u32 count = 0;
    for (int i = 0; i < g_tile_slots; i++) {
        if (tile_cache[i].pending) count++;
    }
    return count;
}

u32 map_tiles_get_failed_count(void) {
    u32 count = 0;
    for (int i = 0; i < g_tile_slots; i++) {
        if (tile_cache[i].retry_after_ms > frame_now_ms) count++;
    }
    return count;
}

void map_tiles_cleanup(void) {
    if (!initialized) return;

    /* Stop the background download threads */
    dl_thread_running = false;
    LightSemaphore_Release(&dl_work_sem, DL_NUM_THREADS);
    for (int i = 0; i < DL_NUM_THREADS; i++) {
        if (dl_thread_handles[i]) {
            threadJoin(dl_thread_handles[i], 5000000000ULL);  /* 5s max wait */
            threadFree(dl_thread_handles[i]);
            dl_thread_handles[i] = NULL;
        }
    }

    /* Drain result queue — free any decoded pixel buffers the thread produced */
    while (dl_res_head != dl_res_tail) {
        DLResult *r = &dl_res_q[dl_res_head & DL_QUEUE_MASK];
        if (r->decoded_pixels) { free(r->decoded_pixels); r->decoded_pixels = NULL; }
        dl_res_head++;
    }

    /* Free all cached tile images */
    for (int i = 0; i < g_tile_slots; i++) {
        destroy_cached_tile(&tile_cache[i]);
    }

    map_tiles_prefetch_reset();
    initialized = false;
}

int map_tiles_process_downloads(void) {
    if (!initialized) return 0;

    u64 now = osGetTime();
    int uploads = 0;

    /* Tiles arrive pre-decoded (JPEG/PNG+Morton done on the worker thread).
     * Only the texture upload stays here, and that is budgeted so a burst of
     * finished tiles doesn't turn into a dropped frame. */
    while (uploads < MAX_UPLOADS_PER_FRAME && dl_res_head != dl_res_tail) {
        LightLock_Lock(&dl_res_lock);
        DLResult res = dl_res_q[dl_res_head & DL_QUEUE_MASK];
        dl_res_head++;
        LightLock_Unlock(&dl_res_lock);

        /* Only write to the slot if it is still waiting for this exact request */
        if (res.slot->pending && res.slot->request_id == res.request_id) {
            res.slot->pending = false;
            if (res.ok && res.decoded_pixels && upload_tile_texture(res.slot, res.decoded_pixels)) {
                res.slot->valid = true;
                uploads++;
            } else if (!res.cancelled) {
                res.slot->retry_after_ms = now + TILE_RETRY_MS;
            }
        }
        if (res.decoded_pixels) free(res.decoded_pixels);
    }
    return uploads;
}

/* Stretches the nearest cached ancestor over a tile that isn't loaded yet. A
 * blurry map during a zoom is much better than a grid of grey squares. */
static bool draw_parent_fallback(int tile_x, int tile_y, int zoom, int render_x, int render_y) {
    for (int up = 1; up <= MAX_FALLBACK_LEVELS && zoom - up >= 0; up++) {
        CachedTile *parent = find_cached_tile(tile_x >> up, tile_y >> up, zoom - up);
        if (!parent || !parent->valid || !parent->image.tex) continue;

        int span = TILE_SIZE >> up;
        int sx = (tile_x - ((tile_x >> up) << up)) * span;
        int sy = (tile_y - ((tile_y >> up) << up)) * span;

        Tex3DS_SubTexture sub = {
            .width  = (u16)span,
            .height = (u16)span,
            .left   = (float)sx / TILE_SIZE,
            .top    = 1.0f - (float)sy / TILE_SIZE,
            .right  = (float)(sx + span) / TILE_SIZE,
            .bottom = 1.0f - (float)(sy + span) / TILE_SIZE,
        };
        C2D_Image image = { parent->image.tex, &sub };
        float scale = (float)(1 << up);

        parent->last_used = cache_counter++;
        C2D_DrawImageAt(image, (float)render_x, (float)render_y, 0.0f, NULL, scale, scale);
        return true;
    }
    return false;
}

void map_tiles_render(double lat, double lon, int zoom, int offset_x, int offset_y,
                     int screen_width, int screen_height, bool is_top_screen) {
    if (!initialized) return;

    frame_now_ms = osGetTime();
    dl_wanted_zoom = zoom;
    dl_wanted_far_zoom = zoom;

    int center_pixel_x, center_pixel_y;
    lat_lon_to_pixel(lat, lon, zoom, &center_pixel_x, &center_pixel_y);

    MapViewGrid grid;
    map_view_grid(center_pixel_x, center_pixel_y, screen_width, screen_height, &grid);

    int center_tile_x = center_pixel_x / TILE_SIZE;
    int center_tile_y = center_pixel_y / TILE_SIZE;
    dl_view_tile_x = center_tile_x;
    dl_view_tile_y = center_tile_y;

    /* Phase 1 — collect uncached visible tiles, sort by distance from the map
     * centre, then enqueue centre-last. The queue is newest-first, so the tile
     * under the crosshair is the first one a worker picks up. */
    int max_tile = 1 << zoom;
    typedef struct { int tile_x, tile_y, dist_sq; } PendingReq;
    PendingReq pq[16];
    int npq = 0;
    for (int ty = 0; ty < grid.rows; ty++) {
        for (int tx = 0; tx < grid.columns; tx++) {
            int tile_x = grid.first_tile_x + tx;
            int tile_y = grid.first_tile_y + ty;
            if (tile_x < 0 || tile_x >= max_tile || tile_y < 0 || tile_y >= max_tile) continue;
            if (!find_cached_tile(tile_x, tile_y, zoom) && npq < 16) {
                int dx = tile_x - center_tile_x;
                int dy = tile_y - center_tile_y;
                pq[npq].tile_x  = tile_x;
                pq[npq].tile_y  = tile_y;
                pq[npq].dist_sq = dx * dx + dy * dy;
                npq++;
            }
        }
    }
    /* Insertion sort — array is tiny (max ~9 tiles at zoom 10) */
    for (int i = 1; i < npq; i++) {
        PendingReq key = pq[i];
        int j = i - 1;
        while (j >= 0 && pq[j].dist_sq < key.dist_sq) { pq[j + 1] = pq[j]; j--; }
        pq[j + 1] = key;
    }
    for (int i = 0; i < npq; i++) {
        CachedTile *slot = get_cache_slot();
        if (slot) enqueue_tile_download(pq[i].tile_x, pq[i].tile_y, zoom, slot, true);
    }

    /* Phase 2 — render: draw cached tiles or grey placeholder */
    for (int ty = 0; ty < grid.rows; ty++) {
        for (int tx = 0; tx < grid.columns; tx++) {
            int tile_x = grid.first_tile_x + tx;
            int tile_y = grid.first_tile_y + ty;
            if (tile_x < 0 || tile_x >= max_tile || tile_y < 0 || tile_y >= max_tile) continue;

            CachedTile *cached = find_cached_tile(tile_x, tile_y, zoom);

            // Calculate render position
            int render_x = grid.origin_x + tx * TILE_SIZE + offset_x;
            int render_y = grid.origin_y + ty * TILE_SIZE + offset_y;

            if (cached && cached->valid && cached->image.tex) {
                cached->last_used = cache_counter++;
                C2D_DrawImageAt(cached->image, render_x, render_y, 0.0f, NULL, 1.0f, 1.0f);
            } else if (!draw_parent_fallback(tile_x, tile_y, zoom, render_x, render_y)) {
                // Draw placeholder for missing / in-flight tile
                C2D_DrawRectSolid(render_x, render_y, 0.0f, TILE_SIZE, TILE_SIZE,
                                C2D_Color32f(0.3f, 0.3f, 0.3f, 1.0f));
                C2D_DrawRectSolid(render_x + 10, render_y + 10, 0.1f, TILE_SIZE - 20, 4,
                                C2D_Color32f(1.0f, 0.0f, 0.0f, 0.8f));
                C2D_DrawRectSolid(render_x + 10, render_y + TILE_SIZE - 14, 0.1f, TILE_SIZE - 20, 4,
                                C2D_Color32f(1.0f, 0.0f, 0.0f, 0.8f));
            }
        }
    }

    // Draw crosshair at center (top screen only)
    if (is_top_screen) {
        int center_x = screen_width / 2;
        int center_y = screen_height / 2;

        // Draw crosshair lines
        C2D_DrawRectSolid(center_x - 10, center_y - 1, 0.5f, 20, 2,
                         C2D_Color32f(1.0f, 0.0f, 0.0f, 0.8f));
        C2D_DrawRectSolid(center_x - 1, center_y - 10, 0.5f, 2, 20,
                         C2D_Color32f(1.0f, 0.0f, 0.0f, 0.8f));
    }

}

void map_tiles_view_begin(int near_zoom, int far_zoom, int view_tile_x, int view_tile_y) {
    if (!initialized) return;

    frame_now_ms = osGetTime();
    dl_wanted_zoom = near_zoom;
    dl_wanted_far_zoom = far_zoom;
    dl_view_tile_x = view_tile_x;
    dl_view_tile_y = view_tile_y;
}

bool map_tiles_sample(int tile_x, int tile_y, int zoom, int max_levels_up, MapTileSample *out) {
    if (!initialized) return false;

    for (int up = 0; up <= max_levels_up && zoom - up >= 0; up++) {
        CachedTile *tile = find_cached_tile(tile_x >> up, tile_y >> up, zoom - up);
        if (!tile || !tile->valid || !tile->image.tex) continue;

        /* The tile's place inside its ancestor, as texture coordinates. Texture
         * rows run bottom up, so v is flipped, as it is in the subtexture. */
        float span = 1.0f / (float)(1 << up);
        float u = (float)(tile_x - ((tile_x >> up) << up)) * span;
        float v = (float)(tile_y - ((tile_y >> up) << up)) * span;

        out->tex = tile->image.tex;
        out->u0 = u;
        out->v0 = 1.0f - v;
        out->u1 = u + span;
        out->v1 = 1.0f - (v + span);
        out->levels_up = up;

        tile->last_used = cache_counter++;
        return true;
    }
    return false;
}

bool map_tiles_request(int tile_x, int tile_y, int zoom) {
    if (!initialized) return false;

    int max_tile = 1 << zoom;
    if (tile_x < 0 || tile_x >= max_tile || tile_y < 0 || tile_y >= max_tile) return false;
    if (find_cached_tile(tile_x, tile_y, zoom)) return false;

    CachedTile *slot = get_cache_slot();
    if (!slot) return false;

    enqueue_tile_download(tile_x, tile_y, zoom, slot, true);
    return true;
}

void map_tiles_clear_cache(void) {
    if (!initialized) return;

    /* Requests in the queue or being worked on belong to the old cache state.
     * free_cached_tile resets their request_id, so their results are ignored. */
    LightLock_Lock(&dl_req_lock);
    dl_req_count = 0;
    LightLock_Unlock(&dl_req_lock);

    for (int i = 0; i < g_tile_slots; i++) {
        free_cached_tile(&tile_cache[i]);
    }

    map_tiles_prefetch_reset();
}

static void build_prefetch_queue(const MapViewGrid *grid, int zoom, int ring) {
    // Match the render grid (inner rect) and prefetch just outside it.
    prefetch_count = 0;
    prefetch_index = 0;
    prefetch_active = true;
    prefetch_zoom = zoom;
    prefetch_start_x = grid->first_tile_x;
    prefetch_start_y = grid->first_tile_y;
    prefetch_tiles_x = grid->columns;
    prefetch_tiles_y = grid->rows;
    prefetch_ring = ring;

    int inner_x0 = grid->first_tile_x;
    int inner_y0 = grid->first_tile_y;
    int inner_x1 = grid->first_tile_x + grid->columns - 1;
    int inner_y1 = grid->first_tile_y + grid->rows - 1;

    int outer_x0 = inner_x0 - ring;
    int outer_y0 = inner_y0 - ring;
    int outer_x1 = inner_x1 + ring;
    int outer_y1 = inner_y1 + ring;

    int max_tile = 1 << zoom;

    for (int ty = outer_y0; ty <= outer_y1; ty++) {
        for (int tx = outer_x0; tx <= outer_x1; tx++) {
            // Skip inner rect (those tiles are handled by render).
            if (tx >= inner_x0 && tx <= inner_x1 && ty >= inner_y0 && ty <= inner_y1) continue;
            if (tx < 0 || tx >= max_tile || ty < 0 || ty >= max_tile) continue;
            if (find_cached_tile(tx, ty, zoom)) continue;
            if (prefetch_count >= PREFETCH_MAX_QUEUE) return;
            prefetch_queue[prefetch_count++] = (TileCoord){ .tile_x = tx, .tile_y = ty, .zoom = zoom };
        }
    }
}

void map_tiles_prefetch_step(double lat, double lon, int zoom, int screen_width, int screen_height, int ring) {
    if (!initialized) return;
    if (ring <= 0) return;

    // Rebuild queue if view changed materially.
    int center_pixel_x, center_pixel_y;
    lat_lon_to_pixel(lat, lon, zoom, &center_pixel_x, &center_pixel_y);

    MapViewGrid grid;
    map_view_grid(center_pixel_x, center_pixel_y, screen_width, screen_height, &grid);

    bool view_changed = !prefetch_active ||
                        prefetch_zoom != zoom ||
                        prefetch_start_x != grid.first_tile_x ||
                        prefetch_start_y != grid.first_tile_y ||
                        prefetch_tiles_x != grid.columns ||
                        prefetch_tiles_y != grid.rows ||
                        prefetch_ring != ring;

    if (view_changed) {
        build_prefetch_queue(&grid, zoom, ring);
    }

    // Throttle: load at most one tile per call.
    while (prefetch_index < prefetch_count) {
        TileCoord c = prefetch_queue[prefetch_index++];
        if (find_cached_tile(c.tile_x, c.tile_y, c.zoom)) {
            continue;
        }

        CachedTile* slot = get_cache_slot();
        if (!slot) return;
        enqueue_tile_download(c.tile_x, c.tile_y, c.zoom, slot, false);
        return;
    }

    // Queue finished.
    prefetch_active = false;
}

void lat_lon_to_tile(double lat, double lon, int zoom, int* tile_x, int* tile_y) {
    double lat_rad = lat * M_PI / 180.0;
    int n = 1 << zoom;

    *tile_x = (int)((lon + 180.0) / 360.0 * n);
    *tile_y = (int)((1.0 - asinh(tan(lat_rad)) / M_PI) / 2.0 * n);
}

void tile_to_lat_lon(int tile_x, int tile_y, int zoom, double* lat, double* lon) {
    int n = 1 << zoom;

    *lon = tile_x / (double)n * 360.0 - 180.0;
    double lat_rad = atan(sinh(M_PI * (1 - 2 * tile_y / (double)n)));
    *lat = lat_rad * 180.0 / M_PI;
}

void lat_lon_to_pixel(double lat, double lon, int zoom, int* pixel_x, int* pixel_y) {
    double lat_rad = lat * M_PI / 180.0;
    int n = 1 << zoom;

    double x = (lon + 180.0) / 360.0 * n;
    double y = (1.0 - asinh(tan(lat_rad)) / M_PI) / 2.0 * n;

    *pixel_x = (int)(x * TILE_SIZE);
    *pixel_y = (int)(y * TILE_SIZE);
}

/* A slot in the failure back-off counts as found, so the tile isn't re-requested
 * every frame. */
static CachedTile* find_cached_tile(int tile_x, int tile_y, int zoom) {
    for (int i = 0; i < g_tile_slots; i++) {
        CachedTile *t = &tile_cache[i];
        if ((t->valid || t->pending || t->retry_after_ms > frame_now_ms) &&
            t->tile_x == tile_x &&
            t->tile_y == tile_y &&
            t->zoom == zoom) {
            return t;
        }
    }
    return NULL;
}

static CachedTile* get_cache_slot(void) {
    // First, try to find a free slot (not valid, not pending, not backing off)
    for (int i = 0; i < g_tile_slots; i++) {
        CachedTile *t = &tile_cache[i];
        if (!t->valid && !t->pending && t->retry_after_ms <= frame_now_ms) {
            free_cached_tile(t);
            return t;
        }
    }

    // Evict the oldest non-pending slot
    u32 oldest_time = UINT32_MAX;
    int oldest_index = -1;
    for (int i = 0; i < g_tile_slots; i++) {
        if (!tile_cache[i].pending && tile_cache[i].last_used < oldest_time) {
            oldest_time = tile_cache[i].last_used;
            oldest_index = i;
        }
    }

    if (oldest_index < 0) return NULL;  // all slots in-flight

    free_cached_tile(&tile_cache[oldest_index]);
    return &tile_cache[oldest_index];
}

/* Position of a pixel inside an 8x8 GPU texture block (Morton order). */
static const u8 morton_8x8[8][8] = {
    {  0,  1,  4,  5, 16, 17, 20, 21 },
    {  2,  3,  6,  7, 18, 19, 22, 23 },
    {  8,  9, 12, 13, 24, 25, 28, 29 },
    { 10, 11, 14, 15, 26, 27, 30, 31 },
    { 32, 33, 36, 37, 48, 49, 52, 53 },
    { 34, 35, 38, 39, 50, 51, 54, 55 },
    { 40, 41, 44, 45, 56, 57, 60, 61 },
    { 42, 43, 46, 47, 58, 59, 62, 63 },
};

/* Convert a linear 256x256 RGB or RGBA image to the Morton-tiled RGB565 layout
 * expected by C3D_TexUpload. Walks the image one 8x8 block at a time, so each
 * block only touches eight source rows. Returns a malloc'd buffer. */
static u8* linear_to_tiled_rgb565(const u8* src, int channels) {
    const int blocks = TILE_SIZE / 8;
    const int stride = TILE_SIZE * channels;
    u16* tiled = (u16*)malloc(TILE_TEX_BYTES);
    if (!tiled) return NULL;

    u16* dst = tiled;
    for (int by = 0; by < blocks; by++) {
        for (int bx = 0; bx < blocks; bx++) {
            const u8* row = src + (by * 8) * stride + (bx * 8) * channels;
            for (int y = 0; y < 8; y++) {
                const u8* p = row;
                const u8* order = morton_8x8[y];
                for (int x = 0; x < 8; x++) {
                    dst[order[x]] = (u16)(((p[0] & 0xF8) << 8) | ((p[1] & 0xFC) << 3) | (p[2] >> 3));
                    p += channels;
                }
                row += stride;
            }
            dst += 64;
        }
    }
    return (u8*)tiled;
}

/* Uploads pixels into the slot's texture, creating it on the slot's first use.
 * Called on the main thread; pixels were decoded by the worker thread.
 * Does NOT free pixels — caller is responsible. */
static bool upload_tile_texture(CachedTile* slot, const u8* pixels) {
    if (!slot->image.tex) {
        C3D_Tex *tex = (C3D_Tex *)malloc(sizeof(C3D_Tex));
        if (!tex) return false;

        if (!C3D_TexInit(tex, TILE_SIZE, TILE_SIZE, TILE_TEX_FORMAT)) {
            free(tex);
            return false;
        }
        /* Linear magnification for parent tiles stretched over missing ones.
         * Linear minification for the bird's-eye view, where nearest sparkles.
         * Tiles drawn 1:1 land on texel centres, so they stay sharp either way. */
        C3D_TexSetFilter(tex, GPU_LINEAR, GPU_LINEAR);
        C3D_TexSetWrap(tex, GPU_CLAMP_TO_EDGE, GPU_CLAMP_TO_EDGE);

        Tex3DS_SubTexture *subtex = (Tex3DS_SubTexture *)malloc(sizeof(Tex3DS_SubTexture));
        if (!subtex) {
            C3D_TexDelete(tex);
            free(tex);
            return false;
        }

        subtex->width  = TILE_SIZE;
        subtex->height = TILE_SIZE;
        subtex->left   = 0.0f;
        subtex->top    = 1.0f;
        subtex->right  = 1.0f;
        subtex->bottom = 0.0f;

        slot->image.tex = tex;
        slot->image.subtex = subtex;
    }

    C3D_TexUpload(slot->image.tex, pixels);
    return true;
}
