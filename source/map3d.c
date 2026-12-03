/*
 * map3d.c  --  GPU side of the 3D vector map.
 *
 * Geometry comes from map3d_geom.c (tile frame, metres). This file moves each tile
 * into one shared frame, keeps the tiles in linear memory, and draws them with a
 * perspective camera that follows the car. The design is in docs/MAP3D.md.
 *
 *  - Tiles are built on a worker thread from the pack, then uploaded on the main
 *    thread, one per frame, so no frame waits on file reads or geometry.
 *  - Vertices are 12 bytes (16-bit decimetres and colour), in linear memory, with
 *    a budget of g_lod.budget_bytes. Least recently used tiles outside the 3x3
 *    neighbourhood are evicted first.
 *  - Culling is per tile, then per range (building group or surface), against the
 *    camera's view cone, and by distance.
 */

#include <3ds.h>
#include <citro3d.h>

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "map3d.h"
#include "map3d_geom.h"
#include "geo_tile.h"
#include "map3d_shbin.h"
#include "logging.h"
#include "hw_budget.h"

#define M3_PI 3.14159265358979323846

/* ---- budgets and tuning ---------------------------------------------------- */

/* New 3DS values. Old 3DS uses the smaller set in map3d_pick_lod(). */
#define MAP3D_BUDGET_NEW     (6u * 1024u * 1024u)  /* linear memory for tile vertices */
#define MAP3D_SLOTS          16                    /* tile slots: 3x3 plus cached neighbours */
#define MAP3D_FAR_NEW        1500.0f
#define MAP3D_FOG_START_NEW  500.0f
#define MAP3D_FOG_END_NEW    1350.0f
#define MAP3D_BUILDING_NEW   600.0f
#define MAP3D_NEAR_DETAIL_NEW 250.0f
#define MAP3D_SURFACE_NEW    1400.0f

/* Old 3DS (268 MHz ARM11, 64 MB app memory): shorter view, no markings beyond
 * 150 m, fewer buildings, and a 3 MB vertex budget with 10 slots. */
#define MAP3D_BUDGET_OLD     (3u * 1024u * 1024u)
#define MAP3D_SLOTS_OLD      10
#define MAP3D_FAR_OLD        900.0f
#define MAP3D_FOG_START_OLD  350.0f
#define MAP3D_FOG_END_OLD    800.0f
#define MAP3D_BUILDING_OLD   300.0f
#define MAP3D_NEAR_DETAIL_OLD 150.0f
#define MAP3D_SURFACE_OLD    900.0f
/* Geometry simplification on Old 3DS: road and marking lines within this many
 * metres of a straight line are merged, and footprints under the area are not drawn. */
#define MAP3D_SIMPLIFY_OLD_M      1.5f
#define MAP3D_MIN_BUILDING_OLD_M2 30.0f
#define MAP3D_ROUTE_BYTES    (32u * 1024u)         /* route ribbon, a window of about 300 points */
#define MAP3D_ROUTE_MAX_PTS  300
#define MAP3D_CAR_BYTES      (2u * 1024u)          /* car marker, 12 vertices */

#define MAP3D_NEAR_M         2.0f
/* Distances, per console: g_lod.far_m, fog_start_m (near and mid buildings keep
 * their colour), fog_end_m (ground fully horizon colour), building_max_m,
 * near_detail_m (markings and small buildings stop here), surface_max_m. */
typedef struct {
    uint32_t budget_bytes;   /* linear memory for tile vertices */
    int      slots;
    float    far_m, fog_start_m, fog_end_m, building_max_m, near_detail_m, surface_max_m;
} Map3DLod;

static Map3DLod g_lod;
static Map3DGeomOpts g_geom_opts;   /* per console, set by map3d_pick_lod */

static void map3d_pick_lod(void) {
    if (hw_is_new3ds()) {
        g_lod.budget_bytes = MAP3D_BUDGET_NEW;
        g_lod.slots = MAP3D_SLOTS;
        g_lod.far_m = MAP3D_FAR_NEW;
        g_lod.fog_start_m = MAP3D_FOG_START_NEW;
        g_lod.fog_end_m = MAP3D_FOG_END_NEW;
        g_lod.building_max_m = MAP3D_BUILDING_NEW;
        g_lod.near_detail_m = MAP3D_NEAR_DETAIL_NEW;
        g_lod.surface_max_m = MAP3D_SURFACE_NEW;
        g_geom_opts.simplify_m = 0.0f;
        g_geom_opts.min_building_m2 = 0.0f;
    } else {
        g_lod.budget_bytes = MAP3D_BUDGET_OLD;
        g_lod.slots = MAP3D_SLOTS_OLD;
        g_lod.far_m = MAP3D_FAR_OLD;
        g_lod.fog_start_m = MAP3D_FOG_START_OLD;
        g_lod.fog_end_m = MAP3D_FOG_END_OLD;
        g_lod.building_max_m = MAP3D_BUILDING_OLD;
        g_lod.near_detail_m = MAP3D_NEAR_DETAIL_OLD;
        g_lod.surface_max_m = MAP3D_SURFACE_OLD;
        g_geom_opts.simplify_m = MAP3D_SIMPLIFY_OLD_M;
        g_geom_opts.min_building_m2 = MAP3D_MIN_BUILDING_OLD_M2;
    }
}

/* Camera geometry. The horizon row and the car's row both follow from these:
 *  - the view direction is MAP3D_LOOK_DEG below the horizon, so with the vertical
 *    field of view the horizon sits about 23% down from the top of the screen;
 *  - the eye is MAP3D_PITCH_DEG above the car, and the car lies that much below
 *    the eye, so it lands about 72% down, MAP3D_PITCH_DEG - LOOK_DEG below the
 *    centre. Pitch changes move the car's row by a few per cent only. */
#define MAP3D_FOVY_RAD       1.00f     /* about 57 degrees vertical */
#define MAP3D_LOOK_DEG       16.5f
#define MAP3D_PITCH_DEG      30.0f
#define MAP3D_ROUTE_WINDOW_M 35.0f     /* re-anchor the route ribbon after this much movement */
#define MAP3D_CULL_SLACK     1.25f     /* culling margin on the view cone */

#define EARTH_R_M            6371000.0

/* The shared frame's origin is the first fix. Tiles are placed relative to it. */

/* ---- GPU vertex ------------------------------------------------------------ */

typedef struct {
    int16_t x, y, z;     /* decimetres in the owning frame */
    uint8_t r, g, b, a;
    int16_t pad;
} GpuVertex;             /* 12 bytes */

typedef char map3d_gpuvertex_size_check[(sizeof(GpuVertex) == 12) ? 1 : -1];

/* ---- tile slots ------------------------------------------------------------ */

typedef enum {
    SLOT_EMPTY = 0,
    SLOT_QUEUED,     /* waiting for the worker */
    SLOT_BUILDING,   /* the worker has it */
    SLOT_CPU_READY,  /* geometry in heap, waiting for upload */
    SLOT_GPU,        /* in linear memory and drawable */
    SLOT_MISSING     /* not in the pack, or failed */
} SlotState;

typedef struct {
    int       tx, ty;
    SlotState state;
    bool      in_view;
    uint32_t  last_used;
    double    ox, oy;            /* south west corner in the shared frame, metres */
    float     width, height, max_z;
    Map3DMesh cpu;
    Map3DBuildStats stats;
    GpuVertex *gpu;
    uint32_t  gpu_count;
    uint32_t  bytes;
    Map3DRange *ranges;
    uint32_t  range_count;
} TileSlot;

/* ---- module state ---------------------------------------------------------- */

static GeoPack *g_pack = NULL;
static bool g_ready = false;
static bool g_night = false;
static bool g_have_ref = false;
static double g_ref_lat = 0.0, g_ref_lon = 0.0;
static double g_dy = 0.0, g_dx = 0.0;   /* metres per degree of latitude and of longitude */

static TileSlot g_slots[MAP3D_SLOTS];
static uint32_t g_linear_used = 0;
static uint32_t g_frame = 0;
static int g_car_tx = 0, g_car_ty = 0;  /* the car's tile, for eviction */

static Thread g_thread = NULL;
static LightLock g_lock;
static LightEvent g_work;
static volatile bool g_run = false;

static DVLB_s *g_dvlb = NULL;
static shaderProgram_s g_prog;
static C3D_AttrInfo g_attr;
static C3D_BufInfo g_buf;
static int g_loc_mvp = -1, g_loc_tintmul = -1, g_loc_tintadd = -1, g_loc_fogcol = -1, g_loc_fogparam = -1;

static GpuVertex *g_route_vbo = NULL;
static uint32_t g_route_count = 0;
static bool g_route_valid = false;
static const Route *g_route_ptr = NULL;
static int g_route_points_seen = -1;
static float g_route_x = 0.0f, g_route_y = 0.0f;   /* shared frame origin of the route ribbon */
static float g_route_anchor_x = 0.0f, g_route_anchor_y = 0.0f;

static GpuVertex *g_sky_vbo = NULL;
static C3D_Mtx g_sky_mtx;

/* Car marker: built once at heading 0 in metres from the car, then turned and
 * moved by the model matrix each frame, so nothing is rewritten per frame. */
static GpuVertex *g_car_vbo = NULL;
static uint32_t g_car_count = 0;
static bool g_car_ok = false;               /* a fix has placed the car */
static float g_car_x = 0.0f, g_car_y = 0.0f, g_car_heading = 0.0f;

/* Camera. Positions are in the shared frame; angles in degrees. */
typedef struct {
    bool  init;
    float car_x, car_y;
    float heading;        /* compass, 0 north, clockwise */
    float pitch;          /* degrees below the horizon */
    float dist;           /* metres behind the car */
    float tgt_pitch, tgt_dist;
    float speed_mps;
} Camera;
static Camera g_cam;

static Map3DStats g_stats;

/* Diagnostics: a line per second from map3d_update, and event lines for uploads
 * and evictions. Counters reset each second. */
static struct {
    uint32_t t_ms, seconds;
    uint32_t evicts, uploads, stalls;
    uint32_t draw_tiles, draw_ranges, draw_ground;
    float    car_clip[4];
} g_dbg;

/* ---- helpers --------------------------------------------------------------- */

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

/* Route identity for change detection: the point count, or -1 without a route. */
static int route_seen_count(const Route *r) { return r ? r->point_count : -1; }

static void tile_sw_corner(int tx, int ty, double *lat_s, double *lon_w)
{
    const double n = 32768.0;
    *lon_w = tx / n * 360.0 - 180.0;
    *lat_s = atan(sinh(M3_PI * (1.0 - 2.0 * (ty + 1) / n))) * 180.0 / M3_PI;
}

static void to_frame(double lat, double lon, double *x, double *y)
{
    *x = (lon - g_ref_lon) * g_dx;
    *y = (lat - g_ref_lat) * g_dy;
}

static uint64_t now_ticks(void) { return svcGetSystemTick(); }

static float ms_since(uint64_t t0)
{
    /* The ARM11 system tick runs at 268.111856 MHz. */
    return (float)((double)(now_ticks() - t0) / 268111.856);
}

static bool cam_eye_basis(float eye_off, Camera *cam, float *ex, float *ey, float *ez,
                          float rx[3], float ux[3], float fx[3])
{
    float h = cam->heading * (float)(M3_PI / 180.0);
    float fwd_hx = sinf(h), fwd_hy = cosf(h);
    float p = cam->pitch * (float)(M3_PI / 180.0);
    float cp = cosf(p), sp = sinf(p);

    /* Eye: behind the car, above it. */
    float eyex = cam->car_x - fwd_hx * cp * cam->dist;
    float eyey = cam->car_y - fwd_hy * cp * cam->dist;
    float eyez = sp * cam->dist;

    /* Look a fixed angle below the horizon, not at the car, so the car sits low on
     * the screen and the horizon shows near the top, as on Japanese car navigation
     * units. See the geometry note at MAP3D_FOVY_RAD. */
    float lp = MAP3D_LOOK_DEG * (float)(M3_PI / 180.0);
    float dirx = fwd_hx * cosf(lp), diry = fwd_hy * cosf(lp), dirz = -sinf(lp);
    float len = sqrtf(dirx * dirx + diry * diry + dirz * dirz);
    dirx /= len; diry /= len; dirz /= len;

    /* Right is the horizontal perpendicular, to the east when facing north. */
    float rxv = fwd_hy, ryv = -fwd_hx, rzv = 0.0f;
    float rl = sqrtf(rxv * rxv + ryv * ryv);
    rxv /= rl; ryv /= rl;

    /* Up = right x forward. */
    float uxv = ryv * dirz - rzv * diry;
    float uyv = rzv * dirx - rxv * dirz;
    float uzv = rxv * diry - ryv * dirx;

    /* Stereo: shift the eye along right. */
    eyex += rxv * eye_off;
    eyey += ryv * eye_off;

    *ex = eyex; *ey = eyey; *ez = eyez;
    rx[0] = rxv; rx[1] = ryv; rx[2] = rzv;
    ux[0] = uxv; ux[1] = uyv; ux[2] = uzv;
    fx[0] = dirx; fx[1] = diry; fx[2] = dirz;
    return true;
}

/* Frustum: a box is out if all its corners lie beyond one plane. Corners are
 * tested in camera space, with a slack margin on the view cone. */
static bool box_visible(float eyex, float eyey, float eyez,
                        const float r[3], const float u[3], const float f[3],
                        float x0, float y0, float z0, float x1, float y1, float z1)
{
    const float tanv = tanf(MAP3D_FOVY_RAD * 0.5f) * MAP3D_CULL_SLACK;
    const float tanh_ = tanv * (400.0f / 240.0f);
    int out_l = 0, out_r = 0, out_t = 0, out_b = 0, out_n = 0, out_f = 0;
    for (int k = 0; k < 8; k++) {
        float px = (k & 1) ? x1 : x0;
        float py = (k & 2) ? y1 : y0;
        float pz = (k & 4) ? z1 : z0;
        float dx = px - eyex, dy = py - eyey, dz = pz - eyez;
        float xc = dx * r[0] + dy * r[1] + dz * r[2];
        float yc = dx * u[0] + dy * u[1] + dz * u[2];
        float zf = dx * f[0] + dy * f[1] + dz * f[2];
        if (zf < MAP3D_NEAR_M) out_n++;
        if (zf > g_lod.far_m) out_f++;
        if (xc > zf * tanh_) out_r++;
        if (xc < -zf * tanh_) out_l++;
        if (yc > zf * tanv) out_t++;
        if (yc < -zf * tanv) out_b++;
    }
    return !(out_n == 8 || out_f == 8 || out_l == 8 || out_r == 8 || out_t == 8 || out_b == 8);
}

/* Distance from the car to the nearest point of a box on the ground. */
static float box_dist(float cx, float cy, float x0, float y0, float x1, float y1)
{
    float dx = cx < x0 ? x0 - cx : (cx > x1 ? cx - x1 : 0.0f);
    float dy = cy < y0 ? y0 - cy : (cy > y1 ? cy - y1 : 0.0f);
    return sqrtf(dx * dx + dy * dy);
}

/* ---- tile lifecycle -------------------------------------------------------- */

/* Linear memory from an evicted tile is kept until the next map3d_draw. The GPU
 * may still be reading the last frame's draw calls. map3d_draw runs after
 * C3D_FrameBegin, which waits for that frame, so the memory is safe to free there. */
#define MAP3D_RETIRE_MAX 16
static void *g_retired[MAP3D_RETIRE_MAX];
static int g_retired_n = 0;

static void drain_retired(void)
{
    for (int i = 0; i < g_retired_n; i++) linearFree(g_retired[i]);
    g_retired_n = 0;
}

/* Frees the slot's vertex data. With defer, the memory waits in g_retired, and
 * the caller has checked there is room. */
static void free_slot_gpu(TileSlot *s, bool defer)
{
    if (s->gpu) {
        if (defer) g_retired[g_retired_n++] = s->gpu;
        else linearFree(s->gpu);
        g_linear_used -= s->bytes;
    }
    free(s->ranges);
    s->gpu = NULL;
    s->ranges = NULL;
    s->range_count = 0;
    s->gpu_count = 0;
    s->bytes = 0;
}

static void reset_slot(TileSlot *s, bool defer)
{
    free_slot_gpu(s, defer);
    map3d_mesh_free(&s->cpu);
    s->state = SLOT_EMPTY;
    s->in_view = false;
}

/* Distance in tiles from the car's tile (the larger of the two axes). */
static int tile_distance(int tx, int ty)
{
    int dx = tx - g_car_tx, dy = ty - g_car_ty;
    if (dx < 0) dx = -dx;
    if (dy < 0) dy = -dy;
    return dx > dy ? dx : dy;
}

/* The tile to evict: the farthest from the car among resident tiles that are not in
 * view, the least recently used among equals. Only tiles that hold vertices are
 * candidates, so each eviction frees memory and the callers loops always end. */
static TileSlot *pick_victim(void)
{
    if (g_retired_n >= MAP3D_RETIRE_MAX) return NULL;
    TileSlot *best = NULL;
    int best_d = -1;
    for (int i = 0; i < g_lod.slots; i++) {
        TileSlot *s = &g_slots[i];
        if (s->in_view || s->state != SLOT_GPU || s->bytes == 0) continue;
        int d = tile_distance(s->tx, s->ty);
        if (!best || d > best_d || (d == best_d && s->last_used < best->last_used)) {
            best = s;
            best_d = d;
        }
    }
    return best;
}

static TileSlot *find_slot(int tx, int ty)
{
    for (int i = 0; i < g_lod.slots; i++)
        if (g_slots[i].state != SLOT_EMPTY && g_slots[i].tx == tx && g_slots[i].ty == ty)
            return &g_slots[i];
    return NULL;
}

/* A slot for a tile that is not resident: an empty one, else a missing one (it holds
 * no memory), else the farthest tile outside the view. NULL if none is free. */
static TileSlot *acquire_slot(int tx, int ty)
{
    for (int i = 0; i < g_lod.slots; i++)
        if (g_slots[i].state == SLOT_EMPTY) {
            g_slots[i].tx = tx; g_slots[i].ty = ty;
            return &g_slots[i];
        }
    for (int i = 0; i < g_lod.slots; i++)
        if (g_slots[i].state == SLOT_MISSING && !g_slots[i].in_view) {
            reset_slot(&g_slots[i], false);
            g_slots[i].tx = tx; g_slots[i].ty = ty;
            return &g_slots[i];
        }
    TileSlot *v = pick_victim();
    if (!v) return NULL;
    reset_slot(v, true);
    v->tx = tx; v->ty = ty;
    return v;
}

/* ---- worker thread --------------------------------------------------------- */

static void build_slot(TileSlot *s)
{
    GeoTile t;
    bool ok = geo_pack_load(g_pack, s->tx, s->ty, &t);
    if (ok) {
        ok = map3d_geom_tile_opts(&t, &s->cpu, &s->stats, &g_geom_opts);
        geo_tile_free(&t);
    }
    if (!ok) log_write("[MAP3D] tile %d,%d could not be read from the pack, skipped\n", s->tx, s->ty);
    LightLock_Lock(&g_lock);
    if (ok) {
        double sw_lat, sw_lon;
        tile_sw_corner(s->tx, s->ty, &sw_lat, &sw_lon);
        double ox, oy;
        to_frame(sw_lat, sw_lon, &ox, &oy);
        s->ox = ox; s->oy = oy;
        s->state = SLOT_CPU_READY;
    } else {
        map3d_mesh_free(&s->cpu);
        s->state = SLOT_MISSING;
    }
    LightLock_Unlock(&g_lock);
}

static void worker_main(void *arg)
{
    (void)arg;
    for (;;) {
        TileSlot *job = NULL;
        bool run;
        LightLock_Lock(&g_lock);
        run = g_run;
        if (run) {
            for (int i = 0; i < g_lod.slots; i++) {
                if (g_slots[i].state == SLOT_QUEUED) {
                    g_slots[i].state = SLOT_BUILDING;
                    job = &g_slots[i];
                    break;
                }
            }
        }
        LightLock_Unlock(&g_lock);
        if (!run) break;
        if (!job) { LightEvent_Wait(&g_work); continue; }
        build_slot(job);
    }
}

/* Uploads a finished tile to linear memory at the given detail level. */
static void commit_upload(TileSlot *s, int level)
{
    uint32_t count = map3d_kept_vertices(&s->cpu, level);
    uint32_t bytes = count * (uint32_t)sizeof(GpuVertex);
    GpuVertex *gpu = (GpuVertex *)linearAlloc(bytes ? bytes : 12);
    if (!gpu) return;               /* try again next frame */

    Map3DRange *rng = NULL;
    if (s->cpu.range_count) {
        rng = (Map3DRange *)malloc(sizeof(Map3DRange) * s->cpu.range_count);
        if (!rng) { linearFree(gpu); return; }
    }

    uint32_t out = 0, nr = 0;
    float maxz = 0.0f;
    for (uint32_t r = 0; r < s->cpu.range_count; r++) {
        const Map3DRange *src = &s->cpu.ranges[r];
        if (!map3d_range_kept(src, level)) continue;
        for (uint32_t i = 0; i < src->count; i++) {
            const Map3DVertex *v = &s->cpu.verts[src->first + i];
            GpuVertex *o = &gpu[out + i];
            float xd = roundf(v->x * 10.0f), yd = roundf(v->y * 10.0f), zd = roundf(v->z * 10.0f);
            o->x = (int16_t)clampf(xd, -32767.0f, 32767.0f);
            o->y = (int16_t)clampf(yd, -32767.0f, 32767.0f);
            o->z = (int16_t)clampf(zd, -32767.0f, 32767.0f);
            o->r = v->r; o->g = v->g; o->b = v->b; o->a = 0xFF;
            o->pad = 0;
        }
        rng[nr] = *src;
        rng[nr].first = out;
        out += src->count;
        nr++;
        if (src->max_z > maxz) maxz = src->max_z;
    }
    GSPGPU_FlushDataCache(gpu, bytes ? bytes : 12);

    s->gpu = gpu;
    s->gpu_count = out;
    s->bytes = bytes;
    s->ranges = rng;
    s->range_count = nr;
    s->max_z = maxz;
    s->width = 0.0f;
    s->height = 0.0f;
    /* Tile size: the ground quad is the first range, so its bounds are the tile. */
    if (s->range_count && s->ranges[0].part == MAP3D_PART_GROUND) {
        s->width = s->ranges[0].max_x;
        s->height = s->ranges[0].max_y;
    }
    g_linear_used += bytes;
    s->last_used = g_frame;
    map3d_mesh_free(&s->cpu);

    LightLock_Lock(&g_lock);
    s->state = SLOT_GPU;
    LightLock_Unlock(&g_lock);
    g_dbg.uploads++;
    log_write("[MAP3D] upload %d,%d level=%d verts=%u KB=%u used=%u KB\n",
              s->tx, s->ty, level, out, bytes / 1024, g_linear_used / 1024);
}

/* Moves one finished tile from heap to linear memory. A tile that left the view while
 * it was built is dropped. Memory comes from the farthest tiles outside the view. If
 * even that does not fit the tile, it is uploaded at a lower detail level. If no
 * level fits, it waits for a later frame. Every loop here ends: each eviction frees a
 * tile with memory, and the search stops when none is left. */
static void upload_one(void)
{
    TileSlot *s = NULL;
    for (int i = 0; i < g_lod.slots; i++) {
        TileSlot *c = &g_slots[i];
        if (c->state != SLOT_CPU_READY) continue;
        if (!c->in_view) {
            LightLock_Lock(&g_lock);
            c->state = SLOT_EMPTY;
            LightLock_Unlock(&g_lock);
            map3d_mesh_free(&c->cpu);
            continue;
        }
        if (!s || tile_distance(c->tx, c->ty) < tile_distance(s->tx, s->ty)) s = c;
    }
    if (!s) return;

    for (;;) {
        uint32_t bytes = map3d_kept_vertices(&s->cpu, 0) * (uint32_t)sizeof(GpuVertex);
        if (g_linear_used + bytes <= g_lod.budget_bytes) { commit_upload(s, 0); return; }
        TileSlot *v = pick_victim();
        if (!v) break;
        log_write("[MAP3D] evict %d,%d (%u KB) for %d,%d (%u KB) used=%u KB\n",
                  v->tx, v->ty, v->bytes / 1024, s->tx, s->ty, bytes / 1024, g_linear_used / 1024);
        g_dbg.evicts++;
        reset_slot(v, true);
    }
    for (int level = 1; level < MAP3D_DETAIL_LEVELS; level++) {
        uint32_t bytes = map3d_kept_vertices(&s->cpu, level) * (uint32_t)sizeof(GpuVertex);
        if (g_linear_used + bytes <= g_lod.budget_bytes) { commit_upload(s, level); return; }
    }
    g_dbg.stalls++;
}

/* Converts metres to decimetre GPU vertices. */
static void mesh_to_gpu(const Map3DMesh *m, GpuVertex *dst)
{
    for (uint32_t i = 0; i < m->count; i++) {
        const Map3DVertex *v = &m->verts[i];
        GpuVertex *o = &dst[i];
        o->x = (int16_t)clampf(roundf(v->x * 10.0f), -32767.0f, 32767.0f);
        o->y = (int16_t)clampf(roundf(v->y * 10.0f), -32767.0f, 32767.0f);
        o->z = (int16_t)clampf(roundf(v->z * 10.0f), -32767.0f, 32767.0f);
        o->r = v->r; o->g = v->g; o->b = v->b; o->a = 0xFF;
        o->pad = 0;
    }
}

/* ---- route ribbon ---------------------------------------------------------- */

static void rebuild_route(const Route *route, double car_x, double car_y)
{
    g_route_count = 0;
    g_route_valid = false;
    if (!route || route->point_count < 2) return;

    /* The point nearest the car sets the window. */
    int n = route->point_count;
    int nearest = 0;
    double best = 1e30;
    for (int i = 0; i < n; i++) {
        double x, y;
        to_frame(route->lat_e6[i] * 1e-6, route->lon_e6[i] * 1e-6, &x, &y);
        double d = (x - car_x) * (x - car_x) + (y - car_y) * (y - car_y);
        if (d < best) { best = d; nearest = i; }
    }
    int i0 = nearest - 40; if (i0 < 0) i0 = 0;
    int i1 = i0 + MAP3D_ROUTE_MAX_PTS - 1; if (i1 >= n) i1 = n - 1;
    int cnt = i1 - i0 + 1;
    if (cnt < 2) return;

    static float xs[MAP3D_ROUTE_MAX_PTS], ys[MAP3D_ROUTE_MAX_PTS];
    for (int k = 0; k < cnt; k++) {
        double x, y;
        to_frame(route->lat_e6[i0 + k] * 1e-6, route->lon_e6[i0 + k] * 1e-6, &x, &y);
        xs[k] = (float)(x - car_x);
        ys[k] = (float)(y - car_y);
    }

    Map3DMesh m;
    map3d_mesh_init(&m);
    if (!map3d_geom_route(xs, ys, cnt, 0.0f, &m) || m.count == 0) { map3d_mesh_free(&m); return; }
    if (m.count * sizeof(GpuVertex) > MAP3D_ROUTE_BYTES) { map3d_mesh_free(&m); return; }

    mesh_to_gpu(&m, g_route_vbo);
    GSPGPU_FlushDataCache(g_route_vbo, m.count * (u32)sizeof(GpuVertex));
    g_route_count = m.count;
    g_route_x = (float)car_x;
    g_route_y = (float)car_y;
    g_route_anchor_x = (float)car_x;
    g_route_anchor_y = (float)car_y;
    g_route_valid = true;
    map3d_mesh_free(&m);
}

/* ---- sky ------------------------------------------------------------------- */

/* Screen row of the horizon, in pixels from the top of the 240-row screen. From
 * the camera: a ray LOOK degrees below the horizon is tan(LOOK) / tan(FOV/2)
 * of the half height below the centre. */
static int16_t horizon_row(void)
{
    const float look = MAP3D_LOOK_DEG * (float)(M3_PI / 180.0);
    const float hz = 120.0f * (1.0f - tanf(look) / tanf(MAP3D_FOVY_RAD * 0.5f));
    return (int16_t)lroundf(hz);
}

static void build_sky(void)
{
    /* A top colour that grades to the horizon colour at the horizon row, then flat
     * to the bottom of the screen. The ground fades to the horizon colour, so the
     * line is where the ground ends. Positions are screen pixels, y down. */
    const uint8_t top[3] = { 0x2A, 0x6F, 0xD0 }, hz[3] = { 0xC8, 0xE2, 0xF4 };
    const uint8_t ntop[3] = { 0x04, 0x08, 0x20 }, nhz[3] = { 0x20, 0x30, 0x62 };
    const uint8_t *t = g_night ? ntop : top;
    const uint8_t *h = g_night ? nhz : hz;
    const int16_t band = horizon_row();
    /* Corners: 0 top left, 1 top right, 2 band right, 3 band left, 4 bottom right, 5 bottom left. */
    GpuVertex c[6] = {
        { 0,   0,    0, t[0], t[1], t[2], 0xFF, 0 },
        { 400, 0,    0, t[0], t[1], t[2], 0xFF, 0 },
        { 400, band, 0, h[0], h[1], h[2], 0xFF, 0 },
        { 0,   band, 0, h[0], h[1], h[2], 0xFF, 0 },
        { 400, 240,  0, h[0], h[1], h[2], 0xFF, 0 },
        { 0,   240,  0, h[0], h[1], h[2], 0xFF, 0 },
    };
    const int idx[12] = { 0, 1, 2, 0, 2, 3,  3, 2, 4, 3, 4, 5 };
    for (int i = 0; i < 12; i++) g_sky_vbo[i] = c[idx[i]];
    GSPGPU_FlushDataCache(g_sky_vbo, sizeof(GpuVertex) * 12);
}

/* ---- car marker ------------------------------------------------------------ */

static void build_car_marker(void)
{
    g_car_count = 0;
    Map3DMesh m;
    map3d_mesh_init(&m);
    if (!map3d_geom_car(0.0f, MAP3D_CAR_LIFT_M, &m) || m.count == 0 ||
        m.count * sizeof(GpuVertex) > MAP3D_CAR_BYTES) {
        map3d_mesh_free(&m);
        return;
    }
    mesh_to_gpu(&m, g_car_vbo);
    GSPGPU_FlushDataCache(g_car_vbo, m.count * (u32)sizeof(GpuVertex));
    g_car_count = m.count;
    map3d_mesh_free(&m);
}

/* ---- public API ------------------------------------------------------------ */

bool map3d_init(const char *pack_path)
{
    map3d_pick_lod();
    if (g_ready) return true;
    g_pack = geo_pack_open(pack_path ? pack_path : GEO_PACK_PATH);
    if (!g_pack) return false;
    log_write("[MAP3D] init %s budget=%u KB slots=%d far=%.0f m\n",
              hw_is_new3ds() ? "new3ds" : "old3ds", g_lod.budget_bytes / 1024, g_lod.slots,
              (double)g_lod.far_m);

    g_dvlb = DVLB_ParseFile((u32 *)map3d_shbin, map3d_shbin_size);
    if (!g_dvlb) { geo_pack_close(g_pack); g_pack = NULL; return false; }
    shaderProgramInit(&g_prog);
    shaderProgramSetVsh(&g_prog, &g_dvlb->DVLE[0]);
    g_loc_mvp = shaderInstanceGetUniformLocation(g_prog.vertexShader, "mvp");
    g_loc_tintmul = shaderInstanceGetUniformLocation(g_prog.vertexShader, "tintmul");
    g_loc_tintadd = shaderInstanceGetUniformLocation(g_prog.vertexShader, "tintadd");
    g_loc_fogcol = shaderInstanceGetUniformLocation(g_prog.vertexShader, "fogcol");
    g_loc_fogparam = shaderInstanceGetUniformLocation(g_prog.vertexShader, "fogparam");

    AttrInfo_Init(&g_attr);
    AttrInfo_AddLoader(&g_attr, 0, GPU_SHORT, 3);
    AttrInfo_AddLoader(&g_attr, 1, GPU_UNSIGNED_BYTE, 4);

    g_route_vbo = (GpuVertex *)linearAlloc(MAP3D_ROUTE_BYTES);
    g_sky_vbo = (GpuVertex *)linearAlloc(sizeof(GpuVertex) * 12);
    g_car_vbo = (GpuVertex *)linearAlloc(MAP3D_CAR_BYTES);
    if (!g_route_vbo || !g_sky_vbo || !g_car_vbo) {
        map3d_shutdown();
        return false;
    }
    Mtx_OrthoTilt(&g_sky_mtx, 0.0f, 400.0f, 240.0f, 0.0f, 0.0f, 1.0f, true);
    g_night = false;
    build_sky();
    build_car_marker();

    memset(g_slots, 0, sizeof g_slots);
    for (int i = 0; i < g_lod.slots; i++) g_slots[i].state = SLOT_EMPTY;

    LightLock_Init(&g_lock);
    LightEvent_Init(&g_work, RESET_ONESHOT);
    g_run = true;
    g_thread = threadCreate(worker_main, NULL, 32 * 1024, 0x3E, -2, false);
    if (!g_thread) {
        g_run = false;
        map3d_shutdown();
        return false;
    }
    g_ready = true;
    return true;
}

void map3d_shutdown(void)
{
    if (g_thread) {
        LightLock_Lock(&g_lock);
        g_run = false;
        LightLock_Unlock(&g_lock);
        LightEvent_Signal(&g_work);
        threadJoin(g_thread, U64_MAX);
        threadFree(g_thread);
        g_thread = NULL;
    }
    drain_retired();
    for (int i = 0; i < g_lod.slots; i++) {
        free_slot_gpu(&g_slots[i], false);
        map3d_mesh_free(&g_slots[i].cpu);
        g_slots[i].state = SLOT_EMPTY;
    }
    g_linear_used = 0;
    if (g_route_vbo) linearFree(g_route_vbo);
    if (g_sky_vbo) linearFree(g_sky_vbo);
    if (g_car_vbo) linearFree(g_car_vbo);
    g_route_vbo = NULL;
    g_sky_vbo = NULL;
    g_car_vbo = NULL;
    g_car_count = 0;
    g_car_ok = false;
    if (g_dvlb) {
        shaderProgramFree(&g_prog);
        DVLB_Free(g_dvlb);
        g_dvlb = NULL;
    }
    if (g_pack) {
        geo_pack_close(g_pack);
        g_pack = NULL;
    }
    g_ready = false;
    g_have_ref = false;
    g_cam.init = false;
    g_route_valid = false;
}

bool map3d_ready(void) { return g_ready; }

void map3d_update(const Map3DView *view, u32 dt_ms)
{
    if (!g_ready || !view) return;
    if (view->night != g_night) {
        g_night = view->night;
        build_sky();
    }
    g_frame++;

    g_dbg.t_ms += dt_ms;
    if (g_dbg.t_ms >= 1000) {
        unsigned st[6] = {0, 0, 0, 0, 0, 0};
        uint32_t gpu_bytes = 0;
        int in_view = 0;
        for (int i = 0; i < g_lod.slots; i++) {
            st[g_slots[i].state]++;
            if (g_slots[i].in_view) in_view++;
            if (g_slots[i].state == SLOT_GPU) gpu_bytes += g_slots[i].bytes;
        }
        g_dbg.seconds++;
        log_write("[MAP3D] t=%us gpu=%u KB used=%u KB budget=%u KB slots=%d in_view=%d "
                  "E%u Q%u B%u C%u G%u M%u evict=%u upload=%u stall=%u "
                  "draw tiles=%u ranges=%u ground=%u car_clip=(%.2f %.2f %.2f %.2f) "
                  "cam=(%.1f %.1f) dist=%.1f pitch=%.1f head=%.1f fix=%d\n",
                  (unsigned)g_dbg.seconds, gpu_bytes / 1024, g_linear_used / 1024,
                  g_lod.budget_bytes / 1024, g_lod.slots, in_view,
                  st[0], st[1], st[2], st[3], st[4], st[5],
                  g_dbg.evicts, g_dbg.uploads, g_dbg.stalls,
                  g_dbg.draw_tiles, g_dbg.draw_ranges, g_dbg.draw_ground,
                  g_dbg.car_clip[0], g_dbg.car_clip[1], g_dbg.car_clip[2], g_dbg.car_clip[3],
                  g_cam.car_x, g_cam.car_y, g_cam.dist, g_cam.pitch, g_cam.heading,
                  view->has_fix ? 1 : 0);
        g_dbg.t_ms = 0;
        g_dbg.evicts = g_dbg.uploads = g_dbg.stalls = 0;
        g_dbg.draw_tiles = g_dbg.draw_ranges = g_dbg.draw_ground = 0;
    }

    if (!view->has_fix) return;

    if (!g_have_ref) {
        g_have_ref = true;
        g_ref_lat = view->lat;
        g_ref_lon = view->lon;
        g_dy = EARTH_R_M * M3_PI / 180.0;
        g_dx = g_dy * cos(g_ref_lat * M3_PI / 180.0);
    }

    /* Car in the shared frame. The marker uses the fix itself, not the smoothed
     * camera position, so it stays on the map. */
    double cx, cy;
    to_frame(view->lat, view->lon, &cx, &cy);
    g_car_x = (float)cx;
    g_car_y = (float)cy;
    g_car_heading = view->heading_deg;
    g_car_ok = true;

    /* Camera targets by context: further at speed, closer and steeper at a turn. */
    float speed = view->speed_mps > 0.0f ? view->speed_mps : 0.0f;
    float sf = clampf((speed - 8.0f) / 14.0f, 0.0f, 1.0f);
    float dist = 45.0f + 20.0f * sf;
    float pitch = MAP3D_PITCH_DEG - 0.5f * sf;
    if (view->next_turn_m >= 0.0f && view->next_turn_m < 300.0f) {
        dist *= 0.8f;
        pitch += 1.0f;   /* a little steeper at a turn; keeps the car's row near 72% */
    }

    float dt = dt_ms * 0.001f;
    if (dt > 0.5f) dt = 0.5f;
    if (!g_cam.init) {
        g_cam.init = true;
        g_cam.car_x = (float)cx;
        g_cam.car_y = (float)cy;
        g_cam.heading = view->heading_deg;
        g_cam.dist = dist;
        g_cam.pitch = pitch;
    } else {
        float a = 1.0f - expf(-dt * 5.0f);
        float dxm = (float)cx - g_cam.car_x, dym = (float)cy - g_cam.car_y;
        if (dxm * dxm + dym * dym > 200.0f * 200.0f) {   /* jump: snap */
            g_cam.car_x = (float)cx; g_cam.car_y = (float)cy;
        } else {
            g_cam.car_x += dxm * a;
            g_cam.car_y += dym * a;
        }
        float dh = view->heading_deg - g_cam.heading;
        while (dh > 180.0f) dh -= 360.0f;
        while (dh < -180.0f) dh += 360.0f;
        g_cam.heading += dh * (1.0f - expf(-dt * 4.0f));
        while (g_cam.heading < 0.0f) g_cam.heading += 360.0f;
        while (g_cam.heading >= 360.0f) g_cam.heading -= 360.0f;
        g_cam.dist += (dist - g_cam.dist) * (1.0f - expf(-dt * 2.0f));
        g_cam.pitch += (pitch - g_cam.pitch) * (1.0f - expf(-dt * 2.0f));
    }
    g_cam.speed_mps = speed;

    /* Route ribbon: rebuilt when the route changes or the car has moved on. */
    int seen = route_seen_count(view->route);
    bool moved = (g_route_anchor_x - g_cam.car_x) * (g_route_anchor_x - g_cam.car_x) +
                 (g_route_anchor_y - g_cam.car_y) * (g_route_anchor_y - g_cam.car_y) >
                 MAP3D_ROUTE_WINDOW_M * MAP3D_ROUTE_WINDOW_M;
    if (view->route != g_route_ptr || seen != g_route_points_seen || moved || !g_route_valid) {
        g_route_ptr = view->route;
        g_route_points_seen = seen;
        rebuild_route(view->route, g_cam.car_x, g_cam.car_y);
    }

    /* The 3x3 neighbourhood, car tile first. Every resident tile in it is marked in
     * view before any slot is taken, so an eviction can never take a needed tile. */
    int ctx, cty;
    geo_tile_index(view->lat, view->lon, &ctx, &cty);
    g_car_tx = ctx;
    g_car_ty = cty;
    for (int i = 0; i < g_lod.slots; i++) g_slots[i].in_view = false;
    static const int order[9][2] = { {0,0}, {1,0}, {-1,0}, {0,1}, {0,-1}, {1,1}, {-1,1}, {1,-1}, {-1,-1} };
    int want_x[9], want_y[9], nwant = 0;
    for (int k = 0; k < 9; k++) {
        int tx = ctx + order[k][0], ty = cty + order[k][1];
        if (!geo_pack_has_tile(g_pack, tx, ty)) continue;
        want_x[nwant] = tx;
        want_y[nwant] = ty;
        nwant++;
        TileSlot *s = find_slot(tx, ty);
        if (s) {
            s->in_view = true;
            if (s->state == SLOT_GPU) s->last_used = g_frame;
        }
    }
    for (int k = 0; k < nwant; k++) {
        if (find_slot(want_x[k], want_y[k])) continue;
        TileSlot *s = acquire_slot(want_x[k], want_y[k]);
        if (!s) continue;
        s->in_view = true;
        LightLock_Lock(&g_lock);
        s->state = SLOT_QUEUED;
        LightLock_Unlock(&g_lock);
        LightEvent_Signal(&g_work);
    }
    /* Cancel queued work that is no longer needed (the worker never takes these). */
    LightLock_Lock(&g_lock);
    for (int i = 0; i < g_lod.slots; i++)
        if (g_slots[i].state == SLOT_QUEUED && !g_slots[i].in_view) g_slots[i].state = SLOT_EMPTY;
    LightLock_Unlock(&g_lock);

    upload_one();
}

void map3d_draw(C3D_RenderTarget *target, float iod)
{
    if (!g_ready || !target || !g_cam.init) return;
    drain_retired();
    uint64_t t0 = now_ticks();

    float eyex, eyey, eyez, r[3], u[3], f[3];
    cam_eye_basis(iod * 0.5f, &g_cam, &eyex, &eyey, &eyez, r, u, f);
    /* Look point: along the view direction, far ahead of the eye. */

    /* View rows: right, up, back. Eye space is right-handed, as the 3DS wants. */
    C3D_Mtx proj, view, pv, model, mvp;
    Mtx_PerspTilt(&proj, MAP3D_FOVY_RAD, C3D_AspectRatioTop, MAP3D_NEAR_M, g_lod.far_m, false);
    Mtx_Identity(&view);
    view.r[0].x = r[0]; view.r[0].y = r[1]; view.r[0].z = r[2];
    view.r[0].w = -(r[0] * eyex + r[1] * eyey + r[2] * eyez);
    view.r[1].x = u[0]; view.r[1].y = u[1]; view.r[1].z = u[2];
    view.r[1].w = -(u[0] * eyex + u[1] * eyey + u[2] * eyez);
    view.r[2].x = -f[0]; view.r[2].y = -f[1]; view.r[2].z = -f[2];
    view.r[2].w = f[0] * eyex + f[1] * eyey + f[2] * eyez;
    Mtx_Multiply(&pv, &proj, &view);
    for (int r = 0; r < 4; r++)
        g_dbg.car_clip[r] = pv.r[r].x * g_car_x + pv.r[r].y * g_car_y + pv.r[r].z * 1.0f + pv.r[r].w;

    C3D_FrameDrawOn(target);
    C3D_RenderTargetClear(target, C3D_CLEAR_DEPTH, 0, 0);

    C3D_BindProgram(&g_prog);
    C3D_SetAttrInfo(&g_attr);
    /* The sky band is in screen space, and its winding is not the map's, so it is
     * drawn without culling; the geometry below is culled back-face. */
    C3D_CullFace(GPU_CULL_NONE);
    C3D_AlphaBlend(GPU_BLEND_ADD, GPU_BLEND_ADD, GPU_ONE, GPU_ZERO, GPU_ONE, GPU_ZERO);
    C3D_TexEnv *env = C3D_GetTexEnv(0);
    C3D_TexEnvInit(env);
    C3D_TexEnvSrc(env, C3D_Both, GPU_PRIMARY_COLOR, 0, 0);
    C3D_TexEnvFunc(env, C3D_Both, GPU_REPLACE);
    for (int i = 1; i < 6; i++) C3D_TexEnvInit(C3D_GetTexEnv(i));

    /* Horizon colour for fog, and the day or night tint. */
    float hzr = g_night ? 0x20 / 255.0f : 0xC8 / 255.0f;
    float hzg = g_night ? 0x30 / 255.0f : 0xE2 / 255.0f;
    float hzb = g_night ? 0x62 / 255.0f : 0xF4 / 255.0f;
    float fogscale = 1.0f / (g_lod.fog_end_m - g_lod.fog_start_m);
    float fogoff = -g_lod.fog_start_m * fogscale;
    C3D_FVUnifSet(GPU_VERTEX_SHADER, g_loc_fogcol, hzr, hzg, hzb, 0.0f);

    /* Sky band: no fog, no depth. */
    C3D_FVUnifMtx4x4(GPU_VERTEX_SHADER, g_loc_mvp, &g_sky_mtx);
    C3D_FVUnifSet(GPU_VERTEX_SHADER, g_loc_tintmul, 1.0f, 1.0f, 1.0f, 0.0f);
    C3D_FVUnifSet(GPU_VERTEX_SHADER, g_loc_tintadd, 0.0f, 0.0f, 0.0f, 0.0f);
    C3D_FVUnifSet(GPU_VERTEX_SHADER, g_loc_fogparam, 0.0f, 0.0f, 0.0f, 0.0f);
    C3D_DepthTest(false, GPU_ALWAYS, GPU_WRITE_COLOR);
    BufInfo_Init(&g_buf);
    BufInfo_Add(&g_buf, g_sky_vbo, sizeof(GpuVertex), 2, 0x10);
    C3D_SetBufInfo(&g_buf);
    C3D_DrawArrays(GPU_TRIANGLES, 0, 12);

    /* Geometry. The depth buffer is cleared to 0, which is the far plane on the
     * 3DS, so a nearer fragment has the larger value (citro3d's default test). */
    C3D_CullFace(GPU_CULL_BACK_CCW);
    C3D_DepthTest(true, GPU_GREATER, GPU_WRITE_ALL);
    C3D_FVUnifSet(GPU_VERTEX_SHADER, g_loc_fogparam, fogscale, fogoff, 0.0f, 0.0f);
    float tmr = g_night ? 0.36f : 1.0f, tmg = g_night ? 0.44f : 1.0f, tmb = g_night ? 0.66f : 1.0f;
    float tar = g_night ? 0.02f : 0.0f, tag = g_night ? 0.03f : 0.0f, tab = g_night ? 0.08f : 0.0f;
    C3D_FVUnifSet(GPU_VERTEX_SHADER, g_loc_tintmul, tmr, tmg, tmb, 0.0f);
    C3D_FVUnifSet(GPU_VERTEX_SHADER, g_loc_tintadd, tar, tag, tab, 0.0f);

    uint32_t roads = 0, buildings = 0, tris = 0, tiles = 0;
    float cx = g_cam.car_x, cy = g_cam.car_y;
    for (int i = 0; i < g_lod.slots; i++) {
        TileSlot *s = &g_slots[i];
        if (s->state != SLOT_GPU) continue;
        float x0 = (float)s->ox, y0 = (float)s->oy;
        float x1 = x0 + s->width, y1 = y0 + s->height;
        if (!box_visible(eyex, eyey, eyez, r, u, f, x0, y0, 0.0f, x1, y1, s->max_z)) continue;
        if (box_dist(cx, cy, x0, y0, x1, y1) > g_lod.surface_max_m) continue;
        tiles++;

        /* Model: decimetres to metres, then the tile's offset. */
        Mtx_Identity(&model);
        model.r[0].x = 0.1f; model.r[0].w = (float)s->ox;
        model.r[1].y = 0.1f; model.r[1].w = (float)s->oy;
        model.r[2].z = 0.1f;
        Mtx_Multiply(&mvp, &pv, &model);
        C3D_FVUnifMtx4x4(GPU_VERTEX_SHADER, g_loc_mvp, &mvp);

        BufInfo_Init(&g_buf);
        BufInfo_Add(&g_buf, s->gpu, sizeof(GpuVertex), 2, 0x10);
        C3D_SetBufInfo(&g_buf);

        for (uint32_t k = 0; k < s->range_count; k++) {
            const Map3DRange *rg = &s->ranges[k];
            if (rg->part == MAP3D_PART_ROUTE) continue;
            float rx0 = x0 + rg->min_x * 1.0f, ry0 = y0 + rg->min_y, rx1 = x0 + rg->max_x, ry1 = y0 + rg->max_y;
            if (!box_visible(eyex, eyey, eyez, r, u, f, rx0, ry0, 0.0f, rx1, ry1, rg->max_z)) continue;
            float d = box_dist(cx, cy, rx0, ry0, rx1, ry1);
            if (rg->part == MAP3D_PART_BUILDING) {
                if (d > g_lod.building_max_m) continue;
                if (rg->detail == MAP3D_DETAIL_NEAR && d > g_lod.near_detail_m) continue;
            } else if (rg->part == MAP3D_PART_MARK) {
                if (d > g_lod.near_detail_m) continue;
            } else if (d > g_lod.surface_max_m) {
                continue;
            }
            C3D_DrawArrays(GPU_TRIANGLES, (int)rg->first, (int)rg->count);
            g_dbg.draw_ranges++;
            if (rg->part == MAP3D_PART_GROUND) g_dbg.draw_ground++;
            tris += rg->count / 3;
            if (rg->part == MAP3D_PART_ROAD) roads++;
            if (rg->part == MAP3D_PART_BUILDING) buildings++;
        }
        s->last_used = g_frame;
        g_dbg.draw_tiles++;
    }

    /* Route ribbon and car marker, on top of the roads. Both are drawn without
     * culling, so their winding does not matter, and without fog, so they stay
     * saturated at any distance. Their colours are kept bright at night. */
    C3D_CullFace(GPU_CULL_NONE);
    C3D_FVUnifSet(GPU_VERTEX_SHADER, g_loc_fogparam, 0.0f, 0.0f, 0.0f, 0.0f);
    const float lit = g_night ? 1.2f : 1.0f;
    C3D_FVUnifSet(GPU_VERTEX_SHADER, g_loc_tintmul, lit, lit, lit, 0.0f);
    C3D_FVUnifSet(GPU_VERTEX_SHADER, g_loc_tintadd, 0.0f, 0.0f, 0.0f, 0.0f);

    if (g_route_valid && g_route_count) {
        Mtx_Identity(&model);
        model.r[0].x = 0.1f; model.r[0].w = g_route_x;
        model.r[1].y = 0.1f; model.r[1].w = g_route_y;
        model.r[2].z = 0.1f;
        Mtx_Multiply(&mvp, &pv, &model);
        C3D_FVUnifMtx4x4(GPU_VERTEX_SHADER, g_loc_mvp, &mvp);
        BufInfo_Init(&g_buf);
        BufInfo_Add(&g_buf, g_route_vbo, sizeof(GpuVertex), 2, 0x10);
        C3D_SetBufInfo(&g_buf);
        C3D_DrawArrays(GPU_TRIANGLES, 0, (int)g_route_count);
        tris += g_route_count / 3;
    }

    /* Car marker: the mesh is at heading 0, so the model turns it by the heading
     * (east = sin, north = cos, as the camera's forward vector) and moves it to
     * the car. */
    if (g_car_ok && g_car_count) {
        const float hr = g_car_heading * (float)(M3_PI / 180.0);
        const float sh = sinf(hr), ch = cosf(hr);
        Mtx_Identity(&model);
        model.r[0].x = 0.1f * ch;  model.r[0].y = 0.1f * sh;  model.r[0].w = g_car_x;
        model.r[1].x = -0.1f * sh; model.r[1].y = 0.1f * ch;  model.r[1].w = g_car_y;
        model.r[2].z = 0.1f;
        Mtx_Multiply(&mvp, &pv, &model);
        C3D_FVUnifMtx4x4(GPU_VERTEX_SHADER, g_loc_mvp, &mvp);
        BufInfo_Init(&g_buf);
        BufInfo_Add(&g_buf, g_car_vbo, sizeof(GpuVertex), 2, 0x10);
        C3D_SetBufInfo(&g_buf);
        C3D_DrawArrays(GPU_TRIANGLES, 0, (int)g_car_count);
        tris += g_car_count / 3;
    }

    C3D_DepthTest(false, GPU_ALWAYS, GPU_WRITE_COLOR);
    /* Back to citro3d's default blend, which citro2d draws with. The map is opaque,
     * but the glyph quads after it are not, so ONE/ZERO here turns text into blocks. */
    C3D_AlphaBlend(GPU_BLEND_ADD, GPU_BLEND_ADD, GPU_SRC_ALPHA, GPU_ONE_MINUS_SRC_ALPHA, GPU_SRC_ALPHA, GPU_ONE_MINUS_SRC_ALPHA);
    /* The depth values are the map's; clear them so citro2d's depth ordering starts fresh. */
    C3D_RenderTargetClear(target, C3D_CLEAR_DEPTH, 0, 0);
    g_stats.frame_ms = ms_since(t0);
    g_stats.triangles = tris;
    g_stats.roads_drawn = roads;
    g_stats.buildings_drawn = buildings;
    g_stats.tiles_loaded = tiles;
}

void map3d_stats(Map3DStats *out)
{
    if (!out) return;
    unsigned loaded = 0;
    for (int i = 0; i < g_lod.slots; i++)
        if (g_slots[i].state == SLOT_GPU) loaded++;
    g_stats.tiles_loaded = loaded;
    *out = g_stats;
}
