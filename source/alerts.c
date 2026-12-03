/*
 * alerts.c  --  Road alerts: data pack, direction-aware lookup, personal marks,
 * and building a pack from an Overpass reply.
 *
 * The usual failure of a radius check is warning about a camera behind you or on
 * the other side of a divided road. So a point only counts as ahead when it lies
 * in a corridor along the direction of travel, or on the active route, and when
 * its own direction matches. See the notes on classify_point.
 *
 * All distances here come from a flat projection around the car. Nothing looked
 * at is more than a couple of kilometres away, where that's good to under a
 * metre, and it needs no trigonometry per point.
 */

#include "alerts.h"

#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define DEG2RAD ((float)M_PI / 180.0f)
#define RAD2DEG (180.0f / (float)M_PI)

/* Metres per 1e-5 degree of latitude. */
#define M_PER_E5 1.11195f

/* Cells kept per pack. A little over the 3 x 3 window, so that crossing a cell
 * boundary and straight back doesn't read the same cells again. */
#define CACHE_SLOTS  16
#define CACHE_BUDGET (256u * 1024u)

/* How far ahead anything is looked for. The window of cells always reaches this
 * far, since each cell is about 2 km across. */
#define HORIZON_M 1500.0f

/* Corridor when there's no route. It widens with distance to allow for bends, but
 * is capped below the gap to a parallel road. A point with no direction can't be
 * told from one across the road, so it gets a narrow fixed corridor instead. */
#define CORRIDOR_BASE_M    30.0f
#define CORRIDOR_PER_M     0.12f
#define CORRIDOR_MAX_M     70.0f
#define CORRIDOR_NODIR_M   18.0f
#define HEADING_TOLERANCE  40.0f

/* Corridor around an active route. The line follows our own carriageway, and big
 * roads put cameras a fair way off the centre of it. */
#define ROUTE_CORRIDOR_M       35.0f
#define ROUTE_CORRIDOR_NODIR_M 25.0f
#define ROUTE_TOLERANCE        50.0f
#define SLICE_MAX              256

/* An alert counts as passed this far behind the car, or once the car has moved
 * this far back away from its closest approach, for a car that turned off. */
#define PASS_BEHIND_M 10.0f
#define PASS_GROWN_M  60.0f

/* It can fire again only once this far away, so GPS jitter while passing can't
 * set it off twice. */
#define RESET_M 200.0f

#define FIRED_MAX 32
#define FIRED_SAME_E5 14    /* about 15 m: the same thing, from either pack */

/* Don't start warning on a fix too poor to tell the road, or when stopped, where
 * the heading means nothing. */
#define FIRE_MIN_SPEED_MPS 1.5f
#define FIRE_MAX_ACCURACY_M 75.0f

/* Speed limit matching */
#define LIMIT_MATCH_M      30.0f
#define LIMIT_MATCH_MAX_M  45.0f
#define LIMIT_TOLERANCE    40.0f
#define LIMIT_TIE_M        8.0f
#define LIMIT_HOLD_M       150.0f
#define OVER_FIXES         2
#define OVER_EDGE_GAP_MS   30000u

#define LIVE_TIMEOUT_MS 5000u

/* ---- small helpers ----------------------------------------------------- */

static uint16_t get_u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static int16_t  get_i16(const uint8_t *p) { return (int16_t)get_u16(p); }
static uint32_t get_u32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static int32_t get_i32(const uint8_t *p) { return (int32_t)get_u32(p); }

static void put_u16(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}
static void put_u32(uint8_t *p, uint32_t v) {
    put_u16(p, v & 0xFFFF);
    put_u16(p + 2, v >> 16);
}

/* Nibble table: small, and the index check only runs when a pack is opened. */
static uint32_t crc32_update(uint32_t crc, const uint8_t *data, size_t size) {
    static const uint32_t table[16] = {
        0x00000000, 0x1DB71064, 0x3B6E20C8, 0x26D930AC, 0x76DC4190, 0x6B6B51F4, 0x4DB26158, 0x5005713C,
        0xEDB88320, 0xF00F9344, 0xD6D6A3E8, 0xCB61B38C, 0x9B64C2B0, 0x86D3D2D4, 0xA00AE278, 0xBDBDF21C
    };
    for (size_t i = 0; i < size; i++) {
        crc = table[(crc ^ data[i]) & 0x0F] ^ (crc >> 4);
        crc = table[(crc ^ (data[i] >> 4)) & 0x0F] ^ (crc >> 4);
    }
    return crc;
}

static uint32_t crc32_of(const uint8_t *data, size_t size) {
    return ~crc32_update(0xFFFFFFFFu, data, size);
}

static int32_t round_e5(double degrees) {
    return (int32_t)floor(degrees * 100000.0 + 0.5);
}

/* Smallest angle between two bearings, 0-180. */
static float angle_between(float a, float b) {
    float d = fmodf(fabsf(a - b), 360.0f);
    return d > 180.0f ? 360.0f - d : d;
}

static bool direction_matches(int mode, float dir_deg, float travel_deg, float tolerance) {
    float d = angle_between(dir_deg, travel_deg);
    if (mode == ALERT_DIR_ONEWAY) return d <= tolerance;
    if (mode == ALERT_DIR_AXIS) return d <= tolerance || d >= 180.0f - tolerance;
    return true;
}

static float dir_byte_to_deg(uint8_t d) { return (float)d * 360.0f / 256.0f; }

static uint8_t deg_to_dir_byte(float deg) {
    float d = fmodf(deg, 360.0f);
    if (d < 0.0f) d += 360.0f;
    return (uint8_t)((int)(d * 256.0f / 360.0f + 0.5f) & 0xFF);
}

static uint32_t cell_key(int32_t lat_e5, int32_t lon_e5) {
    uint32_t row = (uint32_t)((lat_e5 + 9000000) / ALERTS_CELL_E5);
    uint32_t col = (uint32_t)((lon_e5 + 18000000) / ALERTS_CELL_E5);
    return (row << 16) | col;
}

static int32_t cell_lat0(uint32_t key) { return (int32_t)(key >> 16) * ALERTS_CELL_E5 - 9000000; }
static int32_t cell_lon0(uint32_t key) { return (int32_t)(key & 0xFFFF) * ALERTS_CELL_E5 - 18000000; }

const char *alerts_type_name(AlertType type) {
    switch (type) {
        case ALERT_CAMERA:    return "Speed camera";
        case ALERT_RED_LIGHT: return "Red light camera";
        case ALERT_BUMP:      return "Speed bump";
        case ALERT_RUMBLE:    return "Rumble strip";
        case ALERT_SIGNAL:    return "Traffic lights";
        case ALERT_HAZARD:    return "Your mark";
        default:              return "";
    }
}

/* Later at low speed, earlier at high speed. A camera warns in time to read the
 * limit and ease off. A bump needs only enough to brake for it. */
float alerts_warn_distance_m(AlertType type, float speed_mps) {
    float seconds, low, high;

    if (speed_mps < 0.0f) speed_mps = 0.0f;
    switch (type) {
        case ALERT_CAMERA:
        case ALERT_RED_LIGHT: seconds = 18.0f; low = 200.0f; high = 900.0f; break;
        case ALERT_HAZARD:    seconds = 12.0f; low = 120.0f; high = 500.0f; break;
        default:              seconds = 8.0f;  low = 80.0f;  high = 300.0f; break;
    }

    float d = speed_mps * seconds;
    return d < low ? low : (d > high ? high : d);
}

/* ---- pack reading ------------------------------------------------------ */

typedef struct {
    uint32_t key;
    bool     used;
    uint16_t points;
    uint16_t segments;
    uint8_t *data;       /* NULL for a cell that failed its checksum */
    uint32_t bytes;
    uint32_t last_use;
} CacheSlot;

struct AlertsPack {
    AlertsIo       io;
    FILE          *file;
    AlertsPackInfo info;
    uint8_t       *index;
    uint32_t       cached_bytes;
    uint32_t       tick;
    uint32_t       bad_cells;
    CacheSlot      slots[CACHE_SLOTS];
};

const char *alerts_error_text(AlertsError err) {
    switch (err) {
        case ALERTS_OK:          return "ok";
        case ALERTS_ERR_IO:      return "can't read file";
        case ALERTS_ERR_MAGIC:   return "not an alerts pack";
        case ALERTS_ERR_VERSION: return "unsupported pack version";
        case ALERTS_ERR_HEADER:  return "bad header";
        case ALERTS_ERR_INDEX:   return "bad index";
        case ALERTS_ERR_CRC:     return "index checksum mismatch";
        case ALERTS_ERR_MEMORY:  return "out of memory";
        default:                 return "unknown";
    }
}

static AlertsError check_index(const AlertsPack *pack) {
    const AlertsPackInfo *info = &pack->info;
    uint32_t offset = ALERTS_HEADER_SIZE + info->cell_count * ALERTS_INDEX_ENTRY;
    uint32_t points = 0, segments = 0, last_key = 0;

    for (uint32_t i = 0; i < info->cell_count; i++) {
        const uint8_t *entry = pack->index + i * ALERTS_INDEX_ENTRY;
        uint32_t row = get_u16(entry), col = get_u16(entry + 2);
        uint32_t key = (row << 16) | col;
        uint32_t cell_points = get_u16(entry + 8), cell_segments = get_u16(entry + 10);
        uint32_t bytes = cell_points * ALERTS_POINT_SIZE + cell_segments * ALERTS_SEG_SIZE;

        if (row > 9000 || col > 18000) return ALERTS_ERR_INDEX;
        if (i > 0 && key <= last_key) return ALERTS_ERR_INDEX;
        if (get_u32(entry + 4) != offset) return ALERTS_ERR_INDEX;
        if (bytes == 0 || bytes > ALERTS_MAX_CELL_BYTES) return ALERTS_ERR_INDEX;

        last_key = key;
        offset += bytes;
        points += cell_points;
        segments += cell_segments;
    }

    if (offset != info->file_size) return ALERTS_ERR_INDEX;
    if (points != info->point_count || segments != info->seg_count) return ALERTS_ERR_INDEX;
    return ALERTS_OK;
}

AlertsError alerts_pack_open(AlertsPack **out, const AlertsIo *io) {
    uint8_t header[ALERTS_HEADER_SIZE];

    if (!out || !io || !io->read_at) return ALERTS_ERR_IO;
    *out = NULL;

    if (io->size < ALERTS_HEADER_SIZE) return ALERTS_ERR_HEADER;
    if (!io->read_at(io->ctx, 0, header, ALERTS_HEADER_SIZE)) return ALERTS_ERR_IO;
    if (memcmp(header, "3DAL", 4) != 0) return ALERTS_ERR_MAGIC;

    uint16_t version = get_u16(header + 4);
    if (version != ALERTS_PACK_VERSION) return ALERTS_ERR_VERSION;
    if (get_u16(header + 6) != ALERTS_HEADER_SIZE) return ALERTS_ERR_HEADER;

    uint32_t cell_count = get_u32(header + 8);
    uint32_t file_size = get_u32(header + 20);
    if (cell_count > ALERTS_MAX_CELLS) return ALERTS_ERR_HEADER;
    if (file_size != io->size) return ALERTS_ERR_HEADER;

    uint32_t index_size = cell_count * ALERTS_INDEX_ENTRY;
    if (file_size < ALERTS_HEADER_SIZE || file_size - ALERTS_HEADER_SIZE < index_size) {
        return ALERTS_ERR_HEADER;
    }

    AlertsPack *pack = (AlertsPack *)calloc(1, sizeof(AlertsPack));
    if (!pack) return ALERTS_ERR_MEMORY;

    pack->io = *io;
    pack->info.version = version;
    pack->info.cell_count = cell_count;
    pack->info.point_count = get_u32(header + 12);
    pack->info.seg_count = get_u32(header + 16);
    pack->info.file_size = file_size;
    pack->info.built_unix = get_u32(header + 28);
    pack->info.lat_min_e5 = get_i32(header + 32);
    pack->info.lon_min_e5 = get_i32(header + 36);
    pack->info.lat_max_e5 = get_i32(header + 40);
    pack->info.lon_max_e5 = get_i32(header + 44);
    memcpy(pack->info.source, header + 48, 64);
    pack->info.source[64] = '\0';

    if (index_size > 0) {
        pack->index = (uint8_t *)malloc(index_size);
        if (!pack->index) {
            free(pack);
            return ALERTS_ERR_MEMORY;
        }
        if (!io->read_at(io->ctx, ALERTS_HEADER_SIZE, pack->index, index_size)) {
            alerts_pack_close(pack);
            return ALERTS_ERR_IO;
        }
    }

    uint8_t zero[4] = {0, 0, 0, 0};
    uint32_t crc = crc32_update(0xFFFFFFFFu, header, 24);
    crc = crc32_update(crc, zero, 4);
    crc = crc32_update(crc, header + 28, ALERTS_HEADER_SIZE - 28);
    if (index_size > 0) crc = crc32_update(crc, pack->index, index_size);
    if (~crc != get_u32(header + 24)) {
        alerts_pack_close(pack);
        return ALERTS_ERR_CRC;
    }

    AlertsError err = check_index(pack);
    if (err != ALERTS_OK) {
        alerts_pack_close(pack);
        return err;
    }

    *out = pack;
    return ALERTS_OK;
}

static bool file_read_at(void *ctx, uint32_t offset, void *dst, uint32_t n) {
    FILE *f = (FILE *)ctx;
    if (fseek(f, (long)offset, SEEK_SET) != 0) return false;
    return fread(dst, 1, n, f) == n;
}

AlertsError alerts_pack_open_file(AlertsPack **out, const char *path) {
    if (!out || !path) return ALERTS_ERR_IO;
    *out = NULL;

    FILE *f = fopen(path, "rb");
    if (!f) return ALERTS_ERR_IO;

    long size = -1;
    if (fseek(f, 0, SEEK_END) == 0) size = ftell(f);
    if (size < 0) {
        fclose(f);
        return ALERTS_ERR_IO;
    }

    AlertsIo io;
    io.read_at = file_read_at;
    io.ctx = f;
    io.size = (uint32_t)size;

    AlertsError err = alerts_pack_open(out, &io);
    if (err != ALERTS_OK) {
        fclose(f);
        return err;
    }
    (*out)->file = f;
    return ALERTS_OK;
}

void alerts_pack_close(AlertsPack *pack) {
    if (!pack) return;
    for (int i = 0; i < CACHE_SLOTS; i++) free(pack->slots[i].data);
    free(pack->index);
    if (pack->file) fclose(pack->file);
    free(pack);
}

const AlertsPackInfo *alerts_pack_info(const AlertsPack *pack) { return pack ? &pack->info : NULL; }

uint32_t alerts_pack_ram_bytes(const AlertsPack *pack) {
    if (!pack) return 0;
    return (uint32_t)sizeof(AlertsPack) + pack->info.cell_count * ALERTS_INDEX_ENTRY + pack->cached_bytes;
}

uint32_t alerts_pack_bad_cells(const AlertsPack *pack) { return pack ? pack->bad_cells : 0; }

static const uint8_t *find_index_entry(const AlertsPack *pack, uint32_t key) {
    uint32_t low = 0, high = pack->info.cell_count;

    while (low < high) {
        uint32_t mid = low + (high - low) / 2;
        const uint8_t *entry = pack->index + mid * ALERTS_INDEX_ENTRY;
        uint32_t k = ((uint32_t)get_u16(entry) << 16) | get_u16(entry + 2);
        if (k == key) return entry;
        if (k < key) low = mid + 1;
        else high = mid;
    }
    return NULL;
}

static void drop_slot(AlertsPack *pack, CacheSlot *slot) {
    pack->cached_bytes -= slot->bytes;
    free(slot->data);
    memset(slot, 0, sizeof(*slot));
}

/* Oldest cell not used by the current fix, or NULL if they all are. */
static CacheSlot *oldest_slot(AlertsPack *pack) {
    CacheSlot *best = NULL;
    for (int i = 0; i < CACHE_SLOTS; i++) {
        CacheSlot *s = &pack->slots[i];
        if (!s->used || s->last_use == pack->tick) continue;
        if (!best || s->last_use < best->last_use) best = s;
    }
    return best;
}

static CacheSlot *load_cell(AlertsPack *pack, uint32_t key) {
    CacheSlot *slot = NULL;

    for (int i = 0; i < CACHE_SLOTS; i++) {
        CacheSlot *s = &pack->slots[i];
        if (s->used && s->key == key) {
            s->last_use = pack->tick;
            return s;
        }
        if (!s->used && !slot) slot = s;
    }

    const uint8_t *entry = find_index_entry(pack, key);
    if (!entry) return NULL;

    uint32_t points = get_u16(entry + 8), segments = get_u16(entry + 10);
    uint32_t bytes = points * ALERTS_POINT_SIZE + segments * ALERTS_SEG_SIZE;

    while (!slot || pack->cached_bytes + bytes > CACHE_BUDGET) {
        CacheSlot *old = oldest_slot(pack);
        if (!old) return NULL;
        drop_slot(pack, old);
        slot = old;
    }

    uint8_t *data = (uint8_t *)malloc(bytes);
    if (!data) return NULL;

    /* A bad cell stays in the cache as empty: reading it again every fix would
     * only make a damaged SD card slower. */
    slot->used = true;
    slot->key = key;
    slot->last_use = pack->tick;

    bool ok = pack->io.read_at(pack->io.ctx, get_u32(entry + 4), data, bytes) &&
              (crc32_of(data, bytes) & 0xFFFF) == get_u16(entry + 12);
    if (!ok) {
        free(data);
        pack->bad_cells++;
        return slot;
    }

    slot->data = data;
    slot->bytes = bytes;
    slot->points = (uint16_t)points;
    slot->segments = (uint16_t)segments;
    pack->cached_bytes += bytes;
    return slot;
}

/* ---- engine ------------------------------------------------------------ */

typedef struct {
    int32_t lat_e5;
    int32_t lon_e5;
    uint8_t type;
    uint8_t mode;
    uint8_t dir;
} AlertMark;

typedef struct {
    bool     used;
    bool     passed;
    bool     seen;
    bool     via_route;
    uint8_t  type;
    int32_t  lat_e5;
    int32_t  lon_e5;
    int      limit_kmh;
    float    distance_m;
    float    closest_m;
    uint32_t order;
} FiredEntry;

/* The route ahead, in metres from the car. */
typedef struct {
    int   count;
    float x[SLICE_MAX];
    float y[SLICE_MAX];
    float along[SLICE_MAX];
    float min_x, max_x, min_y, max_y;
} RouteSlice;

typedef struct {
    const uint8_t *data;
    int     points;
    int     segments;
    int32_t lat0;
    int32_t lon0;
} WindowCell;

struct AlertsEngine {
    AlertsPack *packs[ALERTS_MAX_PACKS];
    bool        enabled[ALERT_TYPE_COUNT];
    int         over_margin_kmh;

    AlertMark   marks[ALERTS_MAX_MARKS];
    int         mark_count;

    FiredEntry  fired[FIRED_MAX];
    uint32_t    fired_order;
    float       fired_nearest_m;

    AlertsResult result;
    float       upcoming_d[ALERTS_MAX_UPCOMING];

    RouteSlice  slice;

    /* Frame of reference for the current fix */
    int32_t     me_lat_e5;
    int32_t     me_lon_e5;
    float       m_per_e5_lon;
    float       heading_x, heading_y;
    bool        has_heading;
    bool        use_route;
    float       progress_m;

    int         held_limit;
    int32_t     held_lat_e5;
    int32_t     held_lon_e5;
    int         over_count;
    uint64_t    last_over_edge_ms;
    bool        over_edge_sent;
    uint64_t    last_fix_ms;
};

AlertsEngine *alerts_engine_new(void) {
    AlertsEngine *e = (AlertsEngine *)calloc(1, sizeof(AlertsEngine));
    if (!e) return NULL;

    for (int i = 1; i < ALERT_TYPE_COUNT; i++) e->enabled[i] = true;
    /* Lights are visible and everywhere: an alert for each would be noise. */
    e->enabled[ALERT_SIGNAL] = false;
    e->over_margin_kmh = 3;
    return e;
}

void alerts_engine_free(AlertsEngine *e) { free(e); }

void alerts_engine_set_pack(AlertsEngine *e, int slot, AlertsPack *pack) {
    if (e && slot >= 0 && slot < ALERTS_MAX_PACKS) e->packs[slot] = pack;
}

void alerts_engine_set_type_enabled(AlertsEngine *e, AlertType type, bool enabled) {
    if (e && type > ALERT_NONE && type < ALERT_TYPE_COUNT) e->enabled[type] = enabled;
}

bool alerts_engine_type_enabled(const AlertsEngine *e, AlertType type) {
    return e && type > ALERT_NONE && type < ALERT_TYPE_COUNT && e->enabled[type];
}

void alerts_engine_set_over_margin(AlertsEngine *e, int kmh) {
    if (e && kmh >= 0) e->over_margin_kmh = kmh;
}

const AlertsResult *alerts_engine_result(const AlertsEngine *e) { return e ? &e->result : NULL; }

static void to_local(const AlertsEngine *e, int32_t lat_e5, int32_t lon_e5, float *x, float *y) {
    *x = (float)(lon_e5 - e->me_lon_e5) * e->m_per_e5_lon;
    *y = (float)(lat_e5 - e->me_lat_e5) * M_PER_E5;
}

static void build_slice(AlertsEngine *e, const Route *route, const NavState *nav) {
    RouteSlice *s = &e->slice;

    s->count = 0;
    s->min_x = s->min_y = 1e9f;
    s->max_x = s->max_y = -1e9f;

    int first = nav->segment < 0 ? 0 : nav->segment;
    for (int i = first; i < route->point_count && s->count < SLICE_MAX; i++) {
        float x = (float)((route->lon_e6[i] - e->me_lon_e5 * 10) / 10) * e->m_per_e5_lon;
        float y = (float)((route->lat_e6[i] - e->me_lat_e5 * 10) / 10) * M_PER_E5;

        s->x[s->count] = x;
        s->y[s->count] = y;
        s->along[s->count] = route->along_m[i];
        s->count++;

        if (x < s->min_x) s->min_x = x;
        if (x > s->max_x) s->max_x = x;
        if (y < s->min_y) s->min_y = y;
        if (y > s->max_y) s->max_y = y;

        if (route->along_m[i] - nav->progress_m > HORIZON_M) break;
    }
}

/*
 * Is this point on the road ahead of the car?
 *
 * With a route, that means close to the line ahead of us and facing the way the
 * line goes there, and the distance is measured along the line. Without one, it
 * means inside a corridor along the heading. Either way the point's direction
 * has to agree: this is what rejects a camera on the far carriageway, which can
 * be nearer the car than its own road's edge, and a bump in a side street.
 */
static bool classify_point(const AlertsEngine *e, float x, float y, int mode, float dir_deg,
                           float *distance, bool *via_route) {
    if (e->use_route) {
        const RouteSlice *s = &e->slice;
        float margin = ROUTE_CORRIDOR_M + 10.0f;

        if (x < s->min_x - margin || x > s->max_x + margin ||
            y < s->min_y - margin || y > s->max_y + margin) {
            return false;
        }

        float best = 1e18f, best_along = 0.0f, best_dx = 0.0f, best_dy = 0.0f;
        for (int i = 0; i + 1 < s->count; i++) {
            float ax = s->x[i], ay = s->y[i];
            float dx = s->x[i + 1] - ax, dy = s->y[i + 1] - ay;
            float len2 = dx * dx + dy * dy;
            float t = len2 > 0.0f ? ((x - ax) * dx + (y - ay) * dy) / len2 : 0.0f;
            if (t < 0.0f) t = 0.0f;
            if (t > 1.0f) t = 1.0f;
            float ex = ax + t * dx - x, ey = ay + t * dy - y;
            float d2 = ex * ex + ey * ey;
            if (d2 < best) {
                best = d2;
                best_along = s->along[i] + t * (s->along[i + 1] - s->along[i]);
                best_dx = dx;
                best_dy = dy;
            }
        }

        float corridor = mode == ALERT_DIR_NONE ? ROUTE_CORRIDOR_NODIR_M : ROUTE_CORRIDOR_M;
        if (best > corridor * corridor) return false;

        float ahead = best_along - e->progress_m;
        if (ahead <= 0.0f || ahead > HORIZON_M) return false;

        if (mode != ALERT_DIR_NONE) {
            float travel = atan2f(best_dx, best_dy) * RAD2DEG;
            if (!direction_matches(mode, dir_deg, travel, ROUTE_TOLERANCE)) return false;
        }

        *distance = ahead;
        *via_route = true;
        return true;
    }

    if (!e->has_heading) return false;

    float along = x * e->heading_x + y * e->heading_y;
    if (along <= 0.0f || along > HORIZON_M) return false;

    float cross = fabsf(x * e->heading_y - y * e->heading_x);
    float corridor = CORRIDOR_NODIR_M;
    if (mode != ALERT_DIR_NONE) {
        corridor = CORRIDOR_BASE_M + along * CORRIDOR_PER_M;
        if (corridor > CORRIDOR_MAX_M) corridor = CORRIDOR_MAX_M;
    }
    if (cross > corridor) return false;

    if (mode != ALERT_DIR_NONE) {
        float travel = atan2f(e->heading_x, e->heading_y) * RAD2DEG;
        if (!direction_matches(mode, dir_deg, travel, HEADING_TOLERANCE)) return false;
    }

    *distance = sqrtf(x * x + y * y);
    *via_route = false;
    return true;
}

static FiredEntry *find_fired(AlertsEngine *e, int32_t lat_e5, int32_t lon_e5, int type) {
    for (int i = 0; i < FIRED_MAX; i++) {
        FiredEntry *f = &e->fired[i];
        if (!f->used || f->type != type) continue;
        if (abs(f->lat_e5 - lat_e5) <= FIRED_SAME_E5 && abs(f->lon_e5 - lon_e5) <= FIRED_SAME_E5) {
            return f;
        }
    }
    return NULL;
}

/* A free entry, or the one that can best be forgotten. */
static FiredEntry *new_fired(AlertsEngine *e) {
    FiredEntry *oldest = &e->fired[0];

    for (int i = 0; i < FIRED_MAX; i++) {
        FiredEntry *f = &e->fired[i];
        if (!f->used) return f;
        if ((f->passed && !oldest->passed) ||
            (f->passed == oldest->passed && f->order < oldest->order)) {
            oldest = f;
        }
    }
    return oldest;
}

static void add_upcoming(AlertsEngine *e, int32_t lat_e5, int32_t lon_e5, int type, bool ahead, float d) {
    AlertsResult *r = &e->result;
    int slot = r->upcoming_count;

    if (slot >= ALERTS_MAX_UPCOMING) {
        slot = 0;
        for (int i = 1; i < ALERTS_MAX_UPCOMING; i++) {
            if (e->upcoming_d[i] > e->upcoming_d[slot]) slot = i;
        }
        if (e->upcoming_d[slot] <= d) return;
    } else {
        r->upcoming_count++;
    }

    r->upcoming[slot].lat_e5 = lat_e5;
    r->upcoming[slot].lon_e5 = lon_e5;
    r->upcoming[slot].type = (uint8_t)type;
    r->upcoming[slot].ahead = ahead;
    e->upcoming_d[slot] = d;
}

static void consider_point(AlertsEngine *e, int32_t lat_e5, int32_t lon_e5, int type, int mode,
                           uint8_t dir, int limit, float speed_mps, bool can_fire) {
    AlertsResult *r = &e->result;
    float x, y, distance = 0.0f;
    bool via_route = false;

    if (type <= ALERT_NONE || type >= ALERT_TYPE_COUNT || !e->enabled[type]) return;

    to_local(e, lat_e5, lon_e5, &x, &y);
    if (fabsf(x) > HORIZON_M || fabsf(y) > HORIZON_M) return;

    float straight = sqrtf(x * x + y * y);
    if (straight > HORIZON_M) return;

    bool ahead = classify_point(e, x, y, mode, dir_byte_to_deg(dir), &distance, &via_route);
    add_upcoming(e, lat_e5, lon_e5, type, ahead, ahead ? distance : straight);
    if (!ahead) return;

    FiredEntry *entry = find_fired(e, lat_e5, lon_e5, type);
    if (entry) {
        if (entry->passed) return;
        entry->seen = true;
        entry->distance_m = distance;
        entry->via_route = via_route;
        if (distance < entry->closest_m) entry->closest_m = distance;
    } else if (can_fire && distance <= alerts_warn_distance_m((AlertType)type, speed_mps)) {
        entry = new_fired(e);
        memset(entry, 0, sizeof(*entry));
        entry->used = true;
        entry->seen = true;
        entry->type = (uint8_t)type;
        entry->lat_e5 = lat_e5;
        entry->lon_e5 = lon_e5;
        entry->limit_kmh = limit;
        entry->distance_m = distance;
        entry->closest_m = distance;
        entry->via_route = via_route;
        entry->order = ++e->fired_order;

        /* Two at once get one beep, for the nearer. */
        if (!r->fired_now || distance < e->fired_nearest_m) {
            r->fired_now = true;
            r->fired_type = (AlertType)type;
            e->fired_nearest_m = distance;
        }
    }

    if (r->next.type == ALERT_NONE || distance < r->next.distance_m) {
        r->next.type = (AlertType)type;
        r->next.lat_e5 = lat_e5;
        r->next.lon_e5 = lon_e5;
        r->next.distance_m = distance;
        r->next.limit_kmh = limit;
        r->next.via_route = via_route;
    }
}

static void update_fired(AlertsEngine *e) {
    AlertsResult *r = &e->result;

    memset(&r->active, 0, sizeof(r->active));

    for (int i = 0; i < FIRED_MAX; i++) {
        FiredEntry *f = &e->fired[i];
        if (!f->used) continue;

        float x, y;
        to_local(e, f->lat_e5, f->lon_e5, &x, &y);
        float straight = sqrtf(x * x + y * y);

        if (f->passed) {
            if (straight > RESET_M) f->used = false;
            continue;
        }

        if (!f->seen) {
            f->distance_m = straight;
            f->via_route = false;
            if (straight < f->closest_m) f->closest_m = straight;

            bool behind = e->has_heading &&
                          x * e->heading_x + y * e->heading_y < -PASS_BEHIND_M;
            if (behind || straight > f->closest_m + PASS_GROWN_M) {
                f->passed = true;
                if (straight > RESET_M) f->used = false;
                continue;
            }
        }
        f->seen = false;

        if (r->active.type == ALERT_NONE || f->distance_m < r->active.distance_m) {
            r->active.type = (AlertType)f->type;
            r->active.lat_e5 = f->lat_e5;
            r->active.lon_e5 = f->lon_e5;
            r->active.distance_m = f->distance_m;
            r->active.limit_kmh = f->limit_kmh;
            r->active.via_route = f->via_route;
        }
    }
}

/*
 * The limit on the road the car is on. Near a parallel road both can be in range:
 * direction settles most of it, then distance, and then the higher limit, since a
 * false over-speed warning from the service road beside a motorway is worse than
 * a slightly late one.
 */
static int find_limit(AlertsEngine *e, const WindowCell *cells, int cell_count, float accuracy_m) {
    float reach = LIMIT_MATCH_M + (accuracy_m > 0.0f ? accuracy_m * 0.5f : 0.0f);
    if (reach > LIMIT_MATCH_MAX_M) reach = LIMIT_MATCH_MAX_M;

    float travel = e->has_heading ? atan2f(e->heading_x, e->heading_y) * RAD2DEG : 0.0f;
    float best_score = 1e9f;
    int best_limit = 0;

    for (int c = 0; c < cell_count; c++) {
        const WindowCell *cell = &cells[c];
        const uint8_t *p = cell->data + cell->points * ALERTS_POINT_SIZE;

        for (int i = 0; i < cell->segments; i++, p += ALERTS_SEG_SIZE) {
            int32_t a_lat = cell->lat0 + get_i16(p + 2), a_lon = cell->lon0 + get_i16(p);
            int32_t d_lat = get_i16(p + 6), d_lon = get_i16(p + 4);
            int limit = p[8];
            int flags = p[9];
            if (limit == 0) continue;

            float ax, ay;
            to_local(e, a_lat, a_lon, &ax, &ay);
            float dx = (float)d_lon * e->m_per_e5_lon, dy = (float)d_lat * M_PER_E5;

            /* Rough reject: chunks are under 300 m long. */
            if (fabsf(ax) > 400.0f || fabsf(ay) > 400.0f) continue;

            float len2 = dx * dx + dy * dy;
            if (len2 <= 0.0f) continue;
            float t = -(ax * dx + ay * dy) / len2;
            if (t < 0.0f) t = 0.0f;
            if (t > 1.0f) t = 1.0f;
            float ex = ax + t * dx, ey = ay + t * dy;
            float d = sqrtf(ex * ex + ey * ey);
            if (d > reach) continue;

            float penalty = 0.0f;
            if (e->has_heading) {
                float bearing = atan2f(dx, dy) * RAD2DEG;
                float off = angle_between(bearing, travel);
                if (!(flags & ALERTS_SEG_ONEWAY) && off > 90.0f) off = 180.0f - off;
                if (off > LIMIT_TOLERANCE) continue;
                penalty = off * 0.3f;
            }

            float score = d + penalty;
            if (score < best_score - LIMIT_TIE_M ||
                (score < best_score + LIMIT_TIE_M && limit > best_limit)) {
                if (score < best_score) best_score = score;
                best_limit = limit;
            }
        }
    }
    return best_limit;
}

static void update_limit(AlertsEngine *e, const AlertsInput *in, const WindowCell *cells, int cell_count) {
    AlertsResult *r = &e->result;
    int limit = find_limit(e, cells, cell_count, in->accuracy_m);

    if (limit > 0) {
        e->held_limit = limit;
        e->held_lat_e5 = e->me_lat_e5;
        e->held_lon_e5 = e->me_lon_e5;
    } else if (e->held_limit > 0) {
        /* Tagging has gaps, at junctions especially. Don't let the sign blink. */
        float x, y;
        to_local(e, e->held_lat_e5, e->held_lon_e5, &x, &y);
        if (x * x + y * y <= LIMIT_HOLD_M * LIMIT_HOLD_M) limit = e->held_limit;
        else e->held_limit = 0;
    }

    /* A camera's own limit is the one being enforced. */
    if (r->active.type != ALERT_NONE && r->active.limit_kmh > 0 &&
        r->active.distance_m <= 300.0f) {
        limit = r->active.limit_kmh;
    }

    r->limit_kmh = limit;
    r->over_limit = false;
    r->over_limit_edge = false;
    r->over_by_kmh = 0;

    float kmh = in->speed_mps * 3.6f;
    if (limit <= 0 || kmh < (float)(limit + e->over_margin_kmh)) {
        /* Slightly below the trigger before re-arming, so hovering at the limit
         * gives one beep and not one per fix. */
        if (limit <= 0 || kmh <= (float)limit) e->over_edge_sent = false;
        e->over_count = 0;
        return;
    }

    /* One wild fix shouldn't sound the alarm. */
    if (e->over_count < OVER_FIXES) e->over_count++;
    if (e->over_count < OVER_FIXES) return;

    r->over_limit = true;
    r->over_by_kmh = (int)(kmh - (float)limit + 0.5f);

    if (!e->over_edge_sent && in->t_ms - e->last_over_edge_ms >= OVER_EDGE_GAP_MS) {
        r->over_limit_edge = true;
        e->over_edge_sent = true;
        e->last_over_edge_ms = in->t_ms;
    }
}

const AlertsResult *alerts_engine_update(AlertsEngine *e, const AlertsInput *in,
                                         const Route *route, const NavState *nav) {
    if (!e) return NULL;
    AlertsResult *r = &e->result;

    if (!in || !(in->lat >= -89.9 && in->lat <= 89.9) || !(in->lon >= -179.9 && in->lon <= 179.9)) {
        return r;
    }

    e->last_fix_ms = in->t_ms;
    r->live = true;
    r->next.type = ALERT_NONE;
    r->next.distance_m = 0.0f;
    r->fired_now = false;
    r->fired_type = ALERT_NONE;
    r->upcoming_count = 0;

    e->me_lat_e5 = round_e5(in->lat);
    e->me_lon_e5 = round_e5(in->lon);
    e->m_per_e5_lon = M_PER_E5 * (float)cos(in->lat * M_PI / 180.0);

    e->has_heading = in->has_heading && in->heading_deg >= 0.0f;
    if (e->has_heading) {
        e->heading_x = sinf(in->heading_deg * DEG2RAD);
        e->heading_y = cosf(in->heading_deg * DEG2RAD);
    }

    e->use_route = route && nav && nav->active && nav->on_route && !nav->off_route && !nav->arrived;
    if (e->use_route) {
        e->progress_m = nav->progress_m;
        build_slice(e, route, nav);
        if (e->slice.count < 2) e->use_route = false;
    }

    bool can_fire = in->speed_mps >= FIRE_MIN_SPEED_MPS &&
                    (in->accuracy_m < 0.0f || in->accuracy_m <= FIRE_MAX_ACCURACY_M);

    WindowCell cells[ALERTS_MAX_PACKS * 9];
    int cell_count = 0;
    uint32_t center = cell_key(e->me_lat_e5, e->me_lon_e5);
    int row = (int)(center >> 16), col = (int)(center & 0xFFFF);

    for (int p = 0; p < ALERTS_MAX_PACKS; p++) {
        AlertsPack *pack = e->packs[p];
        if (!pack) continue;

        pack->tick++;
        for (int dr = -1; dr <= 1; dr++) {
            for (int dc = -1; dc <= 1; dc++) {
                if (row + dr < 0 || col + dc < 0) continue;
                uint32_t key = ((uint32_t)(row + dr) << 16) | (uint32_t)(col + dc);
                CacheSlot *slot = load_cell(pack, key);
                if (!slot || !slot->data) continue;

                WindowCell *cell = &cells[cell_count++];
                cell->data = slot->data;
                cell->points = slot->points;
                cell->segments = slot->segments;
                cell->lat0 = cell_lat0(key);
                cell->lon0 = cell_lon0(key);
            }
        }
    }

    for (int c = 0; c < cell_count; c++) {
        const WindowCell *cell = &cells[c];
        const uint8_t *p = cell->data;

        for (int i = 0; i < cell->points; i++, p += ALERTS_POINT_SIZE) {
            int x = get_u16(p), y = get_u16(p + 2);
            if (x >= ALERTS_CELL_E5 || y >= ALERTS_CELL_E5) continue;
            consider_point(e, cell->lat0 + y, cell->lon0 + x, p[4] & 0x0F, (p[4] >> 4) & 0x03,
                           p[5], p[6], in->speed_mps, can_fire);
        }
    }

    for (int i = 0; i < e->mark_count; i++) {
        const AlertMark *m = &e->marks[i];
        consider_point(e, m->lat_e5, m->lon_e5, m->type, m->mode, m->dir, 0, in->speed_mps, can_fire);
    }

    update_fired(e);
    update_limit(e, in, cells, cell_count);
    return r;
}

const AlertsResult *alerts_engine_tick(AlertsEngine *e, uint64_t now_ms) {
    if (!e) return NULL;
    AlertsResult *r = &e->result;

    if (r->live && now_ms > e->last_fix_ms && now_ms - e->last_fix_ms > LIVE_TIMEOUT_MS) {
        r->live = false;
        r->upcoming_count = 0;
        r->over_limit = false;
        r->over_limit_edge = false;
        r->fired_now = false;
        r->limit_kmh = 0;
        memset(&r->next, 0, sizeof(r->next));
        memset(&r->active, 0, sizeof(r->active));
    }
    return r;
}

/* ---- personal marks ---------------------------------------------------- */

static const char *mark_type_word(int type) {
    switch (type) {
        case ALERT_CAMERA: return "camera";
        case ALERT_BUMP:   return "bump";
        default:           return "hazard";
    }
}

static AlertType mark_type_from_word(const char *word) {
    if (strcmp(word, "camera") == 0) return ALERT_CAMERA;
    if (strcmp(word, "bump") == 0) return ALERT_BUMP;
    return ALERT_HAZARD;
}

static bool write_mark_line(FILE *f, const AlertMark *m) {
    int heading = m->mode == ALERT_DIR_ONEWAY ? (int)(dir_byte_to_deg(m->dir) + 0.5f) : -1;
    return fprintf(f, "%.5f,%.5f,%s,%d\n", (double)m->lat_e5 / 100000.0, (double)m->lon_e5 / 100000.0,
                   mark_type_word(m->type), heading) > 0;
}

int alerts_marks_load(AlertsEngine *e, const char *path) {
    if (!e || !path) return 0;

    e->mark_count = 0;
    FILE *f = fopen(path, "r");
    if (!f) return 0;

    char line[96];
    while (e->mark_count < ALERTS_MAX_MARKS && fgets(line, sizeof(line), f)) {
        double lat, lon;
        char word[16] = {0};
        int heading = -1;

        if (line[0] == '#') continue;
        if (sscanf(line, "%lf,%lf,%15[^,\r\n],%d", &lat, &lon, word, &heading) < 3) continue;
        if (!(lat >= -89.9 && lat <= 89.9 && lon >= -179.9 && lon <= 179.9)) continue;

        AlertMark *m = &e->marks[e->mark_count++];
        m->lat_e5 = round_e5(lat);
        m->lon_e5 = round_e5(lon);
        m->type = (uint8_t)mark_type_from_word(word);
        m->mode = (heading >= 0 && heading <= 360) ? ALERT_DIR_ONEWAY : ALERT_DIR_NONE;
        m->dir = deg_to_dir_byte((float)(heading >= 0 ? heading : 0));
    }
    fclose(f);
    return e->mark_count;
}

int alerts_marks_count(const AlertsEngine *e) { return e ? e->mark_count : 0; }

bool alerts_mark_add(AlertsEngine *e, const char *path, double lat, double lon,
                     AlertType type, float heading_deg, bool has_heading) {
    if (!e || !path || e->mark_count >= ALERTS_MAX_MARKS) return false;
    if (!(lat >= -89.9 && lat <= 89.9 && lon >= -179.9 && lon <= 179.9)) return false;

    AlertMark m;
    m.lat_e5 = round_e5(lat);
    m.lon_e5 = round_e5(lon);
    m.type = (uint8_t)type;
    m.mode = (has_heading && heading_deg >= 0.0f) ? ALERT_DIR_ONEWAY : ALERT_DIR_NONE;
    m.dir = deg_to_dir_byte(has_heading ? heading_deg : 0.0f);

    /* A second tap on the same spot isn't a second hazard. */
    for (int i = 0; i < e->mark_count; i++) {
        if (abs(e->marks[i].lat_e5 - m.lat_e5) <= FIRED_SAME_E5 &&
            abs(e->marks[i].lon_e5 - m.lon_e5) <= FIRED_SAME_E5 && e->marks[i].type == m.type) {
            return true;
        }
    }

    FILE *f = fopen(path, "a");
    if (!f) return false;
    bool ok = write_mark_line(f, &m);
    if (fclose(f) != 0) ok = false;
    if (!ok) return false;

    e->marks[e->mark_count++] = m;
    return true;
}

int alerts_mark_remove_near(AlertsEngine *e, const char *path, double lat, double lon, float radius_m) {
    if (!e || !path) return 0;

    int32_t lat_e5 = round_e5(lat), lon_e5 = round_e5(lon);
    float m_per_lon = M_PER_E5 * (float)cos(lat * M_PI / 180.0);
    int kept = 0, removed = 0;

    for (int i = 0; i < e->mark_count; i++) {
        float x = (float)(e->marks[i].lon_e5 - lon_e5) * m_per_lon;
        float y = (float)(e->marks[i].lat_e5 - lat_e5) * M_PER_E5;
        if (x * x + y * y <= radius_m * radius_m) removed++;
        else e->marks[kept++] = e->marks[i];
    }
    e->mark_count = kept;
    if (removed == 0) return 0;

    /* Written beside the old file first, so a failed write can't lose the rest. */
    char tmp[128];
    if ((size_t)snprintf(tmp, sizeof(tmp), "%s.tmp", path) >= sizeof(tmp)) return removed;

    FILE *f = fopen(tmp, "w");
    if (!f) return removed;

    bool ok = true;
    for (int i = 0; i < e->mark_count; i++) ok = write_mark_line(f, &e->marks[i]) && ok;
    if (fclose(f) != 0) ok = false;

    if (ok) {
        remove(path);
        if (rename(tmp, path) != 0) remove(tmp);
    } else {
        remove(tmp);
    }
    return removed;
}

/* ---- building a pack --------------------------------------------------- */

/* The longest piece of road kept as one record, about 250 m. find_limit's rough
 * reject relies on this. */
#define CHUNK_E5 225
/* Sideways error allowed when thinning out a way's points. */
#define SIMPLIFY_M 6.0f
/* OSM's own limit on the nodes in a way. */
#define WAY_MAX_POINTS 2000

#define ROAD_REACH_CAMERA_M 40.0f
#define ROAD_REACH_BUMP_M   15.0f
#define DUPLICATE_E5        11

typedef struct {
    int32_t lat, lon;
    int16_t degrees;
    uint8_t type;
    uint8_t sense;
    uint8_t mode;
    uint8_t dir;
    uint8_t limit;
    bool    dropped;
} BuildPoint;

typedef struct {
    int32_t lat, lon;
    int16_t dlat, dlon;
    uint8_t limit;
    uint8_t flags;
    uint32_t key;
} BuildSeg;

struct AlertsBuilder {
    BuildPoint *points;
    int         point_count;
    int         max_points;
    BuildSeg   *segs;
    int         seg_count;
    int         max_segs;
    int         dropped;
    uint8_t    *keep;
    uint16_t   *stack;
    int         written_points;
    int         written_segs;
};

AlertsBuilder *alerts_builder_new(int max_points, int max_segments) {
    AlertsBuilder *b = (AlertsBuilder *)calloc(1, sizeof(AlertsBuilder));
    if (!b) return NULL;

    b->max_points = max_points;
    b->max_segs = max_segments;
    b->points = (BuildPoint *)malloc((size_t)max_points * sizeof(BuildPoint));
    b->segs = (BuildSeg *)malloc((size_t)max_segments * sizeof(BuildSeg));
    b->keep = (uint8_t *)malloc(WAY_MAX_POINTS);
    b->stack = (uint16_t *)malloc(WAY_MAX_POINTS * 2 * sizeof(uint16_t));
    if (!b->points || !b->segs || !b->keep || !b->stack) {
        alerts_builder_free(b);
        return NULL;
    }
    return b;
}

void alerts_builder_free(AlertsBuilder *b) {
    if (!b) return;
    free(b->points);
    free(b->segs);
    free(b->keep);
    free(b->stack);
    free(b);
}

int alerts_builder_points(const AlertsBuilder *b) { return b ? b->written_points : 0; }
int alerts_builder_segments(const AlertsBuilder *b) { return b ? b->written_segs : 0; }
int alerts_builder_dropped(const AlertsBuilder *b) { return b ? b->dropped : 0; }

void alerts_builder_add_point(AlertsBuilder *b, int32_t lat_e5, int32_t lon_e5, AlertType type,
                              int direction_deg, int direction_sense, int limit_kmh) {
    if (b->point_count >= b->max_points) {
        b->dropped++;
        return;
    }

    BuildPoint *p = &b->points[b->point_count++];
    memset(p, 0, sizeof(*p));
    p->lat = lat_e5;
    p->lon = lon_e5;
    p->type = (uint8_t)type;
    p->sense = (uint8_t)direction_sense;
    p->degrees = (int16_t)direction_deg;
    p->limit = (uint8_t)(limit_kmh > 255 ? 255 : (limit_kmh < 0 ? 0 : limit_kmh));
}

static void add_chunk(AlertsBuilder *b, int32_t lat1, int32_t lon1, int32_t lat2, int32_t lon2,
                      int limit, int flags) {
    if (lat1 == lat2 && lon1 == lon2) return;
    if (b->seg_count >= b->max_segs) {
        b->dropped++;
        return;
    }

    BuildSeg *s = &b->segs[b->seg_count++];
    s->lat = lat1;
    s->lon = lon1;
    s->dlat = (int16_t)(lat2 - lat1);
    s->dlon = (int16_t)(lon2 - lon1);
    s->limit = (uint8_t)limit;
    s->flags = (uint8_t)flags;
    s->key = cell_key(lat1 + s->dlat / 2, lon1 + s->dlon / 2);
}

static void add_span(AlertsBuilder *b, int32_t lat1, int32_t lon1, int32_t lat2, int32_t lon2,
                     int limit, int flags) {
    int32_t dlat = lat2 - lat1, dlon = lon2 - lon1;
    int32_t longest = abs(dlat) > abs(dlon) ? abs(dlat) : abs(dlon);
    int parts = longest / CHUNK_E5 + 1;

    for (int i = 0; i < parts; i++) {
        add_chunk(b, lat1 + (int32_t)((int64_t)dlat * i / parts), lon1 + (int32_t)((int64_t)dlon * i / parts),
                  lat1 + (int32_t)((int64_t)dlat * (i + 1) / parts), lon1 + (int32_t)((int64_t)dlon * (i + 1) / parts),
                  limit, flags);
    }
}

/* Douglas-Peucker with its own stack, since nothing here may recurse. */
static void simplify_way(AlertsBuilder *b, const int32_t *lat, const int32_t *lon, int count) {
    float m_per_lon = M_PER_E5 * (float)cos((double)lat[0] / 100000.0 * M_PI / 180.0);
    int top = 0;

    memset(b->keep, 0, (size_t)count);
    b->keep[0] = 1;
    b->keep[count - 1] = 1;
    b->stack[top++] = 0;
    b->stack[top++] = (uint16_t)(count - 1);

    while (top > 0) {
        int last = b->stack[--top];
        int first = b->stack[--top];
        if (last - first < 2) continue;

        float ax = 0.0f, ay = 0.0f;
        float bx = (float)(lon[last] - lon[first]) * m_per_lon;
        float by = (float)(lat[last] - lat[first]) * M_PER_E5;
        float len2 = bx * bx + by * by;
        float worst = -1.0f;
        int worst_i = -1;

        for (int i = first + 1; i < last; i++) {
            float px = (float)(lon[i] - lon[first]) * m_per_lon;
            float py = (float)(lat[i] - lat[first]) * M_PER_E5;
            float t = len2 > 0.0f ? (px * bx + py * by) / len2 : 0.0f;
            if (t < 0.0f) t = 0.0f;
            if (t > 1.0f) t = 1.0f;
            float ex = ax + t * bx - px, ey = ay + t * by - py;
            float d2 = ex * ex + ey * ey;
            if (d2 > worst) {
                worst = d2;
                worst_i = i;
            }
        }

        if (worst_i >= 0 && worst > SIMPLIFY_M * SIMPLIFY_M) {
            b->keep[worst_i] = 1;
            /* Each pass splits a range in two, so this can't outgrow 2 x count. */
            b->stack[top++] = (uint16_t)first;
            b->stack[top++] = (uint16_t)worst_i;
            b->stack[top++] = (uint16_t)worst_i;
            b->stack[top++] = (uint16_t)last;
        }
    }
}

static void add_way_direction(AlertsBuilder *b, const int32_t *lat, const int32_t *lon, int count,
                              int limit, int flags, bool reversed) {
    int prev = -1;

    for (int n = 0; n < count; n++) {
        int i = reversed ? count - 1 - n : n;
        if (!b->keep[i]) continue;
        if (prev >= 0) add_span(b, lat[prev], lon[prev], lat[i], lon[i], limit, flags);
        prev = i;
    }
}

void alerts_builder_add_way(AlertsBuilder *b, const int32_t *lat_e5, const int32_t *lon_e5, int count,
                            int limit_forward, int limit_backward, int oneway, int road_class) {
    if (count < 2) return;
    if (count > WAY_MAX_POINTS) count = WAY_MAX_POINTS;

    int flags = (road_class & 7) << 1;
    simplify_way(b, lat_e5, lon_e5, count);

    if (oneway > 0) {
        add_way_direction(b, lat_e5, lon_e5, count, limit_forward, flags | ALERTS_SEG_ONEWAY, false);
    } else if (oneway < 0) {
        add_way_direction(b, lat_e5, lon_e5, count, limit_backward, flags | ALERTS_SEG_ONEWAY, true);
    } else if (limit_forward == limit_backward) {
        add_way_direction(b, lat_e5, lon_e5, count, limit_forward, flags, false);
    } else {
        /* Two records, one per direction, but still a two way road: a bump on it
         * has to warn both ways. The split flag keeps that straight. */
        flags |= ALERTS_SEG_ONEWAY | ALERTS_SEG_SPLIT;
        add_way_direction(b, lat_e5, lon_e5, count, limit_forward, flags, false);
        add_way_direction(b, lat_e5, lon_e5, count, limit_backward, flags | ALERTS_SEG_REVERSED, true);
    }
}

static int compare_segs(const void *a, const void *b) {
    const BuildSeg *x = (const BuildSeg *)a, *y = (const BuildSeg *)b;

    if (x->key != y->key) return x->key < y->key ? -1 : 1;
    /* Biggest roads first, so anything over the size limit is the least missed. */
    if (ALERTS_SEG_CLASS(x->flags) != ALERTS_SEG_CLASS(y->flags)) {
        return ALERTS_SEG_CLASS(x->flags) - ALERTS_SEG_CLASS(y->flags);
    }
    if (x->lat != y->lat) return x->lat < y->lat ? -1 : 1;
    if (x->lon != y->lon) return x->lon < y->lon ? -1 : 1;
    if (x->dlat != y->dlat) return x->dlat - y->dlat;
    return x->dlon - y->dlon;
}

static int compare_points(const void *a, const void *b) {
    const BuildPoint *x = (const BuildPoint *)a, *y = (const BuildPoint *)b;
    uint32_t kx = cell_key(x->lat, x->lon), ky = cell_key(y->lat, y->lon);

    if (kx != ky) return kx < ky ? -1 : 1;
    if (x->type != y->type) return x->type - y->type;
    if (x->lat != y->lat) return x->lat < y->lat ? -1 : 1;
    if (x->lon != y->lon) return x->lon < y->lon ? -1 : 1;
    return 0;
}

static int first_seg_of_cell(const AlertsBuilder *b, uint32_t key) {
    int low = 0, high = b->seg_count;

    while (low < high) {
        int mid = low + (high - low) / 2;
        if (b->segs[mid].key < key) low = mid + 1;
        else high = mid;
    }
    return low;
}

/* Sets a point's direction from the road it stands on, or the nearest one. A
 * numeric direction says which way a camera points, and whether that's towards
 * the traffic or after it passes depends on the camera, so it's only trusted to
 * pick the road. The road then says which way the traffic goes. */
static void resolve_direction(AlertsBuilder *b, BuildPoint *p) {
    float reach = (p->type == ALERT_CAMERA || p->type == ALERT_RED_LIGHT) ? ROAD_REACH_CAMERA_M
                                                                          : ROAD_REACH_BUMP_M;
    float m_per_lon = M_PER_E5 * (float)cos((double)p->lat / 100000.0 * M_PI / 180.0);
    uint32_t center = cell_key(p->lat, p->lon);
    int row = (int)(center >> 16), col = (int)(center & 0xFFFF);
    const BuildSeg *best = NULL;
    float best_d = reach * reach;
    float best_bearing = 0.0f;

    for (int dr = -1; dr <= 1; dr++) {
        for (int dc = -1; dc <= 1; dc++) {
            if (row + dr < 0 || col + dc < 0) continue;
            uint32_t key = ((uint32_t)(row + dr) << 16) | (uint32_t)(col + dc);

            for (int i = first_seg_of_cell(b, key); i < b->seg_count && b->segs[i].key == key; i++) {
                const BuildSeg *s = &b->segs[i];
                float ax = (float)(s->lon - p->lon) * m_per_lon, ay = (float)(s->lat - p->lat) * M_PER_E5;
                float dx = (float)s->dlon * m_per_lon, dy = (float)s->dlat * M_PER_E5;
                float len2 = dx * dx + dy * dy;
                if (len2 <= 0.0f) continue;

                float t = -(ax * dx + ay * dy) / len2;
                if (t < 0.0f) t = 0.0f;
                if (t > 1.0f) t = 1.0f;
                float ex = ax + t * dx, ey = ay + t * dy;
                float d2 = ex * ex + ey * ey;
                if (d2 >= best_d) continue;

                float bearing = atan2f(dx, dy) * RAD2DEG;
                if (p->sense == ALERTS_SENSE_DEGREES &&
                    !direction_matches(ALERT_DIR_AXIS, (float)p->degrees, bearing, 45.0f)) {
                    continue;
                }
                best = s;
                best_d = d2;
                best_bearing = bearing;
            }
        }
    }

    if (best) {
        if (p->limit == 0 && (p->type == ALERT_CAMERA || p->type == ALERT_RED_LIGHT)) {
            p->limit = best->limit;
        }
        bool split = (best->flags & ALERTS_SEG_SPLIT) != 0;

        if ((best->flags & ALERTS_SEG_ONEWAY) && !split) {
            p->mode = ALERT_DIR_ONEWAY;
            p->dir = deg_to_dir_byte(best_bearing);
        } else if (p->sense == ALERTS_SENSE_FORWARD || p->sense == ALERTS_SENSE_BACKWARD) {
            bool against = (p->sense == ALERTS_SENSE_BACKWARD) != ((best->flags & ALERTS_SEG_REVERSED) != 0);
            p->mode = ALERT_DIR_ONEWAY;
            p->dir = deg_to_dir_byte(best_bearing + (against ? 180.0f : 0.0f));
        } else {
            p->mode = ALERT_DIR_AXIS;
            p->dir = deg_to_dir_byte(best_bearing);
        }
    } else if (p->sense == ALERTS_SENSE_DEGREES) {
        p->mode = ALERT_DIR_AXIS;
        p->dir = deg_to_dir_byte((float)p->degrees);
    } else {
        p->mode = ALERT_DIR_NONE;
        p->dir = 0;
    }
}

static void remove_duplicates(AlertsBuilder *b) {
    for (int i = 0; i < b->point_count; i++) {
        BuildPoint *p = &b->points[i];
        if (p->dropped) continue;

        /* Sorted by cell, type and latitude, so a match can only be just after. */
        for (int j = i + 1; j < b->point_count; j++) {
            BuildPoint *q = &b->points[j];
            if (cell_key(q->lat, q->lon) != cell_key(p->lat, p->lon) || q->type != p->type) break;
            if (q->lat - p->lat > DUPLICATE_E5) break;
            if (q->dropped || abs(q->lon - p->lon) > DUPLICATE_E5) continue;

            /* Cameras back to back on one pole are two alerts. */
            if (p->mode == ALERT_DIR_ONEWAY && q->mode == ALERT_DIR_ONEWAY &&
                angle_between(dir_byte_to_deg(p->dir), dir_byte_to_deg(q->dir)) > 45.0f) {
                continue;
            }
            if (q->mode > p->mode) {
                p->mode = q->mode;
                p->dir = q->dir;
            }
            if (p->limit == 0) p->limit = q->limit;
            q->dropped = true;
        }
    }
}

static bool write_all(FILE *f, const void *data, size_t size) {
    return fwrite(data, 1, size, f) == size;
}

bool alerts_builder_write(AlertsBuilder *b, FILE *f, const AlertsBox *coverage, uint32_t built_unix) {
    if (!b || !f) return false;

    qsort(b->segs, (size_t)b->seg_count, sizeof(BuildSeg), compare_segs);
    for (int i = 0; i < b->point_count; i++) resolve_direction(b, &b->points[i]);
    qsort(b->points, (size_t)b->point_count, sizeof(BuildPoint), compare_points);
    remove_duplicates(b);

    /* Roads with no limit were only there to give points their direction. */
    int kept_segs = 0;
    for (int i = 0; i < b->seg_count; i++) {
        if (b->segs[i].limit > 0) b->segs[kept_segs++] = b->segs[i];
    }
    b->seg_count = kept_segs;

    uint32_t max_cells = (uint32_t)b->point_count + (uint32_t)b->seg_count;
    if (max_cells > ALERTS_MAX_CELLS) max_cells = ALERTS_MAX_CELLS;

    uint8_t *index = (uint8_t *)calloc(max_cells ? max_cells : 1, ALERTS_INDEX_ENTRY);
    uint8_t *cell = (uint8_t *)malloc(ALERTS_MAX_CELL_BYTES);
    bool ok = index && cell;

    /* Count the cells first: the index comes before them in the file. */
    uint32_t cell_count = 0;
    if (ok) {
        int pi = 0, si = 0;
        uint32_t last = 0xFFFFFFFFu;

        while (pi < b->point_count || si < b->seg_count) {
            while (pi < b->point_count && b->points[pi].dropped) pi++;
            uint32_t pk = pi < b->point_count ? cell_key(b->points[pi].lat, b->points[pi].lon) : 0xFFFFFFFFu;
            uint32_t sk = si < b->seg_count ? b->segs[si].key : 0xFFFFFFFFu;
            uint32_t key = pk < sk ? pk : sk;
            if (key == 0xFFFFFFFFu) break;

            if (key != last) {
                cell_count++;
                last = key;
            }
            if (pk == key) pi++;
            else si++;
        }
        if (cell_count > max_cells) ok = false;
    }

    uint32_t offset = ALERTS_HEADER_SIZE + cell_count * ALERTS_INDEX_ENTRY;
    if (ok) ok = fseek(f, (long)offset, SEEK_SET) == 0;

    int pi = 0, si = 0;
    uint32_t cells_done = 0, total_points = 0, total_segs = 0;

    while (ok) {
        while (pi < b->point_count && b->points[pi].dropped) pi++;
        uint32_t pk = pi < b->point_count ? cell_key(b->points[pi].lat, b->points[pi].lon) : 0xFFFFFFFFu;
        uint32_t sk = si < b->seg_count ? b->segs[si].key : 0xFFFFFFFFu;
        uint32_t key = pk < sk ? pk : sk;
        if (key == 0xFFFFFFFFu) break;

        int32_t lat0 = cell_lat0(key), lon0 = cell_lon0(key);
        uint32_t used = 0, np = 0, ns = 0;

        for (; pi < b->point_count; pi++) {
            const BuildPoint *p = &b->points[pi];
            if (cell_key(p->lat, p->lon) != key) break;
            if (p->dropped) continue;
            if (used + ALERTS_POINT_SIZE > ALERTS_MAX_CELL_BYTES || np >= 0xFFFF) {
                b->dropped++;
                continue;
            }
            uint8_t *r = cell + used;
            put_u16(r, (uint32_t)(p->lon - lon0));
            put_u16(r + 2, (uint32_t)(p->lat - lat0));
            r[4] = (uint8_t)(p->type | (p->mode << 4));
            r[5] = p->dir;
            r[6] = p->limit;
            r[7] = 0;
            used += ALERTS_POINT_SIZE;
            np++;
        }

        for (; si < b->seg_count && b->segs[si].key == key; si++) {
            const BuildSeg *s = &b->segs[si];
            if (used + ALERTS_SEG_SIZE > ALERTS_MAX_CELL_BYTES || ns >= 0xFFFF) {
                b->dropped++;
                continue;
            }
            uint8_t *r = cell + used;
            put_u16(r, (uint32_t)(uint16_t)(int16_t)(s->lon - lon0));
            put_u16(r + 2, (uint32_t)(uint16_t)(int16_t)(s->lat - lat0));
            put_u16(r + 4, (uint32_t)(uint16_t)s->dlon);
            put_u16(r + 6, (uint32_t)(uint16_t)s->dlat);
            r[8] = s->limit;
            r[9] = s->flags;
            used += ALERTS_SEG_SIZE;
            ns++;
        }

        uint8_t *entry = index + cells_done * ALERTS_INDEX_ENTRY;
        put_u16(entry, key >> 16);
        put_u16(entry + 2, key & 0xFFFF);
        put_u32(entry + 4, offset);
        put_u16(entry + 8, np);
        put_u16(entry + 10, ns);
        put_u16(entry + 12, crc32_of(cell, used) & 0xFFFF);
        put_u16(entry + 14, 0);

        ok = write_all(f, cell, used);
        offset += used;
        total_points += np;
        total_segs += ns;
        cells_done++;
    }

    if (ok) {
        uint8_t header[ALERTS_HEADER_SIZE];
        memset(header, 0, sizeof(header));
        memcpy(header, "3DAL", 4);
        put_u16(header + 4, ALERTS_PACK_VERSION);
        put_u16(header + 6, ALERTS_HEADER_SIZE);
        put_u32(header + 8, cells_done);
        put_u32(header + 12, total_points);
        put_u32(header + 16, total_segs);
        put_u32(header + 20, offset);
        put_u32(header + 28, built_unix);
        if (coverage) {
            put_u32(header + 32, (uint32_t)round_e5(coverage->south));
            put_u32(header + 36, (uint32_t)round_e5(coverage->west));
            put_u32(header + 40, (uint32_t)round_e5(coverage->north));
            put_u32(header + 44, (uint32_t)round_e5(coverage->east));
        }
        strncpy((char *)header + 48, "(c) OpenStreetMap contributors, ODbL 1.0, on-device", 63);

        uint32_t crc = crc32_update(0xFFFFFFFFu, header, ALERTS_HEADER_SIZE);
        crc = crc32_update(crc, index, cells_done * ALERTS_INDEX_ENTRY);
        put_u32(header + 24, ~crc);

        ok = fseek(f, 0, SEEK_SET) == 0 && write_all(f, header, ALERTS_HEADER_SIZE) &&
             write_all(f, index, cells_done * ALERTS_INDEX_ENTRY) && fflush(f) == 0;
    }

    b->written_points = (int)total_points;
    b->written_segs = (int)total_segs;
    free(index);
    free(cell);
    return ok;
}

/* ---- streaming JSON scanner -------------------------------------------- */

/*
 * An Overpass reply can run to megabytes, far more than is sensible to hold in
 * memory while the map is also running, so it's read one byte at a time. Only the
 * one element being read is kept. Every buffer here has a fixed size and anything
 * longer is cut off, so no input can overrun one.
 *
 * Tags come after the geometry in Overpass output, so a way's points have to be
 * held until the end of the way. OSM limits a way to 2000 nodes.
 */

#define JSON_MAX_DEPTH 12
#define TOKEN_MAX 40
#define KEY_MAX 24
#define TAG_MAX 20

enum { LEX_VALUE, LEX_STRING, LEX_LITERAL, LEX_FAILED };

struct AlertsScanner {
    AlertsBuilder *builder;
    bool     include_signals;

    int      lex;
    int      depth;
    uint8_t  stack[JSON_MAX_DEPTH];
    bool     expect_key;
    bool     string_is_key;
    bool     escape;
    bool     saw_start;
    char     token[TOKEN_MAX];
    int      token_len;
    char     key[KEY_MAX];

    bool     has_remark;
    bool     in_elements;
    bool     in_tags;
    bool     in_geometry;
    int      elements;

    char     el_type[8];
    bool     has_lat, has_lon;
    int32_t  lat_e5, lon_e5;
    int32_t  geo_lat, geo_lon;
    bool     geo_has_lat, geo_has_lon;
    int      way_points;
    int32_t *way_lat;
    int32_t *way_lon;

    char     highway[TAG_MAX];
    char     calming[TAG_MAX];
    char     maxspeed[TAG_MAX];
    char     maxspeed_fwd[TAG_MAX];
    char     maxspeed_bwd[TAG_MAX];
    char     oneway[TAG_MAX];
    char     direction[TAG_MAX];
};

AlertsScanner *alerts_scanner_new(AlertsBuilder *b, bool include_signals) {
    AlertsScanner *s = (AlertsScanner *)calloc(1, sizeof(AlertsScanner));
    if (!s) return NULL;

    s->builder = b;
    s->include_signals = include_signals;
    s->way_lat = (int32_t *)malloc(WAY_MAX_POINTS * sizeof(int32_t));
    s->way_lon = (int32_t *)malloc(WAY_MAX_POINTS * sizeof(int32_t));
    if (!s->way_lat || !s->way_lon) {
        alerts_scanner_free(s);
        return NULL;
    }
    return s;
}

void alerts_scanner_free(AlertsScanner *s) {
    if (!s) return;
    free(s->way_lat);
    free(s->way_lon);
    free(s);
}

int alerts_scanner_elements(const AlertsScanner *s) { return s ? s->elements : 0; }

/* newlib's strtod costs microseconds a call, and a reply holds a lot of numbers. */
static bool parse_e5(const char *text, int32_t *out) {
    const char *p = text;
    bool negative = false;
    int64_t value = 0;
    int digits = 0, decimals = 0;

    if (*p == '-') {
        negative = true;
        p++;
    }
    for (; *p >= '0' && *p <= '9'; p++) {
        value = value * 10 + (*p - '0');
        digits++;
        if (digits > 3) return false;
    }
    if (digits == 0) return false;

    if (*p == '.') {
        for (p++; *p >= '0' && *p <= '9'; p++) {
            if (decimals < 5) {
                value = value * 10 + (*p - '0');
                decimals++;
            } else if (decimals == 5) {
                if (*p >= '5') value++;
                decimals++;
            }
        }
    }
    if (*p != '\0') return false;

    for (int i = decimals; i < 5; i++) value *= 10;
    *out = (int32_t)(negative ? -value : value);
    return true;
}

/* km/h, or 0 for anything that isn't a plain number: "none", "walk", "AE:urban". */
static int parse_maxspeed(const char *text) {
    int value = 0, digits = 0;
    const char *p = text;

    while (*p == ' ') p++;
    for (; *p >= '0' && *p <= '9' && digits < 4; p++, digits++) value = value * 10 + (*p - '0');
    if (digits == 0) return 0;

    while (*p == ' ') p++;
    if (strncmp(p, "mph", 3) == 0) value = (value * 1609 + 500) / 1000;
    else if (strncmp(p, "knots", 5) == 0) value = (value * 1852 + 500) / 1000;
    else if (*p != '\0' && *p != ';') return 0;

    return (value > 0 && value <= 250) ? value : 0;
}

static void parse_direction(const char *text, int *degrees, int *sense) {
    static const char *const names[] = {
        "N", "NNE", "NE", "ENE", "E", "ESE", "SE", "SSE",
        "S", "SSW", "SW", "WSW", "W", "WNW", "NW", "NNW"
    };

    *degrees = 0;
    *sense = ALERTS_SENSE_NONE;

    if (strcmp(text, "forward") == 0) {
        *sense = ALERTS_SENSE_FORWARD;
    } else if (strcmp(text, "backward") == 0) {
        *sense = ALERTS_SENSE_BACKWARD;
    } else if (strcmp(text, "both") == 0) {
        *sense = ALERTS_SENSE_BOTH;
    } else {
        for (int i = 0; i < 16; i++) {
            if (strcmp(text, names[i]) == 0) {
                *degrees = (i * 45 + 1) / 2;
                *sense = ALERTS_SENSE_DEGREES;
                return;
            }
        }

        const char *p = text;
        bool negative = *p == '-';
        int value = 0, digits = 0;
        if (negative) p++;
        for (; *p >= '0' && *p <= '9' && digits < 4; p++, digits++) value = value * 10 + (*p - '0');
        if (digits > 0) {
            value %= 360;
            *degrees = negative && value ? 360 - value : value;
            *sense = ALERTS_SENSE_DEGREES;
        }
    }
}

static int road_class(const char *highway) {
    static const struct { const char *name; int road_class; } table[] = {
        { "motorway", 0 }, { "trunk", 0 }, { "motorway_link", 1 }, { "trunk_link", 1 },
        { "primary", 1 }, { "primary_link", 2 }, { "secondary", 2 }, { "secondary_link", 3 },
        { "tertiary", 3 }, { "tertiary_link", 4 }, { "unclassified", 4 }, { "residential", 5 },
        { "living_street", 6 }, { "service", 7 }
    };

    for (size_t i = 0; i < sizeof(table) / sizeof(table[0]); i++) {
        if (strcmp(highway, table[i].name) == 0) return table[i].road_class;
    }
    return -1;
}

static AlertType point_type(const AlertsScanner *s) {
    static const char *const bumps[] = { "bump", "hump", "table", "cushion", "dip", "yes" };

    if (strcmp(s->highway, "speed_camera") == 0) return ALERT_CAMERA;
    if (s->include_signals && strcmp(s->highway, "traffic_signals") == 0) return ALERT_SIGNAL;
    if (strcmp(s->calming, "rumble_strip") == 0) return ALERT_RUMBLE;
    for (size_t i = 0; i < sizeof(bumps) / sizeof(bumps[0]); i++) {
        if (strcmp(s->calming, bumps[i]) == 0) return ALERT_BUMP;
    }
    return ALERT_NONE;
}

static void end_element(AlertsScanner *s) {
    s->elements++;

    int limit = parse_maxspeed(s->maxspeed);
    AlertType type = point_type(s);

    if (strcmp(s->el_type, "node") == 0) {
        if (type != ALERT_NONE && s->has_lat && s->has_lon) {
            int degrees, sense;
            parse_direction(s->direction, &degrees, &sense);
            if (limit == 0) limit = parse_maxspeed(s->maxspeed_fwd);
            alerts_builder_add_point(s->builder, s->lat_e5, s->lon_e5, type, degrees, sense, limit);
        }
    } else if (strcmp(s->el_type, "way") == 0 && s->way_points >= 2) {
        int rc = road_class(s->highway);

        if (rc >= 0) {
            int fwd = parse_maxspeed(s->maxspeed_fwd), bwd = parse_maxspeed(s->maxspeed_bwd);
            int oneway = 0;

            if (strcmp(s->oneway, "yes") == 0 || strcmp(s->oneway, "1") == 0 ||
                strcmp(s->oneway, "true") == 0) {
                oneway = 1;
            } else if (strcmp(s->oneway, "-1") == 0 || strcmp(s->oneway, "reverse") == 0) {
                oneway = -1;
            } else if (strcmp(s->highway, "motorway") == 0 && s->oneway[0] == '\0') {
                oneway = 1;   /* OSM's implied default */
            }
            alerts_builder_add_way(s->builder, s->way_lat, s->way_lon, s->way_points,
                                   fwd ? fwd : limit, bwd ? bwd : limit, oneway, rc);
        } else if (type != ALERT_NONE) {
            /* A calming feature drawn as a line: its middle is close enough. */
            int mid = s->way_points / 2;
            alerts_builder_add_point(s->builder, s->way_lat[mid], s->way_lon[mid], type, 0, ALERTS_SENSE_NONE, 0);
        }
    }
}

static void start_element(AlertsScanner *s) {
    s->el_type[0] = '\0';
    s->has_lat = s->has_lon = false;
    s->way_points = 0;
    s->highway[0] = s->calming[0] = s->maxspeed[0] = '\0';
    s->maxspeed_fwd[0] = s->maxspeed_bwd[0] = s->oneway[0] = s->direction[0] = '\0';
}

static void copy_tag(char *dst, const char *src) {
    size_t n = strlen(src);
    if (n >= TAG_MAX) n = TAG_MAX - 1;
    memcpy(dst, src, n);
    dst[n] = '\0';
}

static void on_scalar(AlertsScanner *s, bool is_string) {
    const char *value = s->token;

    if (s->depth == 1) {
        if (strcmp(s->key, "remark") == 0) s->has_remark = true;
    } else if (!s->in_elements) {
        return;
    } else if (s->depth == 3) {
        if (strcmp(s->key, "type") == 0 && is_string) {
            copy_tag(s->el_type, value);
            s->el_type[sizeof(s->el_type) - 1] = '\0';
        } else if (strcmp(s->key, "lat") == 0) {
            s->has_lat = parse_e5(value, &s->lat_e5);
        } else if (strcmp(s->key, "lon") == 0) {
            s->has_lon = parse_e5(value, &s->lon_e5);
        }
    } else if (s->depth == 4 && s->in_tags && is_string) {
        if (strcmp(s->key, "highway") == 0) copy_tag(s->highway, value);
        else if (strcmp(s->key, "traffic_calming") == 0) copy_tag(s->calming, value);
        else if (strcmp(s->key, "maxspeed") == 0) copy_tag(s->maxspeed, value);
        else if (strcmp(s->key, "maxspeed:forward") == 0) copy_tag(s->maxspeed_fwd, value);
        else if (strcmp(s->key, "maxspeed:backward") == 0) copy_tag(s->maxspeed_bwd, value);
        else if (strcmp(s->key, "oneway") == 0) copy_tag(s->oneway, value);
        else if (strcmp(s->key, "direction") == 0) copy_tag(s->direction, value);
    } else if (s->depth == 5 && s->in_geometry) {
        if (strcmp(s->key, "lat") == 0) s->geo_has_lat = parse_e5(value, &s->geo_lat);
        else if (strcmp(s->key, "lon") == 0) s->geo_has_lon = parse_e5(value, &s->geo_lon);
    }
}

static void on_open(AlertsScanner *s, uint8_t kind) {
    if (s->depth == 2 && kind == '[' && strcmp(s->key, "elements") == 0) {
        s->in_elements = true;
    } else if (s->in_elements) {
        if (s->depth == 3 && kind == '{') {
            start_element(s);
        } else if (s->depth == 4) {
            s->in_tags = kind == '{' && strcmp(s->key, "tags") == 0;
            s->in_geometry = kind == '[' && strcmp(s->key, "geometry") == 0;
        } else if (s->depth == 5 && s->in_geometry && kind == '{') {
            s->geo_has_lat = s->geo_has_lon = false;
        }
    }
}

static void on_close(AlertsScanner *s, uint8_t kind) {
    /* depth is the level just closed. */
    if (s->depth == 2 && kind == '[') {
        s->in_elements = false;
    } else if (s->in_elements) {
        if (s->depth == 3 && kind == '{') {
            end_element(s);
        } else if (s->depth == 4) {
            s->in_tags = false;
            s->in_geometry = false;
        } else if (s->depth == 5 && s->in_geometry && kind == '{') {
            if (s->geo_has_lat && s->geo_has_lon && s->way_points < WAY_MAX_POINTS) {
                s->way_lat[s->way_points] = s->geo_lat;
                s->way_lon[s->way_points] = s->geo_lon;
                s->way_points++;
            }
        }
    }
}

static void scan_byte(AlertsScanner *s, char c) {
    switch (s->lex) {
        case LEX_STRING:
            if (s->escape) {
                s->escape = false;
                if (s->token_len < TOKEN_MAX - 1) s->token[s->token_len++] = c;
            } else if (c == '\\') {
                s->escape = true;
            } else if (c == '"') {
                s->token[s->token_len] = '\0';
                if (s->string_is_key) {
                    size_t n = (size_t)s->token_len;
                    if (n >= KEY_MAX) n = KEY_MAX - 1;
                    memcpy(s->key, s->token, n);
                    s->key[n] = '\0';
                } else {
                    on_scalar(s, true);
                }
                s->lex = LEX_VALUE;
            } else if (s->token_len < TOKEN_MAX - 1) {
                s->token[s->token_len++] = c;
            }
            return;

        case LEX_LITERAL:
            if (c != ',' && c != '}' && c != ']' && c != ' ' && c != '\n' && c != '\r' && c != '\t') {
                if (s->token_len < TOKEN_MAX - 1) s->token[s->token_len++] = c;
                return;
            }
            s->token[s->token_len] = '\0';
            on_scalar(s, false);
            s->lex = LEX_VALUE;
            break;

        case LEX_FAILED:
            return;

        default:
            break;
    }

    switch (c) {
        case ' ': case '\n': case '\r': case '\t':
            return;
        case '{':
        case '[':
            if (s->depth >= JSON_MAX_DEPTH) {
                s->lex = LEX_FAILED;
                return;
            }
            s->stack[s->depth++] = (uint8_t)c;
            s->saw_start = true;
            s->expect_key = c == '{';
            on_open(s, (uint8_t)c);
            return;
        case '}':
        case ']':
            if (s->depth <= 0 || s->stack[s->depth - 1] != (c == '}' ? '{' : '[')) {
                s->lex = LEX_FAILED;
                return;
            }
            on_close(s, s->stack[s->depth - 1]);
            s->depth--;
            s->expect_key = false;
            return;
        case ',':
            s->expect_key = s->depth > 0 && s->stack[s->depth - 1] == '{';
            return;
        case ':':
            s->expect_key = false;
            return;
        case '"':
            if (!s->saw_start) {
                s->lex = LEX_FAILED;
                return;
            }
            s->lex = LEX_STRING;
            s->string_is_key = s->expect_key;
            s->token_len = 0;
            s->escape = false;
            return;
        default:
            /* Overpass reports errors as HTML, which starts with "<". */
            if (!s->saw_start) {
                s->lex = LEX_FAILED;
                return;
            }
            s->lex = LEX_LITERAL;
            s->token[0] = c;
            s->token_len = 1;
            return;
    }
}

bool alerts_scanner_feed(AlertsScanner *s, const void *data, size_t size) {
    const char *p = (const char *)data;

    if (!s || s->lex == LEX_FAILED) return false;
    for (size_t i = 0; i < size; i++) scan_byte(s, p[i]);
    return s->lex != LEX_FAILED;
}

bool alerts_scanner_finish(AlertsScanner *s) {
    return s && s->lex == LEX_VALUE && s->saw_start && s->depth == 0 && !s->has_remark;
}

/* ---- Overpass query and refresh policy --------------------------------- */

#define ROAD_REGEX "^(motorway|trunk|primary|secondary|tertiary|unclassified|residential|living_street|service)(_link)?$"

static bool appendf(char *out, size_t size, size_t *used, const char *format, const AlertsBox *box) {
    int n = box ? snprintf(out + *used, size - *used, format, box->south, box->west, box->north, box->east)
                : snprintf(out + *used, size - *used, "%s", format);
    if (n < 0 || (size_t)n >= size - *used) return false;
    *used += (size_t)n;
    return true;
}

bool alerts_build_query(char *out, size_t size, const AlertsBox *boxes, int count, bool include_signals) {
    size_t used = 0;
    bool ok = count > 0 && count <= ALERTS_MAX_BOXES;

    ok = ok && appendf(out, size, &used, "[out:json][timeout:40][maxsize:33554432];(", NULL);
    for (int i = 0; ok && i < count; i++) {
        ok = appendf(out, size, &used, "node[\"highway\"=\"speed_camera\"](%.4f,%.4f,%.4f,%.4f);", &boxes[i]);
        ok = ok && appendf(out, size, &used, "node[\"traffic_calming\"](%.4f,%.4f,%.4f,%.4f);", &boxes[i]);
        if (ok && include_signals) {
            ok = appendf(out, size, &used, "node[\"highway\"=\"traffic_signals\"](%.4f,%.4f,%.4f,%.4f);", &boxes[i]);
        }
        ok = ok && appendf(out, size, &used, "way[\"traffic_calming\"](%.4f,%.4f,%.4f,%.4f);", &boxes[i]);
    }
    /* "out tags" leaves out a node's position, so nodes and ways print apart. */
    ok = ok && appendf(out, size, &used, ")->.p;node.p;out body;way.p;out tags geom;(", NULL);
    ok = ok && appendf(out, size, &used, "way(bn.p)[\"highway\"~\"" ROAD_REGEX "\"];", NULL);
    ok = ok && appendf(out, size, &used, "way(around.p:40)[\"highway\"~\"" ROAD_REGEX "\"];", NULL);
    for (int i = 0; ok && i < count; i++) {
        ok = appendf(out, size, &used, "way[\"highway\"~\"" ROAD_REGEX "\"][\"maxspeed\"](%.4f,%.4f,%.4f,%.4f);", &boxes[i]);
    }
    ok = ok && appendf(out, size, &used, ");out tags geom;", NULL);
    return ok;
}

/* About 25 km. Wide enough to be worth a box, small enough to stay a light query. */
#define BOX_MAX_SPAN_E6 250000

int alerts_route_boxes(const Route *route, float progress_m, float pad_km, AlertsBox *boxes, int max_boxes) {
    if (!route || route->point_count < 2 || max_boxes <= 0) return 0;

    int first = 0;
    while (first + 1 < route->point_count && route->along_m[first + 1] < progress_m) first++;

    double pad = (double)pad_km / 111.0;
    int count = 0;
    int32_t south = route->lat_e6[first], north = south;
    int32_t west = route->lon_e6[first], east = west;

    for (int i = first; i <= route->point_count; i++) {
        bool end = i == route->point_count;
        int32_t lat = end ? 0 : route->lat_e6[i];
        int32_t lon = end ? 0 : route->lon_e6[i];

        int32_t new_south = (!end && lat < south) ? lat : south;
        int32_t new_north = (!end && lat > north) ? lat : north;
        int32_t new_west = (!end && lon < west) ? lon : west;
        int32_t new_east = (!end && lon > east) ? lon : east;

        if (end || new_north - new_south > BOX_MAX_SPAN_E6 || new_east - new_west > BOX_MAX_SPAN_E6) {
            boxes[count].south = (double)south / 1000000.0 - pad;
            boxes[count].west = (double)west / 1000000.0 - pad;
            boxes[count].north = (double)north / 1000000.0 + pad;
            boxes[count].east = (double)east / 1000000.0 + pad;
            count++;
            if (end || count >= max_boxes) break;
            south = north = lat;
            west = east = lon;
        } else {
            south = new_south;
            north = new_north;
            west = new_west;
            east = new_east;
        }
    }
    return count;
}

/* Rough, but it only has to spot a car getting near the edge: about 3 km. */
#define COVER_MARGIN_E5 2700

#define BASE_MAX_AGE_S (60u * 24u * 3600u)
#define AREA_MAX_AGE_S (7u * 24u * 3600u)
#define RETRY_MS       (10u * 60u * 1000u)

static bool pack_covers(const AlertsPackInfo *info, int32_t lat_e5, int32_t lon_e5,
                        uint32_t now_unix, uint32_t max_age_s) {
    if (!info) return false;
    if (lat_e5 < info->lat_min_e5 + COVER_MARGIN_E5 || lat_e5 > info->lat_max_e5 - COVER_MARGIN_E5 ||
        lon_e5 < info->lon_min_e5 + COVER_MARGIN_E5 || lon_e5 > info->lon_max_e5 - COVER_MARGIN_E5) {
        return false;
    }
    return now_unix <= info->built_unix || now_unix - info->built_unix <= max_age_s;
}

bool alerts_refresh_due(const AlertsPackInfo *base, const AlertsPackInfo *area,
                        double lat, double lon, uint32_t now_unix,
                        uint64_t now_ms, uint64_t last_try_ms, int failures) {
    int32_t lat_e5 = round_e5(lat), lon_e5 = round_e5(lon);

    if (pack_covers(base, lat_e5, lon_e5, now_unix, BASE_MAX_AGE_S)) return false;
    if (pack_covers(area, lat_e5, lon_e5, now_unix, AREA_MAX_AGE_S)) return false;
    if (last_try_ms == 0) return true;

    int shift = failures < 0 ? 0 : (failures > 4 ? 4 : failures);
    return now_ms >= last_try_ms && now_ms - last_try_ms >= (uint64_t)RETRY_MS << shift;
}
