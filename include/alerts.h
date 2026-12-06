#ifndef ALERTS_H
#define ALERTS_H

/*
 * alerts.h  --  Road alerts: speed cameras, bumps and speed limits ahead.
 *
 * Pure logic with no libctru dependency. File access for the data pack goes
 * through AlertsIo or plain stdio, so the same code runs on a PC. alerts_ui.c adds the drawing and the background download.
 *
 * The data comes from OpenStreetMap, (c) OpenStreetMap contributors, ODbL. It is
 * incomplete and may be out of date, and it is only ever a reminder: road signs
 * are what count. GPS speed is an estimate too. See include/speedo.h.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include "route.h"

#define ALERTS_PACK_PATH  "sdmc:/3ds_google_maps/alerts.bin"
#define ALERTS_AREA_PATH  "sdmc:/3ds_google_maps/alerts_area.bin"
#define ALERTS_AREA_TMP   "sdmc:/3ds_google_maps/alerts_area.tmp"
#define ALERTS_MARKS_PATH "sdmc:/3ds_google_maps/my_alerts.txt"

/* -------------------------------------------------------------------------
 * Pack format, version 1. The PC tool that builds data/alerts_pack.bin from
 * OpenStreetMap writes the same bytes. All numbers are little endian.
 *
 *   header   ALERTS_HEADER_SIZE bytes
 *   index    cell_count entries of ALERTS_INDEX_ENTRY bytes, sorted by row, col
 *   cells    each one: point records, then road segment records
 *
 * The world is cut into squares of ALERTS_CELL_E5 (0.02 degrees, about 2 km).
 * Only the index lives in RAM. Cells are read as the car reaches them.
 *
 *   header  0  magic "3DAL"       28  u32 built, unix time
 *           4  u16 version        32  i32 lat_min, lon_min, lat_max, lon_max
 *           6  u16 header size            in 1e-5 degrees
 *           8  u32 cell count     48  char source[64], licence note
 *          12  u32 point count
 *          16  u32 segment count
 *          20  u32 file size
 *          24  u32 CRC-32 of the header, with this field as zero, then the index
 *
 *   index   0  u16 row            row = (lat_e5 +  9000000) / ALERTS_CELL_E5
 *           2  u16 col            col = (lon_e5 + 18000000) / ALERTS_CELL_E5
 *           4  u32 file offset of the cell
 *           8  u16 point count
 *          10  u16 segment count
 *          12  u16 low half of the CRC-32 of the cell
 *          14  u16 zero
 *
 *   point   0  u16 x, y           1e-5 degrees from the cell's south west corner
 *           4  u8  type | mode << 4
 *           5  u8  direction      0-255 for a full circle
 *           6  u8  speed limit    km/h, 0 if unknown
 *           7  u8  zero
 *
 *   segment 0  i16 x, y           start, as for a point; can be outside the cell
 *           4  i16 dx, dy         to the end, in the direction of travel
 *           8  u8  speed limit    km/h
 *           9  u8  flags          bit 0 one way, bits 1-3 road class, 0 is biggest,
 *                                 bit 4 half of a two way road with a limit each
 *                                 way, bit 5 runs against the way as drawn
 * ------------------------------------------------------------------------- */

#define ALERTS_PACK_VERSION  1
#define ALERTS_HEADER_SIZE   112
#define ALERTS_INDEX_ENTRY   16
#define ALERTS_POINT_SIZE    8
#define ALERTS_SEG_SIZE      10
#define ALERTS_CELL_E5       2000
#define ALERTS_MAX_CELLS     65536u
#define ALERTS_MAX_CELL_BYTES (128u * 1024u)

#define ALERTS_SEG_ONEWAY    0x01
#define ALERTS_SEG_CLASS(f)  (((f) >> 1) & 7)
#define ALERTS_SEG_SPLIT     0x10
#define ALERTS_SEG_REVERSED  0x20

typedef enum {
    ALERT_NONE = 0,
    ALERT_CAMERA,
    ALERT_RED_LIGHT,   /* red light camera */
    ALERT_BUMP,        /* bump, hump, table, cushion */
    ALERT_RUMBLE,
    ALERT_SIGNAL,      /* traffic lights, off by default */
    ALERT_HAZARD,      /* the owner's own mark */
    ALERT_TYPE_COUNT
} AlertType;

/* What a point's direction means. */
typedef enum {
    ALERT_DIR_NONE = 0,  /* unknown: only a tight corridor counts as ahead    */
    ALERT_DIR_AXIS,      /* a two way road: applies travelling either way     */
    ALERT_DIR_ONEWAY     /* applies only to traffic travelling this way       */
} AlertDirMode;

typedef enum {
    ALERTS_OK = 0,
    ALERTS_ERR_IO,
    ALERTS_ERR_MAGIC,
    ALERTS_ERR_VERSION,
    ALERTS_ERR_HEADER,
    ALERTS_ERR_INDEX,
    ALERTS_ERR_CRC,
    ALERTS_ERR_MEMORY
} AlertsError;

typedef struct {
    uint16_t version;
    uint32_t cell_count;
    uint32_t point_count;
    uint32_t seg_count;
    uint32_t file_size;
    uint32_t built_unix;
    int32_t  lat_min_e5, lon_min_e5, lat_max_e5, lon_max_e5;
    char     source[65];
} AlertsPackInfo;

/* Reads n bytes at an offset. Returns false on any short read. */
typedef struct {
    bool   (*read_at)(void *ctx, uint32_t offset, void *dst, uint32_t n);
    void    *ctx;
    uint32_t size;
} AlertsIo;

typedef struct AlertsPack AlertsPack;
typedef struct AlertsEngine AlertsEngine;

/* Takes a copy of io. A pack that fails any check is refused, never half used. */
AlertsError alerts_pack_open(AlertsPack **out, const AlertsIo *io);
AlertsError alerts_pack_open_file(AlertsPack **out, const char *path);
void        alerts_pack_close(AlertsPack *pack);
const AlertsPackInfo *alerts_pack_info(const AlertsPack *pack);
const char *alerts_error_text(AlertsError err);

/* Bytes the pack holds in RAM right now, and cells refused for a bad checksum. */
uint32_t alerts_pack_ram_bytes(const AlertsPack *pack);
uint32_t alerts_pack_bad_cells(const AlertsPack *pack);

/* -------------------------------------------------------------------------
 * Engine
 * ------------------------------------------------------------------------- */

#define ALERTS_MAX_PACKS    2      /* the PC built pack and the on-device area */
#define ALERTS_MAX_UPCOMING 32
#define ALERTS_MAX_MARKS    256

typedef struct {
    double   lat;
    double   lon;
    float    speed_mps;     /* use the filtered speed from Speedo */
    float    heading_deg;   /* only meaningful when has_heading */
    bool     has_heading;
    float    accuracy_m;    /* negative if unknown */
    uint64_t t_ms;
} AlertsInput;

typedef struct {
    AlertType type;         /* ALERT_NONE when this is empty */
    int32_t   lat_e5;
    int32_t   lon_e5;
    float     distance_m;   /* along the route when via_route */
    int       limit_kmh;    /* a camera's limit, 0 if unknown */
    bool      via_route;
} AlertHit;

typedef struct {
    int32_t lat_e5;
    int32_t lon_e5;
    uint8_t type;
    bool    ahead;          /* applies to this car; the rest are drawn smaller */
} AlertIcon;

typedef struct {
    AlertHit next;          /* nearest alert ahead, warned of yet or not       */
    AlertHit active;        /* the one to show: warned of and not yet passed   */
    bool     fired_now;     /* an alert crossed its warning distance this fix  */
    AlertType fired_type;

    int      limit_kmh;     /* limit on this road, 0 if unknown                */
    bool     over_limit;
    bool     over_limit_edge;   /* just went over: beep. At most every 30 s    */
    int      over_by_kmh;

    AlertIcon upcoming[ALERTS_MAX_UPCOMING];
    int      upcoming_count;
    bool     live;          /* false once the fixes stop                       */
} AlertsResult;

AlertsEngine *alerts_engine_new(void);
void          alerts_engine_free(AlertsEngine *e);

/* The engine does not own the pack. Slot 0 is alerts.bin, slot 1 the on-device
 * area. Pass NULL to detach, and always detach before closing a pack. */
void alerts_engine_set_pack(AlertsEngine *e, int slot, AlertsPack *pack);

void alerts_engine_set_type_enabled(AlertsEngine *e, AlertType type, bool enabled);
bool alerts_engine_type_enabled(const AlertsEngine *e, AlertType type);

/* km/h over the limit before it counts. Default 3. */
void alerts_engine_set_over_margin(AlertsEngine *e, int kmh);

/* Call for each new fix. route and nav may be NULL. Reads the SD card when the
 * car enters a new cell, at most a few small reads. Never call per frame. */
const AlertsResult *alerts_engine_update(AlertsEngine *e, const AlertsInput *in,
                                         const Route *route, const NavState *nav);

/* Call once a frame. Clears the display if fixes have stopped. No file access. */
const AlertsResult *alerts_engine_tick(AlertsEngine *e, uint64_t now_ms);

const AlertsResult *alerts_engine_result(const AlertsEngine *e);

/* Metres before an alert at which to warn, at a speed. */
float alerts_warn_distance_m(AlertType type, float speed_mps);

const char *alerts_type_name(AlertType type);

/* -------------------------------------------------------------------------
 * Personal marks: one line per mark in a plain text file, "lat,lon,type,heading".
 * There is no shared backend, so these only ever reach this one console.
 * ------------------------------------------------------------------------- */

int  alerts_marks_load(AlertsEngine *e, const char *path);  /* marks read */
int  alerts_marks_count(const AlertsEngine *e);

/* Saves a mark and warns about it from now on, in the direction it was made. */
bool alerts_mark_add(AlertsEngine *e, const char *path, double lat, double lon,
                     AlertType type, float heading_deg, bool has_heading);

/* Deletes marks within radius_m, for a mark made by mistake. Returns how many. */
int  alerts_mark_remove_near(AlertsEngine *e, const char *path, double lat, double lon,
                             float radius_m);

/* -------------------------------------------------------------------------
 * Building a pack on the console, from an Overpass reply read a chunk at a time.
 * Memory is bounded up front and nothing here recurses.
 * ------------------------------------------------------------------------- */

typedef struct AlertsBuilder AlertsBuilder;
typedef struct AlertsScanner AlertsScanner;

typedef struct {
    double south, west, north, east;
} AlertsBox;

AlertsBuilder *alerts_builder_new(int max_points, int max_segments);
void           alerts_builder_free(AlertsBuilder *b);

/* direction_sense says how to read direction_deg. */
#define ALERTS_SENSE_NONE     0
#define ALERTS_SENSE_DEGREES  1   /* the way a camera points */
#define ALERTS_SENSE_FORWARD  2   /* along the way, as drawn */
#define ALERTS_SENSE_BACKWARD 3
#define ALERTS_SENSE_BOTH     4

/* Road geometry goes in the direction it was drawn. oneway is 1, 0 or -1. */
void alerts_builder_add_point(AlertsBuilder *b, int32_t lat_e5, int32_t lon_e5, AlertType type,
                              int direction_deg, int direction_sense, int limit_kmh);
void alerts_builder_add_way(AlertsBuilder *b, const int32_t *lat_e5, const int32_t *lon_e5, int count,
                            int limit_forward, int limit_backward, int oneway, int road_class);

/* Counts after alerts_builder_write. */
int  alerts_builder_points(const AlertsBuilder *b);
int  alerts_builder_segments(const AlertsBuilder *b);
int  alerts_builder_dropped(const AlertsBuilder *b);

/* Fixes up directions, removes duplicates and writes the whole pack. f must be
 * seekable. coverage is what the pack is known to cover, even where it's empty. */
bool alerts_builder_write(AlertsBuilder *b, FILE *f, const AlertsBox *coverage, uint32_t built_unix);

AlertsScanner *alerts_scanner_new(AlertsBuilder *b, bool include_signals);
void           alerts_scanner_free(AlertsScanner *s);

/* Feed any size of chunk. Returns false once the input can't be a usable reply. */
bool alerts_scanner_feed(AlertsScanner *s, const void *data, size_t size);

/* True only for a complete document with no server remark: Overpass reports a
 * timeout with a normal status and a "remark" field, so a half reply parses. */
bool alerts_scanner_finish(AlertsScanner *s);
int  alerts_scanner_elements(const AlertsScanner *s);

/* The Overpass query for up to ALERTS_MAX_BOXES areas. False if it won't fit. */
#define ALERTS_MAX_BOXES 12
bool alerts_build_query(char *out, size_t size, const AlertsBox *boxes, int count,
                        bool include_signals);

/* Boxes along a route from a progress point: at most max_boxes, each padded by
 * pad_km. Returns how many. Covers as much of the route as max_boxes allows. */
int  alerts_route_boxes(const Route *route, float progress_m, float pad_km,
                        AlertsBox *boxes, int max_boxes);

/* Whether it's time to fetch this area: not covered by a pack or close to the
 * edge of it, or the data is old, and not too soon after the last attempt.
 * Backs off when attempts fail, since the server is a shared public one. */
bool alerts_refresh_due(const AlertsPackInfo *base, const AlertsPackInfo *area,
                        double lat, double lon, uint32_t now_unix,
                        uint64_t now_ms, uint64_t last_try_ms, int failures);

#endif /* ALERTS_H */
