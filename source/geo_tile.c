/*
 * Reader for the geographic pack written by tools/geo/build_geo.py.
 * Format: docs/GEO_DATA.md. Only the standard C library, so it builds for the
 * 3DS (devkitARM) and for the PC tests. Every offset and count from the file is
 * checked before use, and a malformed pack is rejected, never partly read.
 */

#include "geo_tile.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define GEO_HEADER_SIZE      32u
#define GEO_INDEX_ENTRY      16u
#define GEO_TILE_HEADER      20u
#define GEO_PT_SIZE          4u
#define GEO_ROAD_SIZE        28u
#define GEO_BUILDING_SIZE    10u
#define GEO_LANDMARK_SIZE    9u
#define GEO_PACK_VERSION     1u
#define GEO_EARTH_R          6371000.0
#define GEO_MAX_TILE_BYTES   (4u * 1024u * 1024u)
#define GEO_MAX_TILES        (1u << 20)
#define GEO_FLAG_MASK       0x1Fu          /* the four GEO_FLAG_ bits plus FLAG_HALF */

struct GeoIndexEntry {
    int32_t  tx, ty;
    uint32_t offset, size;
};

struct GeoPack {
    FILE *fp;
    uint32_t total_size;
    uint32_t tile_count;
    struct GeoIndexEntry *index;
};

/* Little-endian readers over a bounded buffer. Callers check the length first. */
static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t rd32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static uint64_t rd64(const uint8_t *p)
{
    return (uint64_t)rd32(p) | ((uint64_t)rd32(p + 4) << 32);
}
static int16_t rd_i16(const uint8_t *p) { return (int16_t)rd16(p); }
static int8_t  rd_i8(const uint8_t *p)  { return (int8_t)p[0]; }

static bool read_at(FILE *fp, uint32_t offset, void *buf, size_t n)
{
    if (fseek(fp, (long)offset, SEEK_SET) != 0)
        return false;
    return fread(buf, 1, n, fp) == n;
}

static void tile_bounds(int tx, int ty, GeoTile *t)
{
    const double n = 32768.0;   /* 2^GEO_TILE_ZOOM */
    const double pi = 3.14159265358979323846;
    t->west  = tx / n * 360.0 - 180.0;
    t->east  = (tx + 1) / n * 360.0 - 180.0;
    t->north = atan(sinh(pi * (1.0 - 2.0 * ty / n))) * 180.0 / pi;
    t->south = atan(sinh(pi * (1.0 - 2.0 * (ty + 1) / n))) * 180.0 / pi;
    double dy = GEO_EARTH_R * pi / 180.0;
    double dx = dy * cos((t->south + t->north) / 2.0 * pi / 180.0);
    t->width_m  = (float)((t->east - t->west) * dx);
    t->height_m = (float)((t->north - t->south) * dy);
}

/* Parses one tile. On failure out is left zeroed and nothing is leaked. */
bool geo_tile_parse(const void *data, size_t size, GeoTile *out)
{
    if (!out)
        return false;
    memset(out, 0, sizeof *out);
    const uint8_t *b = (const uint8_t *)data;
    if (!b || size < GEO_TILE_HEADER)
        return false;

    uint64_t npts = rd32(b), nroads = rd32(b + 4), nbld = rd32(b + 8);
    uint64_t nlm = rd32(b + 12), nstr = rd32(b + 16);
    uint64_t need = GEO_TILE_HEADER + npts * GEO_PT_SIZE + nroads * GEO_ROAD_SIZE
                  + nbld * GEO_BUILDING_SIZE + nlm * GEO_LANDMARK_SIZE + nstr;
    if (need != (uint64_t)size)
        return false;                       /* exact length: no trailing or missing bytes */
    if (nstr < 1)
        return false;
    const uint8_t *strs = b + size - nstr;
    if (strs[0] != 0 || strs[nstr - 1] != 0)
        return false;                       /* empty string at offset 0, last string terminated */

    const uint8_t *p = b + GEO_TILE_HEADER;
    const uint8_t *proad = p + npts * GEO_PT_SIZE;
    const uint8_t *pbld = proad + nroads * GEO_ROAD_SIZE;
    const uint8_t *plm = pbld + nbld * GEO_BUILDING_SIZE;

    GeoPt *pts = NULL;
    GeoRoad *roads = NULL;
    GeoBuilding *blds = NULL;
    GeoLandmark *lms = NULL;
    char *strings = NULL;

    if (npts) {
        pts = calloc((size_t)npts, sizeof *pts);
        if (!pts) goto fail;
        for (uint64_t i = 0; i < npts; i++) {
            pts[i].x = rd_i16(p + i * GEO_PT_SIZE) / 10.0f;
            pts[i].y = rd_i16(p + i * GEO_PT_SIZE + 2) / 10.0f;
        }
    }
    if (nroads) {
        roads = calloc((size_t)nroads, sizeof *roads);
        if (!roads) goto fail;
        for (uint64_t i = 0; i < nroads; i++) {
            const uint8_t *r = proad + i * GEO_ROAD_SIZE;
            GeoRoad *d = &roads[i];
            d->first_pt = rd32(r);
            d->pt_count = rd16(r + 4);
            d->road_class = r[6];
            d->flags = r[7];
            d->layer = rd_i8(r + 8);
            d->lanes = rd_i8(r + 9);
            d->lanes_forward = rd_i8(r + 10);
            d->lanes_backward = rd_i8(r + 11);
            d->maxspeed_kmh = rd_i16(r + 12);
            d->source = r[14];
            d->confidence = r[15];
            d->name = rd32(r + 16);
            d->osm_way_id = rd64(r + 20);
            if (d->pt_count < 1 || (uint64_t)d->first_pt + d->pt_count > npts) goto fail;
            if (d->road_class >= GEO_ROAD_CLASS_COUNT || (d->flags & ~GEO_FLAG_MASK)) goto fail;
            if (d->source > GEO_SRC_CORRECTION || d->confidence > 3) goto fail;
            if (d->name != UINT32_MAX && d->name >= nstr) goto fail;
            if (d->lanes != GEO_UNKNOWN && (d->lanes < 1 || d->lanes > 12)) goto fail;
            if (d->lanes_forward != GEO_UNKNOWN && (d->lanes_forward < 1 || d->lanes_forward > 12)) goto fail;
            if (d->lanes_backward != GEO_UNKNOWN && (d->lanes_backward < 1 || d->lanes_backward > 12)) goto fail;
            if (d->maxspeed_kmh != GEO_UNKNOWN && (d->maxspeed_kmh < 5 || d->maxspeed_kmh > 200)) goto fail;
        }
    }
    if (nbld) {
        blds = calloc((size_t)nbld, sizeof *blds);
        if (!blds) goto fail;
        for (uint64_t i = 0; i < nbld; i++) {
            const uint8_t *r = pbld + i * GEO_BUILDING_SIZE;
            GeoBuilding *d = &blds[i];
            d->first_pt = rd32(r);
            d->pt_count = rd16(r + 4);
            d->height_dm = rd_i16(r + 6);
            d->levels = rd_i8(r + 8);
            d->source = r[9];
            if (d->pt_count < 3 || (uint64_t)d->first_pt + d->pt_count > npts) goto fail;
            if (d->height_dm != GEO_UNKNOWN && (d->height_dm < 0 || d->height_dm > 30000)) goto fail;
            if (d->levels != GEO_UNKNOWN && d->levels < 1) goto fail;
            if (d->source > GEO_SRC_CORRECTION) goto fail;
        }
    }
    if (nlm) {
        lms = calloc((size_t)nlm, sizeof *lms);
        if (!lms) goto fail;
        for (uint64_t i = 0; i < nlm; i++) {
            const uint8_t *r = plm + i * GEO_LANDMARK_SIZE;
            GeoLandmark *d = &lms[i];
            d->pos.x = rd_i16(r) / 10.0f;
            d->pos.y = rd_i16(r + 2) / 10.0f;
            d->name = rd32(r + 4);
            d->kind = r[8];
            if (d->name != UINT32_MAX && d->name >= nstr) goto fail;
        }
    }
    strings = malloc((size_t)nstr);
    if (!strings) goto fail;
    memcpy(strings, strs, (size_t)nstr);

    out->pts = pts;            out->pt_count = (uint32_t)npts;
    out->roads = roads;        out->road_count = (uint32_t)nroads;
    out->buildings = blds;     out->building_count = (uint32_t)nbld;
    out->landmarks = lms;      out->landmark_count = (uint32_t)nlm;
    out->strings = strings;    out->strings_size = (uint32_t)nstr;
    return true;

fail:
    free(pts);
    free(roads);
    free(blds);
    free(lms);
    free(strings);
    memset(out, 0, sizeof *out);
    return false;
}

void geo_tile_free(GeoTile *tile)
{
    if (!tile)
        return;
    free(tile->pts);
    free(tile->roads);
    free(tile->buildings);
    free(tile->landmarks);
    free(tile->strings);
    memset(tile, 0, sizeof *tile);
}

GeoPack *geo_pack_open(const char *path)
{
    if (!path)
        return NULL;
    FILE *fp = fopen(path, "rb");
    if (!fp)
        return NULL;
    uint8_t h[GEO_HEADER_SIZE];
    if (fread(h, 1, sizeof h, fp) != sizeof h || memcmp(h, "GEO1", 4) != 0)
        goto fail;
    if (rd16(h + 4) != GEO_PACK_VERSION || h[6] != GEO_TILE_ZOOM)
        goto fail;
    uint32_t count = rd32(h + 8), index_off = rd32(h + 12), total = rd32(h + 16);
    if (index_off != GEO_HEADER_SIZE || count > GEO_MAX_TILES)
        goto fail;
    if (fseek(fp, 0, SEEK_END) != 0)
        goto fail;
    long file_size = ftell(fp);
    if (file_size < (long)GEO_HEADER_SIZE || (uint64_t)file_size != total)
        goto fail;                          /* the header must describe this file exactly */
    uint64_t index_end = (uint64_t)index_off + (uint64_t)count * GEO_INDEX_ENTRY;
    if (index_end > total)
        goto fail;

    GeoPack *pack = calloc(1, sizeof *pack);
    if (!pack)
        goto fail;
    pack->fp = fp;
    pack->total_size = total;
    pack->tile_count = count;
    if (count) {
        pack->index = calloc(count, sizeof *pack->index);
        uint8_t *raw = malloc((size_t)count * GEO_INDEX_ENTRY);
        if (!pack->index || !raw) {
            free(pack->index);
            free(raw);
            free(pack);
            goto fail;
        }
        if (!read_at(fp, index_off, raw, (size_t)count * GEO_INDEX_ENTRY)) {
            free(pack->index);
            free(raw);
            free(pack);
            goto fail;
        }
        const uint32_t tiles_per_side = 1u << GEO_TILE_ZOOM;
        for (uint32_t i = 0; i < count; i++) {
            const uint8_t *e = raw + (size_t)i * GEO_INDEX_ENTRY;
            struct GeoIndexEntry *x = &pack->index[i];
            x->tx = (int32_t)rd32(e);
            x->ty = (int32_t)rd32(e + 4);
            x->offset = rd32(e + 8);
            x->size = rd32(e + 12);
            bool bad = x->tx < 0 || x->ty < 0 || (uint32_t)x->tx >= tiles_per_side
                    || (uint32_t)x->ty >= tiles_per_side
                    || x->offset < index_end || x->size < GEO_TILE_HEADER
                    || x->size > GEO_MAX_TILE_BYTES
                    || (uint64_t)x->offset + x->size > total;
            if (i > 0) {
                const struct GeoIndexEntry *q = &pack->index[i - 1];
                if (q->tx > x->tx || (q->tx == x->tx && q->ty >= x->ty))
                    bad = true;             /* sorted by (tx, ty) and no duplicates */
            }
            if (bad) {
                free(raw);
                free(pack->index);
                free(pack);
                goto fail;
            }
        }
        free(raw);
    }
    return pack;

fail:
    fclose(fp);
    return NULL;
}

void geo_pack_close(GeoPack *pack)
{
    if (!pack)
        return;
    if (pack->fp)
        fclose(pack->fp);
    free(pack->index);
    free(pack);
}

static const struct GeoIndexEntry *find_entry(const GeoPack *pack, int tx, int ty)
{
    uint32_t lo = 0, hi = pack->tile_count;
    while (lo < hi) {
        uint32_t mid = lo + (hi - lo) / 2;
        const struct GeoIndexEntry *e = &pack->index[mid];
        if (e->tx < tx || (e->tx == tx && e->ty < ty))
            lo = mid + 1;
        else
            hi = mid;
    }
    if (lo < pack->tile_count && pack->index[lo].tx == tx && pack->index[lo].ty == ty)
        return &pack->index[lo];
    return NULL;
}

bool geo_pack_has_tile(const GeoPack *pack, int tx, int ty)
{
    return pack && find_entry(pack, tx, ty) != NULL;
}

bool geo_pack_load(GeoPack *pack, int tx, int ty, GeoTile *out)
{
    if (!out)
        return false;
    memset(out, 0, sizeof *out);
    if (!pack)
        return false;
    const struct GeoIndexEntry *e = find_entry(pack, tx, ty);
    if (!e)
        return false;
    uint8_t *buf = malloc(e->size);
    if (!buf)
        return false;
    bool ok = read_at(pack->fp, e->offset, buf, e->size) && geo_tile_parse(buf, e->size, out);
    free(buf);
    if (!ok)
        return false;
    out->tx = tx;
    out->ty = ty;
    tile_bounds(tx, ty, out);
    return true;
}

void geo_tile_index(double lat, double lon, int *tx, int *ty)
{
    const double n = 32768.0;
    const double pi = 3.14159265358979323846;
    if (lat > 85.0511) lat = 85.0511;
    if (lat < -85.0511) lat = -85.0511;
    double fx = floor((lon + 180.0) / 360.0 * n);
    double lr = lat * pi / 180.0;
    double fy = floor((1.0 - log(tan(lr) + 1.0 / cos(lr)) / pi) / 2.0 * n);
    if (fx < 0) fx = 0;
    if (fx > n - 1) fx = n - 1;
    if (fy < 0) fy = 0;
    if (fy > n - 1) fy = n - 1;
    if (tx) *tx = (int)fx;
    if (ty) *ty = (int)fy;
}

void geo_tile_local(const GeoTile *tile, double lat, double lon, float *x, float *y)
{
    const double pi = 3.14159265358979323846;
    double dy = GEO_EARTH_R * pi / 180.0;
    double dx = dy * cos((tile->south + tile->north) / 2.0 * pi / 180.0);
    if (x) *x = (float)((lon - tile->west) * dx);
    if (y) *y = (float)((lat - tile->south) * dy);
}

const char *geo_tile_string(const GeoTile *tile, uint32_t offset)
{
    static const char empty[1] = {0};
    if (!tile || !tile->strings || offset == UINT32_MAX || offset >= tile->strings_size)
        return empty;
    return tile->strings + offset;
}
