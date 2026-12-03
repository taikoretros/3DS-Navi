#ifndef GEO_TILE_H
#define GEO_TILE_H

/*
 * Shared interface: Abu Dhabi geographic data for the 3D renderer and
 * navigation. Built on a PC by tools/geo/, read on the 3DS from one pack file.
 * No 3DS dependencies, so it's tested on a PC.
 *
 * Unknown is unknown: every attribute that the source data doesn't give is
 * stored as its UNKNOWN value, never guessed.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define GEO_TILE_ZOOM   15                       /* Web Mercator tiles, about 1.1 km in Abu Dhabi */
#define GEO_PACK_PATH   "sdmc:/3ds_google_maps/geo/abudhabi.geo"
#define GEO_UNKNOWN     (-1)

typedef enum {
    GEO_ROAD_MOTORWAY = 0, GEO_ROAD_TRUNK, GEO_ROAD_PRIMARY, GEO_ROAD_SECONDARY,
    GEO_ROAD_TERTIARY, GEO_ROAD_RESIDENTIAL, GEO_ROAD_SERVICE, GEO_ROAD_LINK,
    GEO_ROAD_OTHER, GEO_ROAD_CLASS_COUNT
} GeoRoadClass;

enum {
    GEO_FLAG_ONEWAY     = 1 << 0,   /* points run in the direction of travel */
    GEO_FLAG_BRIDGE     = 1 << 1,
    GEO_FLAG_TUNNEL     = 1 << 2,
    GEO_FLAG_ROUNDABOUT = 1 << 3,
    GEO_FLAG_DIRECTIONAL = 1 << 4   /* one direction of a two-way road, split so a correction can apply to it alone */
};

typedef enum {
    GEO_SRC_OSM = 0,
    GEO_SRC_GOV,           /* a government dataset whose licence allows it */
    GEO_SRC_CORRECTION     /* the local correction database */
} GeoSource;

typedef struct { float x, y; } GeoPt;   /* metres from the tile's south west corner, x east, y north */

typedef struct {
    uint32_t first_pt;
    uint16_t pt_count;
    uint8_t  road_class;       /* GeoRoadClass */
    uint8_t  flags;
    int8_t   layer;            /* OSM layer, 0 when not given */
    int8_t   lanes;            /* total, or GEO_UNKNOWN */
    int8_t   lanes_forward;    /* or GEO_UNKNOWN */
    int8_t   lanes_backward;   /* or GEO_UNKNOWN */
    int16_t  maxspeed_kmh;     /* or GEO_UNKNOWN */
    uint8_t  source;           /* GeoSource of the attribute with the highest precedence */
    uint8_t  confidence;       /* 0 unverified to 3 verified */
    uint32_t name;             /* offset into strings, or UINT32_MAX for none */
    uint64_t osm_way_id;       /* 0 if not from OSM */
} GeoRoad;

typedef struct {
    uint32_t first_pt;         /* closed ring, last point not repeated */
    uint16_t pt_count;
    int16_t  height_dm;        /* decimetres, or GEO_UNKNOWN */
    int8_t   levels;           /* or GEO_UNKNOWN */
    uint8_t  source;
} GeoBuilding;

typedef struct {
    GeoPt    pos;
    uint32_t name;             /* offset into strings */
    uint8_t  kind;
} GeoLandmark;

typedef struct {
    int      tx, ty;           /* tile indices at GEO_TILE_ZOOM */
    double   south, west, north, east;
    float    width_m, height_m;
    GeoPt       *pts;       uint32_t pt_count;
    GeoRoad     *roads;     uint32_t road_count;
    GeoBuilding *buildings; uint32_t building_count;
    GeoLandmark *landmarks; uint32_t landmark_count;
    char        *strings;   uint32_t strings_size;
} GeoTile;

typedef struct GeoPack GeoPack;

GeoPack *geo_pack_open(const char *path);
void     geo_pack_close(GeoPack *pack);
bool     geo_pack_has_tile(const GeoPack *pack, int tx, int ty);
bool     geo_pack_load(GeoPack *pack, int tx, int ty, GeoTile *out);   /* caller frees with geo_tile_free */
bool     geo_tile_parse(const void *data, size_t size, GeoTile *out);  /* one tile's bytes */
void     geo_tile_free(GeoTile *tile);

void geo_tile_index(double lat, double lon, int *tx, int *ty);
void geo_tile_local(const GeoTile *tile, double lat, double lon, float *x, float *y);
const char *geo_tile_string(const GeoTile *tile, uint32_t offset);       /* "" for none */

#endif /* GEO_TILE_H */
