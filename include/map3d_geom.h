#ifndef MAP3D_GEOM_H
#define MAP3D_GEOM_H

/*
 * map3d_geom.h  --  Triangles for the 3D vector map, built from one GeoTile.
 *
 * Pure C with no 3DS dependency, so tests/host runs it on a PC.
 *
 * Frame: metres in the tile frame, x east, y north, z up, origin at the tile's
 * south west corner (docs/GEO_DATA.md). map3d.c moves tiles into the shared
 * frame with a per-draw offset.
 *
 * Winding: every triangle is listed so that (b - a) x (c - a) points out of the
 * surface it belongs to, so counter-clockwise seen from outside is front-facing.
 * Roofs and road surfaces therefore have normals with z > 0.
 *
 * ASSUMPTIONS. These are design values, not data. They are used only where the
 * source gives nothing, and must never be shown to the user as if measured:
 *   - MAP3D_LANE_WIDTH_M: width per lane when lanes are known.
 *   - MAP3D_CLASS_WIDTH_M: road width per class when lanes are unknown.
 *   - MAP3D_LEVEL_HEIGHT_M: height per storey when a building has a level count
 *     but no height.
 *   - map3d_building_height_m: default height by footprint when neither is known.
 *   - MAP3D_LAYER_HEIGHT_M: bridge deck height per OSM layer.
 */

#include <stdbool.h>
#include <stdint.h>
#include "geo_tile.h"

#define MAP3D_LANE_WIDTH_M      3.5f
#define MAP3D_LEVEL_HEIGHT_M    3.0f
#define MAP3D_LAYER_HEIGHT_M    6.0f
#define MAP3D_RAMP_LENGTH_M     30.0f
#define MAP3D_MARK_LIFT_M       0.2f   /* markings sit this far above the road surface */
#define MAP3D_GROUND_Z_M       (-0.1f) /* ground quad below the roads */
#define MAP3D_ROUTE_WIDTH_M     7.0f
#define MAP3D_ROUTE_LIFT_M      0.5f   /* above the roads, below the car marker */
#define MAP3D_CAR_LIFT_M        1.0f   /* the car marker sits above the route ribbon */
#define MAP3D_CAR_LENGTH_M      7.0f   /* tip to tail of the arrow; larger than a car so it reads from 45 m */
#define MAP3D_MAX_HEIGHT_M      400.0f
#define MAP3D_BIG_FOOTPRINT_M2  60.0f  /* footprints this large or more are "big" for LOD */
#define MAP3D_CELL_M            275.0f /* building groups: square cells in the tile */
#define MAP3D_CELLS_PER_SIDE    4

/* Per-vertex colour. Float position in metres; 16 bytes. */
typedef struct {
    float   x, y, z;
    uint8_t r, g, b, a;
} Map3DVertex;

typedef enum {
    MAP3D_PART_GROUND = 0,
    MAP3D_PART_ROAD,
    MAP3D_PART_MARK,
    MAP3D_PART_BUILDING,
    MAP3D_PART_ROUTE,
    MAP3D_PART_CAR
} Map3DPart;

/* detail: 0 is drawn out to the far limit, 1 only near the car (see map3d.c). */
#define MAP3D_DETAIL_ALWAYS 0
#define MAP3D_DETAIL_NEAR   1

/* A contiguous run of vertices with its bounds in the tile frame. Building groups
 * are per cell and per size, so each one culls on its own. */
typedef struct {
    uint32_t first, count;
    float    min_x, min_y, max_x, max_y, max_z;
    uint8_t  part;     /* Map3DPart */
    uint8_t  detail;   /* MAP3D_DETAIL_* */
} Map3DRange;

typedef struct {
    Map3DVertex *verts;
    uint32_t     count;        /* vertices in use; a multiple of 3 */
    uint32_t     cap;
    Map3DRange  *ranges;
    uint32_t     range_count;
    uint32_t     range_cap;
    bool         failed;       /* an allocation failed: the contents are not usable */
} Map3DMesh;

/* Counts from the last map3d_geom_tile call. */
typedef struct {
    uint32_t roads;                 /* road ribbons emitted */
    uint32_t bridges;               /* of which elevated */
    uint32_t tunnels_skipped;       /* not drawn */
    uint32_t markings;
    uint32_t buildings;             /* footprints extruded */
    uint32_t buildings_height_data; /* height from the height tag */
    uint32_t buildings_height_levels;  /* from the level count x the assumed storey height */
    uint32_t buildings_height_default; /* from the footprint assumption */
    uint32_t roofs_failed;          /* triangulation failed: walls only */
    uint32_t dropped;               /* degenerate footprints */
} Map3DBuildStats;

void map3d_mesh_init(Map3DMesh *m);
void map3d_mesh_clear(Map3DMesh *m);   /* keeps the allocations */
void map3d_mesh_free(Map3DMesh *m);

/* Simplification for a small vertex budget. The zero value is full detail, which
 * the New 3DS uses. */
typedef struct {
    float simplify_m;        /* road and marking polylines: Douglas-Peucker tolerance, metres; 0 keeps every point */
    float min_building_m2;   /* footprints smaller than this are not drawn; 0 keeps all */
} Map3DGeomOpts;

/* Builds every surface of one tile into out (cleared first): ground, roads with
 * their bridges, markings, and buildings in cells. Returns false if out->failed
 * is set. stats may be NULL. */
bool map3d_geom_tile(const GeoTile *tile, Map3DMesh *out, Map3DBuildStats *stats);
bool map3d_geom_tile_opts(const GeoTile *tile, Map3DMesh *out, Map3DBuildStats *stats,
                          const Map3DGeomOpts *opts);

/* Detail levels for a tile's vertices when the budget is short. 0 keeps every
 * range. 1 drops markings and the small buildings. 2 keeps only the ground and the
 * roads. Ground and roads are kept at every level. */
#define MAP3D_DETAIL_LEVELS 3
bool map3d_range_kept(const Map3DRange *r, int level);
uint32_t map3d_kept_vertices(const Map3DMesh *m, int level);

/* A raised ribbon along a route polyline, in whatever frame the caller passes
 * (metres). The ribbon is lifted by MAP3D_ROUTE_LIFT_M above z. */
bool map3d_geom_route(const float *xs, const float *ys, int n, float z, Map3DMesh *out);

/* The car marker: a two-tone arrow (white edge, red body) lying flat, pointing
 * along heading_deg (compass, 0 north, clockwise). Centred on the origin, in
 * metres, lifted lift_m above z = 0. Every triangle faces up. */
bool map3d_geom_car(float heading_deg, float lift_m, Map3DMesh *out);

/* Full width of a road in metres, from lanes or the class default. Directional
 * halves get half of it. */
float map3d_road_width_m(const GeoRoad *road);

/* Default class width in metres (the assumption table). */
float map3d_class_width_m(int road_class);

/* Height in metres. source_out: 0 from the height tag, 1 from levels times the
 * assumed storey height, 2 from the footprint assumption. footprint_m2 is used
 * only for source 2. */
float map3d_building_height_m(const GeoBuilding *b, float footprint_m2, uint8_t *source_out);

/* Area of a closed ring given in metres, always positive. */
float map3d_ring_area_m2(const GeoPt *pts, int n);

#endif /* MAP3D_GEOM_H */
