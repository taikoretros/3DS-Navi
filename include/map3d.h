#ifndef MAP3D_H
#define MAP3D_H

/*
 * Shared interface: the 3D vector map (roads, markings, buildings) from the
 * geographic pack, with a perspective camera that follows the car.
 * It draws its own citro3d pass; main calls C2D_Prepare() afterwards.
 */

#include <3ds.h>
#include <citro3d.h>
#include <stdbool.h>
#include "geo_tile.h"
#include "route.h"

typedef struct {
    double          lat, lon;
    float           heading_deg;   /* direction the camera looks */
    float           speed_mps;     /* for zoom by context */
    bool            has_fix;
    const Route    *route;         /* NULL without a route */
    const NavState *nav;
    float           next_turn_m;   /* distance to the next manoeuvre, or -1 */
    bool            night;
} Map3DView;

typedef struct {
    float    frame_ms;             /* CPU time of the last map3d_draw */
    unsigned tiles_loaded;
    unsigned roads_drawn;
    unsigned buildings_drawn;
    unsigned triangles;
} Map3DStats;

bool map3d_init(const char *pack_path);    /* false if the pack is missing: caller keeps the 2D map */
void map3d_shutdown(void);
bool map3d_ready(void);
void map3d_update(const Map3DView *view, u32 dt_ms);  /* camera, tile streaming */
void map3d_draw(C3D_RenderTarget *target, float iod); /* iod 0 for mono; sign picks the eye */
void map3d_stats(Map3DStats *out);

#endif /* MAP3D_H */
