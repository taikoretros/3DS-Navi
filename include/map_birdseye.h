#ifndef MAP_BIRDSEYE_H
#define MAP_BIRDSEYE_H

/*
 * map_birdseye.h  --  Tilted heading-up map, in the style of old Japanese car
 * navigation units: map in perspective, pseudo horizon and sky above it.
 *
 * Geometry here is pure and tested on a PC. The GPU part draws raster tiles with
 * its own shader and has to be followed by C2D_Prepare(), because citro2d's
 * shader is no longer bound.
 *
 * World positions are pixels at the near zoom, relative to the car, x east and
 * y south, so floats stay accurate at any place on Earth.
 */

#include <stdbool.h>
#include <stdint.h>
#include "route.h"

/* Each band is one zoom further out and twice the distance, a mipmap chain made
 * of tiles, since the fixed tile textures have no mipmaps of their own. */
#define BIRDSEYE_BANDS     4
#define BIRDSEYE_MAX_TILES 48

/* Screen rows on the 240 high top screen. */
#define BIRDSEYE_HORIZON_Y 40
#define BIRDSEYE_CAR_Y     180

typedef struct {
    float sin_h, cos_h;      /* heading */
    float sin_p, cos_p;      /* how far the camera looks down */
    float height;            /* camera height */
    float back;              /* camera distance behind the car */
    float fx, fy;            /* projection scale in clip space */
    float near_z, far_z;
    float rows[4][4];        /* world to clip, rotated for the sideways screen */
    float bottom_t;          /* distance ahead of the car of the bottom screen row */
} BirdseyeCamera;

typedef struct {
    int   x, y, zoom;
    int   band;
    float world_x, world_y;  /* top left corner */
    float size;
} BirdseyeTile;

typedef struct {
    double lat, lon;         /* the car */
    float  heading_deg;
    int    zoom;             /* near band zoom */
    bool   night;

    /* All optional: the map works with no route. */
    const Route *route;
    int    route_segment;    /* NavState.segment: the line is drawn from there on */
} BirdseyeView;

typedef struct {
    int tiles_drawn;
    int tiles_exact;
    int tiles_missing;
    int requests;
    int route_points;
    int vertices;
} BirdseyeStats;

/* Pure geometry -------------------------------------------------------------- */

void birdseye_camera_setup(BirdseyeCamera *cam, float heading_deg);

/* Ground point to screen pixels. Returns false if it's behind the camera. */
bool birdseye_project(const BirdseyeCamera *cam, float world_x, float world_y,
                      float *screen_x, float *screen_y);

/* Lists the tiles to draw, farthest first, near band last, so drawing them in
 * order paints each band over the coarser one under it. If max is too small the
 * farthest are the ones left out. car_x and car_y are the car's world pixels at
 * the near zoom. Returns the count. */
int birdseye_visible_tiles(const BirdseyeCamera *cam, double car_x, double car_y, int zoom,
                           BirdseyeTile *out, int max);

/* Turns a heading towards a target at a limited rate, the short way round, so a
 * GPS update doesn't spin the whole world in one frame. */
float birdseye_turn_towards(float current_deg, float target_deg, float dt_s);

/* A sensible near zoom for a speed: closer in town, further out on a highway,
 * where the next junction needs more warning. */
int birdseye_zoom_for_speed(float speed_mps);

/* Ground metres per screen pixel at the car. */
float birdseye_metres_per_pixel(double lat, int zoom);

/* GPU ------------------------------------------------------------------------ */

bool map_birdseye_init(void);
void map_birdseye_exit(void);

/* Draws to the current target. Call after C2D_SceneBegin, then C2D_Prepare(). */
void map_birdseye_render(const BirdseyeView *view);

const BirdseyeStats *map_birdseye_stats(void);

#endif /* MAP_BIRDSEYE_H */
