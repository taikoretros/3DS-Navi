#ifndef ROUTE_H
#define ROUTE_H

/*
 * route.h  --  Route parsing and live route progress.
 *
 * Pure logic with no libctru dependency; see tests/host/test_route.c. nav.c
 * adds the background download and main.c draws the result.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "gps_parse.h"

#define ROUTE_MAX_POINTS 4096
#define ROUTE_MAX_STEPS  256
#define ROUTE_NAME_LEN   48

/* Junction data kept per step, for the enlarged junction view. Eight arms covers
 * nearly every real node; anything beyond that is dropped, never the arms the
 * route uses. */
#define ROUTE_MAX_ARMS   8
#define ROUTE_MAX_LANES  8
#define ROUTE_NO_ARM     0xFF

/* Road numbers, exit numbers and signposted destinations are short and most
 * steps have none, so they share one pool rather than a field in every step. */
#define ROUTE_POOL_SIZE  4096
#define ROUTE_POOL_ENTRY 40

/* Zoom level of the stored world pixels. Anything up to the app's maximum zoom
 * is a simple right shift of these. */
#define ROUTE_PIXEL_ZOOM 20

typedef enum {
    ROUTE_TURN_STRAIGHT = 0,
    ROUTE_TURN_SLIGHT_RIGHT,
    ROUTE_TURN_RIGHT,
    ROUTE_TURN_SHARP_RIGHT,
    ROUTE_TURN_UTURN,
    ROUTE_TURN_SHARP_LEFT,
    ROUTE_TURN_LEFT,
    ROUTE_TURN_SLIGHT_LEFT,
    ROUTE_TURN_ARRIVE
} RouteTurn;

/* Painted arrows on a lane. Sharp turns count as plain left or right, because
 * that's all a small lane symbol can show. */
#define ROUTE_LANE_LEFT         0x01
#define ROUTE_LANE_SLIGHT_LEFT  0x02
#define ROUTE_LANE_STRAIGHT     0x04
#define ROUTE_LANE_SLIGHT_RIGHT 0x08
#define ROUTE_LANE_RIGHT        0x10
#define ROUTE_LANE_UTURN        0x20
#define ROUTE_LANE_RECOMMENDED  0x80   /* this lane works for the route */

/* Step flags */
#define ROUTE_STEP_MINOR      0x01     /* name change or carry straight on, nothing to do */
#define ROUTE_STEP_HIGHWAY    0x02     /* fast road: motorway class, or fast and long */
#define ROUTE_STEP_ROUNDABOUT 0x04
#define ROUTE_STEP_RAMP       0x08     /* slip road, on or off */
#define ROUTE_STEP_FORK       0x10

typedef struct {
    uint8_t arm_count;                  /* 0 when the response had no intersections */
    uint8_t in_arm;                     /* ROUTE_NO_ARM at the start of a route */
    uint8_t out_arm;                    /* ROUTE_NO_ARM at the destination */
    uint8_t entry_mask;                 /* bit per arm: traffic may leave along it */
    uint8_t bearing2[ROUTE_MAX_ARMS];   /* degrees / 2, pointing away from the node */
    uint8_t bearing_before2;            /* direction of travel on arrival, degrees / 2 */
    uint8_t bearing_after2;             /* direction of travel on leaving */
    uint8_t lane_count;
    uint8_t lanes[ROUTE_MAX_LANES];     /* ROUTE_LANE_* bits, leftmost first */
} RouteJunction;

typedef struct {
    int       first_point;   /* point where this step's manoeuvre happens */
    float     length_m;
    float     duration_s;
    RouteTurn turn;
    uint8_t   roundabout_exit;
    uint8_t   flags;         /* ROUTE_STEP_* */
    uint8_t   name_offset;   /* street name inside text, see route_step_name */
    uint16_t  ref_string;    /* pool offsets, see route_string */
    uint16_t  exit_string;
    uint16_t  dest_string;
    RouteJunction junction;
    char      text[ROUTE_NAME_LEN + 32];
} RouteStep;

typedef struct {
    /* One array each so nothing is padded: at 4096 points this is the bulk of
     * the structure. */
    int32_t   lat_e6[ROUTE_MAX_POINTS];
    int32_t   lon_e6[ROUTE_MAX_POINTS];
    int32_t   pixel_x[ROUTE_MAX_POINTS];   /* world pixels at ROUTE_PIXEL_ZOOM */
    int32_t   pixel_y[ROUTE_MAX_POINTS];
    float     along_m[ROUTE_MAX_POINTS];   /* distance from the start */
    int       point_count;

    RouteStep steps[ROUTE_MAX_STEPS];
    int       step_count;

    float     total_m;
    float     total_s;

    char      pool[ROUTE_POOL_SIZE];
    int       pool_used;
} Route;

typedef struct {
    bool  active;
    bool  arrived;
    bool  off_route;        /* needs a new route */
    bool  on_route;         /* latest fix snapped to the line */
    int   segment;          /* polyline segment the position snapped to */
    int   next_step;        /* index of the upcoming manoeuvre */
    float progress_m;
    float remaining_m;
    float remaining_s;
    float next_turn_m;      /* distance to the upcoming manoeuvre */
    float cross_track_m;
    int   off_count;
    double snapped_lat;
    double snapped_lon;
} NavState;

/* What one arm of a junction is for the driver. */
typedef enum {
    ROUTE_ARM_IN = 0,       /* the road being driven on, always angle 180 */
    ROUTE_ARM_OUT,          /* the road the route takes */
    ROUTE_ARM_SIDE,         /* another road */
    ROUTE_ARM_NO_ENTRY      /* another road, but one-way against us */
} RouteArmKind;

/* One arm, turned so the car's direction of travel is straight up the picture.
 * angle_deg is clockwise from straight ahead, -180 to 180. */
typedef struct {
    float        angle_deg;
    RouteArmKind kind;
} RouteArm;

/* Upcoming manoeuvre, for the turn list. */
typedef struct {
    int   step;
    float distance_m;
} RouteAhead;

/* Voice-style prompts, the milestones Japanese units use: about 700 m and 300 m
 * out, then "shortly". Fast roads get 2 km and 1 km as well. */
typedef enum {
    ROUTE_PROMPT_NONE = 0,
    ROUTE_PROMPT_2KM,
    ROUTE_PROMPT_1KM,
    ROUTE_PROMPT_700M,
    ROUTE_PROMPT_300M,
    ROUTE_PROMPT_100M
} RoutePrompt;

typedef struct {
    int         step;
    RoutePrompt last;
} RoutePromptState;

/* Parses an OSRM /route response requested with steps=true&geometries=geojson. */
bool route_parse_osrm(Route *route, const char *json, size_t size);

/* Parses the debug proxy's {"next":..,"distance_m":..,"poly":"lat,lon;..."}. */
bool route_parse_poly(Route *route, const char *json, size_t size);

/* Builds a /route URL. base has no trailing slash. Returns false if it won't fit. */
bool route_build_url(char *url, size_t size, const char *base,
                     double from_lat, double from_lon, double to_lat, double to_lon);

void nav_start(NavState *nav);

/* Advances along the route using a new fix. */
void nav_update(NavState *nav, const Route *route, const GpsFix *fix);

/* World pixel at ROUTE_PIXEL_ZOOM for a coordinate. */
void route_world_pixel(double lat, double lon, int32_t *x, int32_t *y);

/* Compass bearing of a polyline segment, 0 to 360. Steadier than GPS course at low
 * speed, so it's the better heading for a map that turns with the road. */
float route_segment_bearing(const Route *route, int segment);

/* A pooled string, "" when absent. */
const char *route_string(const Route *route, uint16_t offset);

/* The street a step turns onto, without the action words. "" when unnamed. */
const char *route_step_name(const RouteStep *step);

/* The first step from `from` onwards the driver has to act on. Returns -1 if
 * none is left. A name change is not a manoeuvre, so the list skips it. */
int route_next_manoeuvre(const Route *route, int from);

/* Fills out[] with the next manoeuvres and their distances. Returns how many. */
int route_upcoming(const Route *route, const NavState *nav, RouteAhead *out, int max);

/* True while the road being driven is a fast one, which selects the highway
 * panel. */
bool route_on_highway(const Route *route, const NavState *nav);

/* Lays out a step's junction for drawing. arms[] needs ROUTE_MAX_ARMS + 1 entries.
 * Close arms are spread apart until they can be told apart at this size, keeping
 * their order. A step with no intersection data gets a picture made from its
 * turn type. The in arm is always last. Returns the arm count. */
int route_junction_arms(const RouteStep *step, RouteArm *arms);

/* Reports a milestone once, the moment it's passed. */
void route_prompt_reset(RoutePromptState *state);
RoutePrompt route_prompt_update(RoutePromptState *state, int step, float distance_m, bool fast_road);

#endif /* ROUTE_H */
