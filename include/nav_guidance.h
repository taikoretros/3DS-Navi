#ifndef NAV_GUIDANCE_H
#define NAV_GUIDANCE_H

/*
 * Shared interface: what the driver should do next, worked out from the active
 * route. Used by the Japanese navigation screens, the plain map banner and the
 * voice service. No 3DS dependencies, so it's tested on a PC.
 *
 * Lane data appears only when the route itself carries it (OSRM intersections).
 */

#include <stdbool.h>
#include <stdint.h>
#include "route.h"

typedef enum {
    GUIDE_PHASE_NONE = 0,      /* no route */
    GUIDE_PHASE_CRUISE,        /* next manoeuvre is far */
    GUIDE_PHASE_APPROACH,      /* inside the junction range: show the enlarged view */
    GUIDE_PHASE_ARRIVED
} GuidePhase;

typedef enum {
    GUIDE_TURN_STRAIGHT = 0, GUIDE_TURN_SLIGHT_LEFT, GUIDE_TURN_LEFT, GUIDE_TURN_SHARP_LEFT,
    GUIDE_TURN_SLIGHT_RIGHT, GUIDE_TURN_RIGHT, GUIDE_TURN_SHARP_RIGHT, GUIDE_TURN_UTURN,
    GUIDE_TURN_ROUNDABOUT, GUIDE_TURN_MERGE, GUIDE_TURN_FORK_LEFT, GUIDE_TURN_FORK_RIGHT,
    GUIDE_TURN_EXIT_LEFT, GUIDE_TURN_EXIT_RIGHT, GUIDE_TURN_ARRIVE
} GuideTurn;

#define GUIDE_MAX_LANES 8

typedef struct {
    GuidePhase  phase;
    GuideTurn   turn;
    int         step;              /* route step index, or -1 */
    float       distance_m;        /* to the manoeuvre */
    float       remaining_m;       /* to the destination */
    float       remaining_s;
    const char *road_name;         /* road after the manoeuvre, "" if unknown */
    const char *exit_ref;          /* motorway exit number, "" if none */
    bool        highway_exit;
    bool        on_highway;
    int         roundabout_exit;   /* 1-based, 0 if not a roundabout */
    bool        lanes_known;
    int         lane_count;
    uint8_t     lanes_valid;       /* bit i: lane i (from the left) can be used */
} GuideInstruction;

typedef enum {
    GUIDE_EVENT_NONE = 0,
    GUIDE_EVENT_FAR,               /* 2 km or 1 km, fast roads only */
    GUIDE_EVENT_EARLY,             /* 700 m or 300 m */
    GUIDE_EVENT_SOON,              /* 100 m, "at the next intersection" */
    GUIDE_EVENT_ARRIVED,
    GUIDE_EVENT_REROUTED,
    GUIDE_EVENT_NEAR_DEST,         /* about 300 m from the destination */
    GUIDE_EVENT_START,             /* the route became active */
    GUIDE_EVENT_OFF_ROUTE,
    GUIDE_EVENT_GPS_LOST,
    GUIDE_EVENT_GPS_BACK,
    GUIDE_EVENT_BREAK              /* long-drive break reminder */
} GuideEvent;

typedef struct {
    int         last_step;
    int         last_band;
    bool        arrived;
    bool        near_dest;
    /* route-level state, reset when the route stops */
    bool        started;
    bool        off_said;
    uint64_t    route_start_ms;
    int         breaks_said;
    /* GPS state, kept across routes */
    bool        gps_seen;          /* had a fix and has not lost it */
    bool        gps_lost;          /* lost, and the loss was announced */
} GuideState;

/* Break reminder: the first after this long on one route, then every such span. */
#define GUIDE_BREAK_MS (2u * 60u * 60u * 1000u)

void       nav_guidance_reset(GuideState *gs);
void       nav_guidance_get(const Route *route, const NavState *nav, GuideInstruction *out);
/* Call once per fix. Returns an event once per threshold crossed. */
GuideEvent nav_guidance_tick(GuideState *gs, const GuideInstruction *now);
/* Call every frame. Route start, off-route, GPS lost or regained, and the break
 * reminder. At most one event per call; each is returned once per change. */
GuideEvent nav_guidance_status(GuideState *gs, bool route_active, bool off_route,
                               bool gps_fix, uint64_t now_ms);

#endif /* NAV_GUIDANCE_H */
