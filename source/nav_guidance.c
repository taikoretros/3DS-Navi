/*
 * nav_guidance.c  --  What the driver should do next, from the active route.
 *
 * Pure logic with no 3DS dependencies. The Japanese screens, the map banner and
 * the voice service all read the same GuideInstruction, so they can't disagree.
 *
 * Nothing here invents data: lanes come only from OSRM intersection lane data,
 * and road names only from the route's own strings.
 */

#include "nav_guidance.h"

#include <string.h>

/* Distances at which the driver is told, matching route_prompt_update. */
#define GUIDE_100M        100.0f
#define GUIDE_300M        300.0f
#define GUIDE_500M        500.0f
#define GUIDE_NEAR_DEST_M 300.0f   /* "nearby" before the destination */
#define GUIDE_1KM        1000.0f
#define GUIDE_2KM        2000.0f

/* Enlarged junction view range. Matches navi_junction_range_m in navi_retro.c. */
#define GUIDE_JUNCTION_RANGE_M         300.0f
#define GUIDE_JUNCTION_RANGE_HIGHWAY_M 600.0f

/* Bands, nearest last. 0 means further out than anything announced. */
enum {
    BAND_NONE = 0,
    BAND_2KM,      /* fast roads only */
    BAND_1KM,      /* fast roads only */
    BAND_500M,
    BAND_300M,
    BAND_100M
};

static bool is_left(RouteTurn t) {
    return t == ROUTE_TURN_LEFT || t == ROUTE_TURN_SLIGHT_LEFT || t == ROUTE_TURN_SHARP_LEFT;
}

static bool is_right(RouteTurn t) {
    return t == ROUTE_TURN_RIGHT || t == ROUTE_TURN_SLIGHT_RIGHT || t == ROUTE_TURN_SHARP_RIGHT;
}

static GuideTurn plain_turn(RouteTurn t) {
    switch (t) {
        case ROUTE_TURN_SLIGHT_RIGHT: return GUIDE_TURN_SLIGHT_RIGHT;
        case ROUTE_TURN_RIGHT:        return GUIDE_TURN_RIGHT;
        case ROUTE_TURN_SHARP_RIGHT:  return GUIDE_TURN_SHARP_RIGHT;
        case ROUTE_TURN_UTURN:        return GUIDE_TURN_UTURN;
        case ROUTE_TURN_SHARP_LEFT:   return GUIDE_TURN_SHARP_LEFT;
        case ROUTE_TURN_LEFT:         return GUIDE_TURN_LEFT;
        case ROUTE_TURN_SLIGHT_LEFT:  return GUIDE_TURN_SLIGHT_LEFT;
        case ROUTE_TURN_ARRIVE:       return GUIDE_TURN_ARRIVE;
        default:                      return GUIDE_TURN_STRAIGHT;
    }
}

/* Whether the step is a motorway exit: a ramp that leaves a fast road, or names
 * an exit number. */
static bool step_is_highway_exit(const Route *route, int step) {
    const RouteStep *s = &route->steps[step];
    if (!(s->flags & ROUTE_STEP_RAMP)) return false;
    if (route_string(route, s->exit_string)[0]) return true;
    return step > 0 && (route->steps[step - 1].flags & ROUTE_STEP_HIGHWAY) != 0;
}

static GuideTurn map_turn(const Route *route, int step) {
    const RouteStep *s = &route->steps[step];

    if (s->turn == ROUTE_TURN_ARRIVE) return GUIDE_TURN_ARRIVE;
    if (s->flags & ROUTE_STEP_ROUNDABOUT) return GUIDE_TURN_ROUNDABOUT;
    if (strncmp(s->text, "Merge", 5) == 0) return GUIDE_TURN_MERGE;

    if (s->flags & ROUTE_STEP_FORK) {
        if (is_left(s->turn)) return GUIDE_TURN_FORK_LEFT;
        if (is_right(s->turn)) return GUIDE_TURN_FORK_RIGHT;
        return GUIDE_TURN_STRAIGHT;
    }

    if ((s->flags & ROUTE_STEP_RAMP) && step_is_highway_exit(route, step)) {
        if (is_left(s->turn)) return GUIDE_TURN_EXIT_LEFT;
        if (is_right(s->turn)) return GUIDE_TURN_EXIT_RIGHT;
    }

    return plain_turn(s->turn);
}

static const char *road_after(const Route *route, int step) {
    const RouteStep *s = &route->steps[step];
    const char *name = route_step_name(s);
    if (name[0]) return name;
    name = route_string(route, s->dest_string);
    if (name[0]) return name;
    return route_string(route, s->ref_string);
}

static float junction_range(const Route *route, const NavState *nav) {
    return route_on_highway(route, nav) ? GUIDE_JUNCTION_RANGE_HIGHWAY_M : GUIDE_JUNCTION_RANGE_M;
}

/* Route-level state only. The GPS flags survive a route ending. */
static void route_reset(GuideState *gs) {
    gs->last_step = -1;
    gs->last_band = BAND_NONE;
    gs->arrived = false;
    gs->near_dest = false;
    gs->started = false;
    gs->off_said = false;
    gs->route_start_ms = 0;
    gs->breaks_said = 0;
}

void nav_guidance_reset(GuideState *gs) {
    route_reset(gs);
    gs->gps_seen = false;
    gs->gps_lost = false;
}

void nav_guidance_get(const Route *route, const NavState *nav, GuideInstruction *out) {
    memset(out, 0, sizeof(*out));
    out->phase = GUIDE_PHASE_NONE;
    out->turn = GUIDE_TURN_STRAIGHT;
    out->step = -1;
    out->road_name = "";
    out->exit_ref = "";

    if (!route || !nav || !nav->active || route->step_count == 0) return;

    out->remaining_m = nav->remaining_m;
    out->remaining_s = nav->remaining_s;
    out->on_highway = route_on_highway(route, nav);

    if (nav->arrived) {
        out->phase = GUIDE_PHASE_ARRIVED;
        out->turn = GUIDE_TURN_ARRIVE;
        out->distance_m = 0.0f;
        return;
    }

    int step = route_next_manoeuvre(route, nav->next_step);
    if (step < 0) {
        /* Only the destination is left, and it isn't a flagged manoeuvre. */
        out->phase = GUIDE_PHASE_APPROACH;
        out->turn = GUIDE_TURN_ARRIVE;
        out->distance_m = nav->remaining_m > 0.0f ? nav->remaining_m : 0.0f;
        return;
    }

    const RouteStep *s = &route->steps[step];
    float d = route->along_m[s->first_point] - nav->progress_m;
    out->distance_m = (d > 0.0f) ? d : 0.0f;
    out->step = step;
    out->turn = map_turn(route, step);
    out->road_name = road_after(route, step);
    out->exit_ref = route_string(route, s->exit_string);
    out->highway_exit = (s->flags & ROUTE_STEP_RAMP) && step_is_highway_exit(route, step);
    out->roundabout_exit = (s->flags & ROUTE_STEP_ROUNDABOUT) ? s->roundabout_exit : 0;

    /* Lanes only when the response carried them for this manoeuvre. */
    if (s->junction.lane_count > 0) {
        out->lanes_known = true;
        out->lane_count = s->junction.lane_count;
        if (out->lane_count > GUIDE_MAX_LANES) out->lane_count = GUIDE_MAX_LANES;
        for (int i = 0; i < out->lane_count; i++) {
            if (s->junction.lanes[i] & ROUTE_LANE_RECOMMENDED) out->lanes_valid |= (uint8_t)(1u << i);
        }
    }

    out->phase = (out->distance_m <= junction_range(route, nav)) ? GUIDE_PHASE_APPROACH
                                                                  : GUIDE_PHASE_CRUISE;
}

static int band_for(float distance_m, bool fast_road) {
    if (distance_m <= GUIDE_100M) return BAND_100M;
    if (distance_m <= GUIDE_300M) return BAND_300M;
    if (distance_m <= GUIDE_500M) return BAND_500M;
    if (fast_road && distance_m <= GUIDE_1KM) return BAND_1KM;
    if (fast_road && distance_m <= GUIDE_2KM) return BAND_2KM;
    return BAND_NONE;
}

GuideEvent nav_guidance_tick(GuideState *gs, const GuideInstruction *now) {
    if (!gs || !now || now->phase == GUIDE_PHASE_NONE) return GUIDE_EVENT_NONE;

    if (now->phase == GUIDE_PHASE_ARRIVED) {
        if (gs->arrived) return GUIDE_EVENT_NONE;
        gs->arrived = true;
        return GUIDE_EVENT_ARRIVED;
    }

    /* A new route numbers its steps from the car again, so the index falls. */
    if (gs->last_step >= 0 && now->step >= 0 && now->step < gs->last_step) {
        gs->last_step = now->step;
        gs->last_band = BAND_NONE;
        gs->arrived = false;
        gs->near_dest = false;
        return GUIDE_EVENT_REROUTED;
    }

    if (now->step != gs->last_step) {
        gs->last_step = now->step;
        gs->last_band = BAND_NONE;
    }

    /* The final arrival has its own event, not a turn prompt. Before it, once. */
    if (now->turn == GUIDE_TURN_ARRIVE) {
        if (!gs->near_dest && now->distance_m <= GUIDE_NEAR_DEST_M) {
            gs->near_dest = true;
            return GUIDE_EVENT_NEAR_DEST;
        }
        return GUIDE_EVENT_NONE;
    }

    int band = band_for(now->distance_m, now->on_highway);
    if (band <= gs->last_band) return GUIDE_EVENT_NONE;
    gs->last_band = band;

    switch (band) {
        case BAND_2KM:
        case BAND_1KM:  return GUIDE_EVENT_FAR;
        case BAND_500M:
        case BAND_300M: return GUIDE_EVENT_EARLY;
        case BAND_100M: return GUIDE_EVENT_SOON;
        default:        return GUIDE_EVENT_NONE;
    }
}

GuideEvent nav_guidance_status(GuideState *gs, bool route_active, bool off_route,
                               bool gps_fix, uint64_t now_ms) {
    if (!gs) return GUIDE_EVENT_NONE;

    /* GPS: announced when it is lost and when it comes back, not on the first fix. */
    if (gps_fix) {
        if (gs->gps_lost) {
            gs->gps_lost = false;
            gs->gps_seen = true;
            return GUIDE_EVENT_GPS_BACK;
        }
        gs->gps_seen = true;
    } else if (gs->gps_seen) {
        gs->gps_seen = false;
        gs->gps_lost = true;
        return GUIDE_EVENT_GPS_LOST;
    }

    if (!route_active) {
        route_reset(gs);
        return GUIDE_EVENT_NONE;
    }

    if (!gs->started) {
        gs->started = true;
        gs->route_start_ms = now_ms;
        return GUIDE_EVENT_START;
    }

    if (off_route) {
        if (!gs->off_said) {
            gs->off_said = true;
            return GUIDE_EVENT_OFF_ROUTE;
        }
    } else {
        gs->off_said = false;
    }

    if (now_ms - gs->route_start_ms >= (uint64_t)(gs->breaks_said + 1) * GUIDE_BREAK_MS) {
        gs->breaks_said++;
        return GUIDE_EVENT_BREAK;
    }
    return GUIDE_EVENT_NONE;
}
