#ifndef NAV_H
#define NAV_H

/*
 * nav.h  --  Active route: background route requests and automatic rerouting.
 *
 * Route downloads and parsing happen on a worker thread, so a recalculation
 * while driving doesn't freeze the map. route.c has the pure logic.
 */

#include <stdbool.h>
#include "gps_parse.h"
#include "route.h"

typedef enum {
    NAV_REQUEST_IDLE = 0,
    NAV_REQUEST_BUSY,
    NAV_REQUEST_READY,    /* a new route is active                */
    NAV_REQUEST_FAILED
} NavRequestState;

void nav_module_init(void);
void nav_module_cleanup(void);

/* Starts fetching a route from one place to another. Returns false if a request
 * is already running or memory is short. */
bool nav_request_route(double from_lat, double from_lon,
                       double to_lat, double to_lon, const char *destination);

/* Call on the main thread. Reports once when a request finishes, and swaps the
 * new route in at that moment. */
NavRequestState nav_poll_request(void);

/* Call for each new GPS fix. Updates progress and asks for a new route when the
 * position has left the current one. Returns true if a reroute was started. */
bool nav_on_fix(const GpsFix *fix);

void nav_stop(void);

/* Current route and progress, valid while nav_is_active() is true. */
bool            nav_is_active(void);
const Route    *nav_route(void);
const NavState *nav_state(void);
const char     *nav_destination(void);

#endif /* NAV_H */
