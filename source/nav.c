/*
 * nav.c  --  Active route management.
 *
 * mbedTLS here is TLS 1.2 only, and router.project-osrm.org and the FOSSGIS
 * routing servers refuse TLS 1.2, so the default endpoint is plain HTTP. Put a
 * different base URL (your own OSRM, say) in ROUTE_CONFIG_FILE to change it.
 */

#include "nav.h"
#include "network.h"
#include "logging.h"

#include <3ds.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Plain HTTP: the OSRM demo server (and the FOSSGIS one) only accept TLS 1.3,
 * which mbedTLS 2.28 on the 3DS and PSP can't do (checked 2026-12-06). So the
 * start and end of a route travel unencrypted. route.cfg can name another server. */
#define ROUTE_DEFAULT_BASE "http://router.project-osrm.org"
#define ROUTE_CONFIG_FILE  "sdmc:/3ds_google_maps/route.cfg"

#define NAV_STACK_SIZE (128 * 1024)
#define NAV_THREAD_PRIO 0x38

/* Rerouting uses a shared public server, and a car that keeps leaving the road
 * shouldn't hammer it. */
#define REROUTE_MIN_INTERVAL_MS 15000

static char g_route_base[128] = ROUTE_DEFAULT_BASE;

static Route   *g_active = NULL;
static Route   *g_pending = NULL;
static NavState g_nav;
static char     g_destination[96] = {0};
static double   g_dest_lat = 0.0;
static double   g_dest_lon = 0.0;
static u64      g_last_request_ms = 0;

static Thread g_thread = NULL;
static volatile bool g_thread_done = false;
static volatile bool g_thread_ok = false;
static char g_url[256];

static void load_route_config(void) {
    FILE *cfg = fopen(ROUTE_CONFIG_FILE, "r");
    if (!cfg) return;

    char line[128] = {0};
    if (fgets(line, sizeof(line), cfg)) {
        line[strcspn(line, " \t\r\n")] = '\0';
        size_t len = strlen(line);
        while (len > 0 && line[len - 1] == '/') line[--len] = '\0';
        if (len > 0) snprintf(g_route_base, sizeof(g_route_base), "%s", line);
    }
    fclose(cfg);
}

void nav_module_init(void) {
    load_route_config();
    log_write("[NAV] routing via %s\n", g_route_base);
}

static void join_request_thread(void) {
    if (!g_thread) return;
    threadJoin(g_thread, U64_MAX);
    threadFree(g_thread);
    g_thread = NULL;
}

void nav_module_cleanup(void) {
    // FIX: exit does not wait for a route request still in flight (up to 15 s, with APT
    // not serviced). That thread still writes g_pending, so g_pending is not freed here;
    // the process exit reclaims it.
    if (g_thread && !g_thread_done) {
        threadDetach(g_thread);
        g_thread = NULL;
        free(g_active);
        g_active = NULL;
        g_nav.active = false;
        return;
    }
    join_request_thread();
    free(g_active);
    free(g_pending);
    g_active = NULL;
    g_pending = NULL;
    g_nav.active = false;
}

static void request_thread(void *arg) {
    (void)arg;

    u8 *buf = NULL;
    u32 size = 0;
    bool ok = false;

    if (download_url(g_url, &buf, &size) && buf && size > 0) {
        /* The proxy answers in its own format. */
        ok = network_get_proxy_enabled() ? route_parse_poly(g_pending, (const char *)buf, size)
                                         : route_parse_osrm(g_pending, (const char *)buf, size);
    }
    free(buf);

    g_thread_ok = ok;
    g_thread_done = true;
}

bool nav_request_route(double from_lat, double from_lon,
                       double to_lat, double to_lon, const char *destination) {
    if (g_thread) return false;

    if (!g_pending) {
        g_pending = (Route *)malloc(sizeof(Route));
        if (!g_pending) return false;
    }

    if (network_get_proxy_enabled()) {
        snprintf(g_url, sizeof(g_url), "%s/route?from=%.6f,%.6f&to=%.6f,%.6f",
                 network_get_proxy_base_url(), from_lat, from_lon, to_lat, to_lon);
    } else if (!route_build_url(g_url, sizeof(g_url), g_route_base,
                                from_lat, from_lon, to_lat, to_lon)) {
        return false;
    }

    g_dest_lat = to_lat;
    g_dest_lon = to_lon;
    if (destination) snprintf(g_destination, sizeof(g_destination), "%s", destination);
    g_last_request_ms = osGetTime();

    g_thread_done = false;
    g_thread_ok = false;
    g_thread = threadCreate(request_thread, NULL, NAV_STACK_SIZE, NAV_THREAD_PRIO, -2, false);
    return g_thread != NULL;
}

NavRequestState nav_poll_request(void) {
    if (!g_thread) return NAV_REQUEST_IDLE;
    if (!g_thread_done) return NAV_REQUEST_BUSY;

    join_request_thread();
    if (!g_thread_ok) {
        log_write("[NAV] route request failed\n");
        return NAV_REQUEST_FAILED;
    }

    Route *swap = g_active;
    g_active = g_pending;
    g_pending = swap;
    nav_start(&g_nav);
    /* Show the whole trip until the next fix places us on the route. */
    g_nav.remaining_m = g_active->total_m;
    g_nav.remaining_s = g_active->total_s;
    log_write("[NAV] route: %d points, %d steps, %.0f m\n",
              g_active->point_count, g_active->step_count, (double)g_active->total_m);
    return NAV_REQUEST_READY;
}

bool nav_on_fix(const GpsFix *fix) {
    if (!nav_is_active() || !fix) return false;

    nav_update(&g_nav, g_active, fix);

    if (g_nav.off_route && !g_nav.arrived && is_connected() &&
        osGetTime() - g_last_request_ms >= REROUTE_MIN_INTERVAL_MS) {
        log_write("[NAV] off route by %.0f m, rerouting\n", (double)g_nav.cross_track_m);
        return nav_request_route(fix->lat, fix->lon, g_dest_lat, g_dest_lon, NULL);
    }
    return false;
}

void nav_stop(void) {
    g_nav.active = false;
}

bool nav_is_active(void) {
    return g_nav.active && g_active != NULL;
}

const Route *nav_route(void) { return g_active; }
const NavState *nav_state(void) { return &g_nav; }
const char *nav_destination(void) { return g_destination; }
