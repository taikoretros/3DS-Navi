#include "gps.h"
#include "gps_nmea.h"
#include "gps_server.h"
#include "gps_sim.h"
#include "logging.h"

#include <3ds.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#define GPS_SERVER_PORT 8443

static GpsSourceMode g_source_mode = GPS_SOURCE_HTTPS_SERVER;

static GpsSim g_sim;
static bool   g_sim_running = false;

/* LightLock protects the current fix and the arbiter: the NMEA and HTTPS threads
 * write them and the main thread reads them. */
static GpsFix  g_fix;
static GpsArbiter g_arbiter;
static bool    has_fix = false;
static u32     g_fix_seq = 0;
static LightLock g_fix_lock;
static bool g_fix_lock_init = false;

static void ensure_fix_lock(void) {
    if (!g_fix_lock_init) {
        LightLock_Init(&g_fix_lock);
        gps_arbiter_init(&g_arbiter);
        g_fix_lock_init = true;
    }
}

/* =========================================================================
 * Source-mode API
 * ========================================================================= */

void gps_set_source_mode(GpsSourceMode mode) {
    g_source_mode = mode;
}

GpsSourceMode gps_get_source_mode(void) {
    return g_source_mode;
}

static void store_fix_locked(const GpsFix *fix) {
    g_fix = *fix;
    g_fix.seq = ++g_fix_seq;
    g_fix.rx_ms = osGetTime();
    has_fix = true;
}

void gps_publish_fix(const GpsFix *fix) {
    ensure_fix_lock();
    LightLock_Lock(&g_fix_lock);
    store_fix_locked(fix);
    LightLock_Unlock(&g_fix_lock);
}

bool gps_offer_fix(GpsSourceId src, const GpsFix *fix) {
    ensure_fix_lock();
    LightLock_Lock(&g_fix_lock);
    bool used = gps_arbiter_offer(&g_arbiter, src, osGetTime());
    if (used) store_fix_locked(fix);
    LightLock_Unlock(&g_fix_lock);
    return used;
}

void gps_note_link(GpsSourceId src, bool up) {
    ensure_fix_lock();
    LightLock_Lock(&g_fix_lock);
    gps_arbiter_link(&g_arbiter, src, up);
    LightLock_Unlock(&g_fix_lock);
}

void gps_note_page(GpsPageEvent event) {
    ensure_fix_lock();
    LightLock_Lock(&g_fix_lock);
    gps_arbiter_page(&g_arbiter, event, osGetTime());
    LightLock_Unlock(&g_fix_lock);
}

void gps_clear_fix(void) {
    ensure_fix_lock();
    LightLock_Lock(&g_fix_lock);
    has_fix = false;
    gps_arbiter_init(&g_arbiter);
    LightLock_Unlock(&g_fix_lock);
}

void gps_get_status(GpsStatus *out) {
    bool started = gps_is_started();
    ensure_fix_lock();
    LightLock_Lock(&g_fix_lock);
    gps_arbiter_status(&g_arbiter, osGetTime(), started, out);
    LightLock_Unlock(&g_fix_lock);
}

void gps_allow_network_scan(bool allowed) { gps_nmea_allow_scan(allowed); }

const char *gps_get_nmea_host(void) { return gps_nmea_host(); }
int         gps_get_nmea_port(void) { return gps_nmea_port(); }

void gps_get_server_url(char *buf, size_t len) {
    gps_server_get_url(buf, len);
}

unsigned int gps_get_server_fix_count(void) {
    return gps_server_get_fix_count();
}

/* =========================================================================
 * Core GPS API  — dispatches on g_source_mode
 * ========================================================================= */

bool gps_init(void) {
    ensure_fix_lock();

    if (g_source_mode == GPS_SOURCE_HTTPS_SERVER) {
        return gps_server_start(GPS_SERVER_PORT);
    }

    if (g_source_mode == GPS_SOURCE_AUTO) {
        /* Either one is enough to be useful, so one failing is no reason to
         * give up on the other. */
        bool server_ok = gps_server_start(GPS_SERVER_PORT);
        bool nmea_ok = gps_nmea_start(true);
        return server_ok || nmea_ok;
    }

    if (g_source_mode == GPS_SOURCE_SIMULATED) {
        if (!g_sim_running) {
            GpsSimConfig cfg;
            gps_sim_default_config(&cfg);
            cfg.loop = true;
            gps_sim_init(&g_sim, &cfg, osGetTime());
            g_sim_running = true;
        }
        return true;
    }

    return gps_nmea_start(false);
}

void gps_cleanup(void) {
    gps_server_stop();

    g_sim_running = false;

    gps_nmea_stop();

    gps_clear_fix();
}

void gps_update(void) {
    if (g_source_mode == GPS_SOURCE_SIMULATED && g_sim_running) {
        GpsFix fix;
        if (gps_sim_poll(&g_sim, osGetTime(), &fix)) {
            (void)gps_offer_fix(GPS_SRC_SIM, &fix);
        }
    }
}

bool gps_has_fix(void) {
    ensure_fix_lock();
    LightLock_Lock(&g_fix_lock);
    bool result = has_fix;
    LightLock_Unlock(&g_fix_lock);
    return result;
}

bool gps_get_position(double *lat, double *lon) {
    ensure_fix_lock();
    LightLock_Lock(&g_fix_lock);
    bool result = has_fix;
    if (result) {
        if (lat) *lat = g_fix.lat;
        if (lon) *lon = g_fix.lon;
    }
    LightLock_Unlock(&g_fix_lock);
    return result;
}

bool gps_get_fix(GpsFix *fix) {
    if (!fix) return false;
    ensure_fix_lock();
    LightLock_Lock(&g_fix_lock);
    bool result = has_fix;
    if (result) *fix = g_fix;
    LightLock_Unlock(&g_fix_lock);
    return result;
}

bool gps_get_predicted_position(double *lat, double *lon) {
    GpsFix fix;
    double predicted_lat, predicted_lon;

    if (!gps_get_fix(&fix)) return false;
    (void)gps_fix_predict(&fix, osGetTime(), &predicted_lat, &predicted_lon);
    if (lat) *lat = predicted_lat;
    if (lon) *lon = predicted_lon;
    return true;
}

unsigned int gps_fix_age_ms(void) {
    GpsFix fix;
    if (!gps_get_fix(&fix)) return 0xFFFFFFFFu;
    return (unsigned int)(osGetTime() - fix.rx_ms);
}

bool gps_is_connected(void) {
    switch (g_source_mode) {
        case GPS_SOURCE_HTTPS_SERVER: return gps_server_is_running();
        case GPS_SOURCE_SIMULATED:    return g_sim_running;
        case GPS_SOURCE_AUTO:         return gps_server_is_running() || gps_nmea_link_up();
        default:                      return gps_nmea_link_up();
    }
}

bool gps_is_started(void) {
    switch (g_source_mode) {
        case GPS_SOURCE_HTTPS_SERVER: return gps_server_is_running();
        case GPS_SOURCE_SIMULATED:    return g_sim_running;
        case GPS_SOURCE_AUTO:         return gps_server_is_running() || gps_nmea_is_running();
        default:                      return gps_nmea_is_running();
    }
}
