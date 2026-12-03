/*
 * gps_source.c  --  Choosing between GPS sources.
 *
 * Contains no libctru calls so it can run in the PC test suite.
 */

#include "gps_source.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define GPS_SCAN_MAX_HOSTS 254u

/* A phone app beats the page: it has no TLS on every fix and it carries on with
 * the screen off, which is the whole reason to run it. */
static int source_rank(GpsSourceId src) {
    switch (src) {
        case GPS_SRC_NMEA_OUT:
        case GPS_SRC_NMEA_IN:
        case GPS_SRC_SIM:
            return 2;
        case GPS_SRC_BROWSER:
            return 1;
        default:
            return 0;
    }
}

static bool source_valid(GpsSourceId src) {
    return src > GPS_SRC_NONE && src < GPS_SRC_COUNT;
}

void gps_arbiter_init(GpsArbiter *a) {
    memset(a, 0, sizeof(*a));
    a->current = GPS_SRC_NONE;
    a->last_live = GPS_SRC_NONE;
}

static bool arbiter_take(GpsArbiter *a, GpsSourceId src, uint64_t now_ms) {
    a->current = src;
    a->last_live = src;
    a->last_fix_ms = now_ms;
    return true;
}

bool gps_arbiter_offer(GpsArbiter *a, GpsSourceId src, uint64_t now_ms) {
    if (!source_valid(src)) return false;

    bool continuing = a->seen[src] && now_ms - a->last_rx_ms[src] <= GPS_SOURCE_QUIET_MS;
    if (!continuing) {
        a->streak[src] = 1;
    } else if (a->streak[src] < 255) {
        a->streak[src]++;
    }
    a->seen[src] = true;
    a->last_rx_ms[src] = now_ms;

    if (src == GPS_SRC_BROWSER) {
        a->page_seen = true;
        if (a->page_hidden) {
            if (now_ms - a->page_hidden_ms < GPS_PAGE_HIDDEN_GRACE_MS) return false;
            a->page_hidden = false;
        }
    }

    if (a->current == GPS_SRC_NONE || a->current == src) return arbiter_take(a, src, now_ms);

    if (now_ms - a->last_rx_ms[a->current] > GPS_SOURCE_QUIET_MS) return arbiter_take(a, src, now_ms);

    if (source_rank(src) > source_rank(a->current) && a->streak[src] >= GPS_SOURCE_STEAL_FIXES) {
        return arbiter_take(a, src, now_ms);
    }
    return false;
}

void gps_arbiter_link(GpsArbiter *a, GpsSourceId src, bool up) {
    if (!source_valid(src)) return;
    a->linked[src] = up;
    if (!up) {
        a->streak[src] = 0;
        if (a->current == src) a->current = GPS_SRC_NONE;
    }
}

void gps_arbiter_page(GpsArbiter *a, GpsPageEvent event, uint64_t now_ms) {
    a->page_seen = true;
    switch (event) {
        case GPS_PAGE_OPENED:
        case GPS_PAGE_VISIBLE:
            a->page_hidden = false;
            break;
        case GPS_PAGE_HIDDEN:
            a->page_hidden = true;
            a->page_hidden_ms = now_ms;
            a->streak[GPS_SRC_BROWSER] = 0;
            if (a->current == GPS_SRC_BROWSER) a->current = GPS_SRC_NONE;
            break;
    }
}

const char *gps_status_text(GpsStatusCode code) {
    switch (code) {
        case GPS_STATUS_OFF:          return "GPS off";
        case GPS_STATUS_WAITING:      return "Waiting for phone";
        case GPS_STATUS_PAGE_WAITING: return "Phone page open: allow location";
        case GPS_STATUS_APP_NO_FIX:   return "Phone app linked: no GPS fix yet";
        case GPS_STATUS_LIVE_APP:     return "GPS live from phone app";
        case GPS_STATUS_LIVE_BROWSER: return "GPS live from phone page";
        case GPS_STATUS_LIVE_SIM:     return "Simulated GPS";
        case GPS_STATUS_PAGE_CLOSED:  return "Phone page closed: reopen it";
        case GPS_STATUS_PAGE_QUIET:   return "Phone page stopped: is it open?";
        case GPS_STATUS_APP_LOST:     return "Phone app stopped: check it's on";
    }
    return "GPS off";
}

const char *gps_source_name(GpsSourceId src) {
    switch (src) {
        case GPS_SRC_BROWSER:  return "phone page";
        case GPS_SRC_NMEA_OUT: return "phone app";
        case GPS_SRC_NMEA_IN:  return "phone app (push)";
        case GPS_SRC_SIM:      return "simulation";
        default:               return "none";
    }
}

static GpsStatusCode status_when_gone(const GpsArbiter *a) {
    if (a->page_hidden) return GPS_STATUS_PAGE_CLOSED;

    switch (a->last_live) {
        case GPS_SRC_BROWSER:  return GPS_STATUS_PAGE_QUIET;
        case GPS_SRC_NMEA_OUT:
        case GPS_SRC_NMEA_IN:  return GPS_STATUS_APP_LOST;
        default:               break;
    }
    return a->page_seen ? GPS_STATUS_PAGE_WAITING : GPS_STATUS_WAITING;
}

void gps_arbiter_status(const GpsArbiter *a, uint64_t now_ms, bool started, GpsStatus *out) {
    memset(out, 0, sizeof(*out));
    out->live = GPS_SRC_NONE;
    out->fix_age_ms = GPS_STATUS_NO_FIX_AGE;
    out->page_hidden = a->page_hidden;
    out->app_linked = a->linked[GPS_SRC_NMEA_OUT] || a->linked[GPS_SRC_NMEA_IN];

    if (a->last_live != GPS_SRC_NONE) {
        uint64_t age = now_ms - a->last_fix_ms;
        out->fix_age_ms = age >= GPS_STATUS_NO_FIX_AGE ? GPS_STATUS_NO_FIX_AGE - 1 : (uint32_t)age;
    }

    if (!started) {
        out->code = GPS_STATUS_OFF;
    } else if (a->current != GPS_SRC_NONE && out->fix_age_ms <= GPS_STATUS_STALE_MS) {
        out->live = a->current;
        out->code = a->current == GPS_SRC_BROWSER ? GPS_STATUS_LIVE_BROWSER
                  : a->current == GPS_SRC_SIM     ? GPS_STATUS_LIVE_SIM
                                                  : GPS_STATUS_LIVE_APP;
    } else if (out->app_linked) {
        out->code = GPS_STATUS_APP_NO_FIX;
    } else {
        out->code = status_when_gone(a);
    }
    out->text = gps_status_text(out->code);
}

/* -------------------------------------------------------------------------
 * gps.cfg
 * ------------------------------------------------------------------------- */

void gps_config_defaults(GpsConfig *cfg, int default_port) {
    memset(cfg, 0, sizeof(*cfg));
    cfg->port = default_port;
    cfg->listen_port = default_port;
    cfg->scan = true;
}

static bool parse_port(const char *text, int *out) {
    int port = atoi(text);
    if (port <= 0 || port >= 65536) return false;
    *out = port;
    return true;
}

void gps_config_parse_line(GpsConfig *cfg, const char *line) {
    char buf[96];
    snprintf(buf, sizeof(buf), "%s", line);
    buf[strcspn(buf, " \t\r\n")] = '\0';

    if (buf[0] == '\0' || buf[0] == '#') return;

    if (strncmp(buf, "listen:", 7) == 0) {
        (void)parse_port(buf + 7, &cfg->listen_port);
        return;
    }
    if (strncmp(buf, "scan:", 5) == 0) {
        cfg->scan = strcmp(buf + 5, "off") != 0;
        return;
    }

    char *colon = strchr(buf, ':');
    if (colon) {
        *colon = '\0';
        (void)parse_port(colon + 1, &cfg->port);
    }
    if (buf[0]) snprintf(cfg->host, sizeof(cfg->host), "%.63s", buf);
}

/* -------------------------------------------------------------------------
 * Local network scan
 * ------------------------------------------------------------------------- */

bool gps_scan_plan(GpsScanPlan *plan, uint32_t self, uint32_t netmask, uint32_t gateway) {
    memset(plan, 0, sizeof(*plan));

    uint32_t mask = netmask;
    if ((~mask) > GPS_SCAN_MAX_HOSTS + 1u) mask = 0xFFFFFF00u;

    uint32_t size = ~mask;
    if (size < 2u) return false;

    plan->base = self & mask;
    plan->self_offset = self - plan->base;
    plan->hosts = size - 1u;
    if (plan->self_offset == 0u || plan->self_offset > plan->hosts) return false;
    if ((gateway & mask) == plan->base) plan->gateway_offset = gateway - plan->base;
    return true;
}

bool gps_scan_next(GpsScanPlan *plan, uint32_t *ip) {
    /* Each host is at most hosts away on either side, so this is every step that
     * can land on one. */
    while (plan->step < plan->hosts * 2u) {
        uint32_t distance = plan->step / 2u + 1u;
        bool below = (plan->step & 1u) != 0u;
        plan->step++;

        uint32_t offset;
        if (below) {
            if (distance >= plan->self_offset) continue;
            offset = plan->self_offset - distance;
        } else {
            offset = plan->self_offset + distance;
            if (offset > plan->hosts) continue;
        }
        if (offset == plan->gateway_offset) continue;

        *ip = plan->base + offset;
        return true;
    }
    return false;
}
