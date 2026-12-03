#ifndef GPS_SOURCE_H
#define GPS_SOURCE_H

/*
 * gps_source.h  --  Choosing between GPS sources (no libctru dependency).
 *
 * In automatic mode several sources can run at once: the phone page, a phone
 * app the 3DS connects to, and a phone app that connects to the 3DS. Whichever
 * delivers first is used, a better one takes over when it proves itself, and a
 * source that goes quiet hands over to whatever is still running.
 *
 * Everything here takes the time as an argument, so it can be tested on a PC
 * without waiting. See tests/host/test_gps_source.c.
 */

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    GPS_SRC_NONE = -1,
    GPS_SRC_BROWSER = 0,  /* HTTPS page in the phone browser         */
    GPS_SRC_NMEA_OUT,     /* NMEA stream the 3DS connected out to    */
    GPS_SRC_NMEA_IN,      /* NMEA stream that connected in to the 3DS */
    GPS_SRC_SIM,          /* built-in simulated drive                */
    GPS_SRC_COUNT
} GpsSourceId;

/* A current source with no fix for this long is treated as gone. Twice the
 * gap between 1 Hz fixes plus some jitter, so a single late fix is no reason to
 * switch. */
#define GPS_SOURCE_QUIET_MS 3000

/* Fixes in a row a better source must deliver before it takes over, so a single
 * stray fix can't flip the source back and forth. */
#define GPS_SOURCE_STEAL_FIXES 2

/* The status stops saying "live" after this long without a fix. */
#define GPS_STATUS_STALE_MS 6000

/* A fix can already be on the wire when the page says it's hidden. Fixes this
 * soon after the notice are from before it, so they don't count as the page
 * being back. */
#define GPS_PAGE_HIDDEN_GRACE_MS 2000

typedef enum {
    GPS_PAGE_OPENED,   /* the phone loaded the page       */
    GPS_PAGE_HIDDEN,   /* page closed, hidden or locked   */
    GPS_PAGE_VISIBLE   /* page came back                  */
} GpsPageEvent;

typedef enum {
    GPS_STATUS_OFF,           /* nothing started                          */
    GPS_STATUS_WAITING,       /* running, nothing heard from a phone      */
    GPS_STATUS_PAGE_WAITING,  /* page is open but has sent no fix         */
    GPS_STATUS_APP_NO_FIX,    /* phone app linked, no recent fix from it  */
    GPS_STATUS_LIVE_APP,      /* fixes arriving from a phone app          */
    GPS_STATUS_LIVE_BROWSER,  /* fixes arriving from the phone page       */
    GPS_STATUS_LIVE_SIM,      /* simulated drive running                  */
    GPS_STATUS_PAGE_CLOSED,   /* page told us it was hidden               */
    GPS_STATUS_PAGE_QUIET,    /* page stopped sending without saying why  */
    GPS_STATUS_APP_LOST       /* phone app was sending and has stopped    */
} GpsStatusCode;

#define GPS_STATUS_NO_FIX_AGE 0xFFFFFFFFu

typedef struct {
    GpsStatusCode code;
    GpsSourceId   live;         /* source supplying fixes now, or GPS_SRC_NONE */
    uint32_t      fix_age_ms;   /* GPS_STATUS_NO_FIX_AGE if there's no fix     */
    bool          app_linked;   /* a phone app has a connection open           */
    bool          page_hidden;  /* the page said it's hidden, whatever is live */
    const char   *text;         /* plain sentence for the UI, never NULL       */
} GpsStatus;

typedef struct {
    GpsSourceId current;
    GpsSourceId last_live;              /* survives the source going away */
    uint64_t    last_fix_ms;            /* last fix accepted from anything */
    uint64_t    last_rx_ms[GPS_SRC_COUNT];
    bool        seen[GPS_SRC_COUNT];
    uint8_t     streak[GPS_SRC_COUNT];
    bool        linked[GPS_SRC_COUNT];
    bool        page_seen;
    bool        page_hidden;
    uint64_t    page_hidden_ms;
} GpsArbiter;

void gps_arbiter_init(GpsArbiter *a);

/* A fix arrived from src. Returns true if it should be used. */
bool gps_arbiter_offer(GpsArbiter *a, GpsSourceId src, uint64_t now_ms);

/* A connection opened or closed. A closed connection is known to be gone, so
 * there's no need to wait for it to go quiet before falling back. */
void gps_arbiter_link(GpsArbiter *a, GpsSourceId src, bool up);

void gps_arbiter_page(GpsArbiter *a, GpsPageEvent event, uint64_t now_ms);

void gps_arbiter_status(const GpsArbiter *a, uint64_t now_ms, bool started, GpsStatus *out);

/* Plain text for a status code. */
const char *gps_status_text(GpsStatusCode code);

/* Short name for a source, for logs and a detail line. */
const char *gps_source_name(GpsSourceId src);

/* -------------------------------------------------------------------------
 * gps.cfg
 *
 * Every line is optional:
 *   192.168.1.20:11123     connect here instead of the default gateway
 *   :11124                 keep the gateway but use this port
 *   listen:11123           port phone apps connect in to
 *   scan:off               don't look for a phone on the local network
 *   # comment
 * ------------------------------------------------------------------------- */

typedef struct {
    char host[64];     /* empty means use the default gateway */
    int  port;
    int  listen_port;
    bool scan;
} GpsConfig;

void gps_config_defaults(GpsConfig *cfg, int default_port);
void gps_config_parse_line(GpsConfig *cfg, const char *line);

/* -------------------------------------------------------------------------
 * Local network scan
 *
 * On home Wi-Fi the gateway is the router, not the phone, and asking the owner
 * to type an address on a 3DS isn't acceptable. Addresses are in host byte
 * order. They're visited outward from the 3DS because home routers hand out
 * addresses in sequence, so the phone is usually close by.
 * ------------------------------------------------------------------------- */

typedef struct {
    uint32_t base;
    uint32_t self_offset;
    uint32_t gateway_offset;   /* 0 if the gateway isn't on this subnet */
    uint32_t hosts;            /* highest usable offset */
    uint32_t step;
} GpsScanPlan;

/* Networks bigger than a /24 are only scanned within the 3DS's own /24. Returns
 * false if there's nothing to scan. */
bool gps_scan_plan(GpsScanPlan *plan, uint32_t self, uint32_t netmask, uint32_t gateway);

/* Gets the next address. Returns false when the sweep is finished. */
bool gps_scan_next(GpsScanPlan *plan, uint32_t *ip);

#endif /* GPS_SOURCE_H */
