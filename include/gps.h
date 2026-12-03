#ifndef GPS_H
#define GPS_H

#include <stdbool.h>
#include <stddef.h>
#include "gps_parse.h"
#include "gps_source.h"

/*
 * GPS source mode.
 *
 * GPS_SOURCE_NMEA_CLIENT  —  outbound TCP connection to a remote NMEA server
 *                            (GPS2IP on iOS, gpsdRelay on Android, an ESP32
 *                            bridge, etc.)
 * GPS_SOURCE_HTTPS_SERVER —  3DS acts as an HTTPS server; a phone browser
 *                            visits https://<3DS-IP>:8443 and streams GPS
 *                            fixes back via POST /location.
 * GPS_SOURCE_SIMULATED    —  built-in simulated drive, for trying the
 *                            speedometer and tracking without a phone.
 * GPS_SOURCE_AUTO         —  everything at once: the HTTPS server, the outbound
 *                            client, a listener phone apps can connect in to,
 *                            and a scan of the local network. The best source
 *                            delivering fixes is used. See gps_get_status().
 */
typedef enum {
    GPS_SOURCE_NMEA_CLIENT  = 0,
    GPS_SOURCE_HTTPS_SERVER = 1,
    GPS_SOURCE_SIMULATED    = 2,
    GPS_SOURCE_AUTO         = 3
} GpsSourceMode;

/* Switch the source mode.  Only effective before calling gps_init(). */
void          gps_set_source_mode(GpsSourceMode mode);
GpsSourceMode gps_get_source_mode(void);

/* Start the selected GPS source. In NMEA client mode this returns at once and a
 * background thread keeps trying to connect, so it never stalls the UI. */
bool gps_init(void);

/* Disconnect/stop and free all resources. */
void gps_cleanup(void);

/* Call once per frame. Drives the simulated source; the others are threaded. */
void gps_update(void);

/* Whether a fix has been received since the source started. */
bool gps_has_fix(void);

/* Retrieve last fix in decimal degrees (returns false if no fix). */
bool gps_get_position(double *lat, double *lon);

/* Retrieve the last fix with everything the source reported. */
bool gps_get_fix(GpsFix *fix);

/*
 * Where the fix is expected to be by now, carried forward along its speed and
 * heading for at most GPS_PREDICT_MAX_MS. For the map marker and camera, so they
 * glide between fixes. Speed, trips and routing should keep using real fixes.
 * Returns false if there's no fix.
 */
bool gps_get_predicted_position(double *lat, double *lon);

/* Milliseconds since the last fix arrived, or a very large number if none. */
unsigned int gps_fix_age_ms(void);

/*
 * Whether the GPS source is "active":
 *   NMEA_CLIENT  mode → TCP socket connected
 *   HTTPS_SERVER mode → server thread running
 *   SIMULATED    mode → simulation running
 *   AUTO         mode → server thread running or a TCP socket connected
 */
bool gps_is_connected(void);

/* True once gps_init() has started a source, even before it has connected. */
bool gps_is_started(void);

/*
 * What the user should be told: which source is live, how old the fix is, and a
 * plain sentence for the screen. Cheap enough to call every frame.
 */
void gps_get_status(GpsStatus *out);

/* Whether AUTO mode may scan the local network for a phone app. */
void gps_allow_network_scan(bool allowed);

/*
 * A source has a fix. It's used if the arbiter picks this source, and the return
 * value says whether it was. Fills in seq and rx_ms. Thread-safe.
 */
bool gps_offer_fix(GpsSourceId src, const GpsFix *fix);

/* Publish a fix without asking the arbiter. Thread-safe. */
void gps_publish_fix(const GpsFix *fix);

/* A source's connection opened or closed. Thread-safe. */
void gps_note_link(GpsSourceId src, bool up);

/* The phone page loaded, was hidden, or came back. Thread-safe. */
void gps_note_page(GpsPageEvent event);

/* Clear the current fix (sets has_fix to false). */
void gps_clear_fix(void);

/* NMEA client mode: hostname and port of the remote NMEA TCP server. */
const char *gps_get_nmea_host(void);
int         gps_get_nmea_port(void);

/*
 * HTTPS server mode helpers (thin wrappers around gps_server_*).
 * Fill buf with the URL to show the user, e.g. "https://172.20.10.2:8443".
 */
void         gps_get_server_url(char *buf, size_t len);
unsigned int gps_get_server_fix_count(void);

#endif /* GPS_H */
