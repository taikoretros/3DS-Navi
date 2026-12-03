#ifndef GPS_NMEA_H
#define GPS_NMEA_H

/*
 * gps_nmea.h  --  NMEA over TCP, in both directions, on one thread.
 *
 * One background thread waits on every socket with a single poll: the outbound
 * connection, the listener for phone apps that connect in, and any scan probes.
 * A thread per source would cost a stack each for something that spends all its
 * time waiting.
 *
 * Fixes go to gps_offer_fix() and connection changes to gps_note_link(). See
 * gps.c.
 */

#include <stdbool.h>

/* Starts the thread if it isn't running. Automatic mode adds the listener and
 * the local network scan to the plain outbound client. */
bool gps_nmea_start(bool automatic);

/* Stops the thread and closes everything. Returns within a poll slice. */
void gps_nmea_stop(void);

/* Whether the local network may be scanned for a phone. The gateway and listener
 * work regardless. Allowed unless turned off. */
void gps_nmea_allow_scan(bool allowed);

bool gps_nmea_is_running(void);

/* True while any NMEA connection is open. */
bool gps_nmea_link_up(void);

/* Where the outbound connection is aimed. */
const char *gps_nmea_host(void);
int         gps_nmea_port(void);

#endif /* GPS_NMEA_H */
