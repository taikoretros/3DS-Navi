#ifndef GPS_PARSE_H
#define GPS_PARSE_H

/*
 * gps_parse.h  --  Pure GPS input parsing (no libctru dependency).
 *
 * Everything here is plain C so it can be unit-tested on a PC. See
 * tests/host/test_gps_parse.c.
 */

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

/* Value used for any GpsFix float field the source did not report. */
#define GPS_UNKNOWN (-1.0f)

/* One position report, whatever transport it arrived on. */
typedef struct {
    double   lat;
    double   lon;
    float    speed_mps;    /* ground speed, GPS_UNKNOWN if not reported   */
    float    heading_deg;  /* course over ground 0-360, GPS_UNKNOWN if not */
    float    accuracy_m;   /* horizontal accuracy, GPS_UNKNOWN if not      */
    float    altitude_m;   /* only meaningful when has_altitude is true    */
    bool     has_altitude;
    uint32_t seq;          /* incremented for each published fix           */
    uint64_t rx_ms;        /* local receive time, milliseconds             */
} GpsFix;

void gps_fix_clear(GpsFix *fix);

/* -------------------------------------------------------------------------
 * NMEA 0183
 *
 * GGA and RMC describe the same epoch but carry different fields (altitude and
 * HDOP versus speed and course), so the parser merges them. A new fix is only
 * reported once per UTC timestamp; otherwise a receiver sending both sentences
 * would look like two fixes a few milliseconds apart and break speed filtering.
 * ------------------------------------------------------------------------- */

typedef enum {
    NMEA_IGNORED = 0,     /* valid sentence type we don't use, or not NMEA */
    NMEA_BAD_CHECKSUM,    /* checksum present and wrong                    */
    NMEA_MALFORMED,       /* recognised sentence with unusable fields      */
    NMEA_NO_FIX,          /* receiver reports no valid position            */
    NMEA_MERGED,          /* data merged into the current epoch            */
    NMEA_NEW_FIX          /* fix was updated for a new epoch               */
} NmeaResult;

typedef struct {
    GpsFix fix;           /* merged result, valid after NMEA_NEW_FIX       */
    char   epoch[16];     /* UTC time field of the current epoch           */
    float  hdop;
} NmeaState;

void       nmea_init(NmeaState *state);
NmeaResult nmea_parse_sentence(NmeaState *state, const char *sentence);

/*
 * A byte stream of sentences, as a socket delivers them.
 *
 * The sentences of one epoch arrive as a burst, in whatever order the sender
 * likes. GPS2IP sends GGA first and has speed and course in the RMC after it, so
 * handing over a fix at the first sentence of an epoch would lose them. A fix is
 * held until the epoch has what it needs, or until the burst is clearly over.
 *
 * Phone apps also repeat their last sentences, timestamp and all, while no new
 * location is available. A repeat at walking speed or less is a phone sitting
 * still and is handed over as a fresh fix. A repeat at any higher speed is stale
 * data from a phone that has lost signal, so it keeps the link alive but is not
 * a new position.
 */
#define NMEA_STREAM_SETTLE_MS     60   /* a burst is over after this long      */
#define NMEA_STREAM_REPEAT_MS     900  /* soonest a repeat counts as a new fix */
#define NMEA_STREAM_STILL_MPS     0.5f /* repeats above this are stale         */
#define NMEA_STREAM_LINE_MAX      128

typedef struct {
    NmeaState state;
    char      line[NMEA_STREAM_LINE_MAX];
    int       line_len;
    bool      overflowed;     /* rest of this line is being thrown away */
    bool      have_fix;       /* state.fix has held a real fix          */
    bool      pending;        /* state.fix is waiting to be handed over */
    bool      held_ready;     /* held is an earlier epoch, due now      */
    GpsFix    held;
    uint64_t  pending_ms;
    uint64_t  delivered_ms;
    uint32_t  sentences;      /* usable sentences seen, valid fix or not */
} NmeaStream;

void nmea_stream_init(NmeaStream *stream);
void nmea_stream_feed(NmeaStream *stream, const char *data, int len, uint64_t now_ms);

/* Copies out the next fix that's due. Call until it returns false. */
bool nmea_stream_take(NmeaStream *stream, uint64_t now_ms, GpsFix *out);

/* True while a fix is being held, so the caller should check back soon. */
bool nmea_stream_waiting(const NmeaStream *stream);

/* -------------------------------------------------------------------------
 * HTTPS bridge payloads
 * ------------------------------------------------------------------------- */

/* Parses {"lat":..,"lon":..,"acc":..,"spd":..,"hdg":..,"alt":..}. lat and lon
 * are required; JSON nulls and missing optional fields stay GPS_UNKNOWN. */
bool gps_parse_location_json(const char *body, GpsFix *out);

/* Returns the Content-Length of an HTTP header block (name is matched
 * case-insensitively), or -1 if there isn't a usable one. */
int gps_http_content_length(const char *headers);

/* -------------------------------------------------------------------------
 * Prediction between fixes
 *
 * Fixes arrive about once a second, so a marker drawn at the last fix moves in
 * jumps. This carries the position forward along the last speed and heading.
 * It's for drawing only: speed, trip and route logic should use real fixes.
 * ------------------------------------------------------------------------- */

#define GPS_PREDICT_MAX_MS        3000  /* never guess further ahead than this */
#define GPS_PREDICT_MIN_SPEED_MPS 1.0f  /* heading is noise below this speed   */

/*
 * Writes the expected position at now_ms. Holds at the 3 second point rather
 * than snapping back to the old fix, so a marker never jumps backwards when the
 * limit is reached. Returns true if the position was moved at all, false if it's
 * just the fix (no speed or heading, too slow, or no time has passed).
 */
bool gps_fix_predict(const GpsFix *fix, uint64_t now_ms, double *lat, double *lon);

#endif /* GPS_PARSE_H */
