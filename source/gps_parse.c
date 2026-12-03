/*
 * gps_parse.c  --  NMEA 0183 and HTTPS bridge payload parsing.
 *
 * Contains no libctru calls so it can run in the PC test suite.
 */

#include "gps_parse.h"

#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define NMEA_MAX_FIELDS   24
#define NMEA_MAX_SENTENCE NMEA_STREAM_LINE_MAX
#define KNOTS_TO_MPS      0.514444f
#define KMH_TO_MPS        (1.0f / 3.6f)

/* Rough consumer receiver error per unit of HDOP, used to turn HDOP into metres
 * when the source has no direct accuracy figure. */
#define HDOP_TO_METRES    5.0f

#define EARTH_RADIUS_M    6371008.8
#define DEG_TO_RAD        (3.14159265358979323846 / 180.0)

void gps_fix_clear(GpsFix *fix) {
    memset(fix, 0, sizeof(*fix));
    fix->speed_mps   = GPS_UNKNOWN;
    fix->heading_deg = GPS_UNKNOWN;
    fix->accuracy_m  = GPS_UNKNOWN;
}

void nmea_init(NmeaState *state) {
    memset(state, 0, sizeof(*state));
    gps_fix_clear(&state->fix);
}

static int hex_value(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

/* Returns false only when a checksum is present and wrong. A missing checksum
 * is tolerated because some phone bridges omit it. */
static bool nmea_checksum_ok(const char *sentence) {
    unsigned char sum = 0;
    const char *p = sentence + 1;

    while (*p && *p != '*') sum ^= (unsigned char)*p++;
    if (*p != '*') return true;

    int hi = hex_value(p[1]);
    int lo = (hi >= 0) ? hex_value(p[2]) : -1;
    if (hi < 0 || lo < 0) return false;
    return sum == (unsigned char)((hi << 4) | lo);
}

/* Splits on commas in place. Unlike strtok this keeps empty fields, which NMEA
 * relies on: an empty time must not shift latitude into the time column. */
static int nmea_split(char *buf, char **fields, int max_fields) {
    int count = 0;
    char *p = buf;

    fields[count++] = p;
    while (*p && count < max_fields) {
        if (*p == ',') {
            *p = '\0';
            fields[count++] = p + 1;
        } else if (*p == '*') {
            *p = '\0';
            break;
        }
        p++;
    }
    return count;
}

/* NMEA coordinates are ddmm.mmmm / dddmm.mmmm. */
static bool nmea_parse_coord(const char *value, const char *hemisphere,
                             double max_degrees, double *out) {
    if (!value[0] || !hemisphere[0]) return false;

    char *end = NULL;
    double raw = strtod(value, &end);
    if (end == value || raw < 0.0) return false;

    int degrees = (int)(raw / 100.0);
    double minutes = raw - (double)degrees * 100.0;
    if (minutes >= 60.0) return false;

    double decimal = (double)degrees + minutes / 60.0;
    if (decimal > max_degrees) return false;

    switch (hemisphere[0]) {
        case 'N': case 'E': break;
        case 'S': case 'W': decimal = -decimal; break;
        default: return false;
    }
    *out = decimal;
    return true;
}

static float nmea_parse_float(const char *value, float fallback) {
    if (!value[0]) return fallback;
    char *end = NULL;
    double v = strtod(value, &end);
    if (end == value || !isfinite(v)) return fallback;
    return (float)v;
}

/* Reports whether this time field starts a new epoch, and remembers it. */
static bool nmea_is_new_epoch(NmeaState *state, const char *utc) {
    if (!utc[0]) return true;  /* no time field, every sentence is its own fix */
    if (strncmp(state->epoch, utc, sizeof(state->epoch) - 1) == 0) return false;
    strncpy(state->epoch, utc, sizeof(state->epoch) - 1);
    state->epoch[sizeof(state->epoch) - 1] = '\0';
    return true;
}

static void nmea_begin_epoch(NmeaState *state) {
    state->fix.speed_mps   = GPS_UNKNOWN;
    state->fix.heading_deg = GPS_UNKNOWN;
    state->fix.has_altitude = false;
}

static void nmea_apply_hdop(NmeaState *state, float hdop) {
    if (hdop <= 0.0f) return;
    state->hdop = hdop;
    state->fix.accuracy_m = hdop * HDOP_TO_METRES;
}

static NmeaResult nmea_parse_rmc(NmeaState *state, char **f, int count) {
    if (count < 10) return NMEA_MALFORMED;
    if (f[2][0] != 'A') return NMEA_NO_FIX;
    /* NMEA 2.3 mode indicator: N means the data is not valid. */
    if (count > 12 && f[12][0] == 'N') return NMEA_NO_FIX;

    double lat, lon;
    if (!nmea_parse_coord(f[3], f[4], 90.0, &lat) ||
        !nmea_parse_coord(f[5], f[6], 180.0, &lon)) {
        return NMEA_MALFORMED;
    }

    bool new_epoch = nmea_is_new_epoch(state, f[1]);
    if (new_epoch) nmea_begin_epoch(state);

    state->fix.lat = lat;
    state->fix.lon = lon;

    float knots = nmea_parse_float(f[7], GPS_UNKNOWN);
    if (knots >= 0.0f) state->fix.speed_mps = knots * KNOTS_TO_MPS;

    float course = nmea_parse_float(f[8], GPS_UNKNOWN);
    if (course >= 0.0f && course < 360.0f) state->fix.heading_deg = course;

    return new_epoch ? NMEA_NEW_FIX : NMEA_MERGED;
}

static NmeaResult nmea_parse_gga(NmeaState *state, char **f, int count) {
    if (count < 8) return NMEA_MALFORMED;
    if (atoi(f[6]) <= 0) return NMEA_NO_FIX;

    double lat, lon;
    if (!nmea_parse_coord(f[2], f[3], 90.0, &lat) ||
        !nmea_parse_coord(f[4], f[5], 180.0, &lon)) {
        return NMEA_MALFORMED;
    }

    bool new_epoch = nmea_is_new_epoch(state, f[1]);
    if (new_epoch) nmea_begin_epoch(state);

    state->fix.lat = lat;
    state->fix.lon = lon;

    if (count > 8) nmea_apply_hdop(state, nmea_parse_float(f[8], 0.0f));
    if (count > 9 && f[9][0]) {
        state->fix.altitude_m = nmea_parse_float(f[9], 0.0f);
        state->fix.has_altitude = true;
    }

    return new_epoch ? NMEA_NEW_FIX : NMEA_MERGED;
}

/* Only has position, but it's a position, and apps can be set to send just this.
 * GLL puts its time field after the coordinates. */
static NmeaResult nmea_parse_gll(NmeaState *state, char **f, int count) {
    if (count < 7) return NMEA_MALFORMED;
    if (f[6][0] != 'A') return NMEA_NO_FIX;
    if (count > 7 && f[7][0] == 'N') return NMEA_NO_FIX;

    double lat, lon;
    if (!nmea_parse_coord(f[1], f[2], 90.0, &lat) ||
        !nmea_parse_coord(f[3], f[4], 180.0, &lon)) {
        return NMEA_MALFORMED;
    }

    bool new_epoch = nmea_is_new_epoch(state, f[5]);
    if (new_epoch) nmea_begin_epoch(state);

    state->fix.lat = lat;
    state->fix.lon = lon;
    return new_epoch ? NMEA_NEW_FIX : NMEA_MERGED;
}

/* VTG has speed and course but no timestamp, so it only fills in the current
 * epoch and never starts one. */
static NmeaResult nmea_parse_vtg(NmeaState *state, char **f, int count) {
    if (count < 8) return NMEA_MALFORMED;

    float course = nmea_parse_float(f[1], GPS_UNKNOWN);
    if (course >= 0.0f && course < 360.0f) state->fix.heading_deg = course;

    float kmh = nmea_parse_float(f[7], GPS_UNKNOWN);
    if (kmh >= 0.0f) state->fix.speed_mps = kmh * KMH_TO_MPS;
    return NMEA_MERGED;
}

NmeaResult nmea_parse_sentence(NmeaState *state, const char *sentence) {
    if (!state || !sentence || sentence[0] != '$') return NMEA_IGNORED;

    size_t len = strlen(sentence);
    if (len < 6 || len >= NMEA_MAX_SENTENCE) return NMEA_IGNORED;
    if (!nmea_checksum_ok(sentence)) return NMEA_BAD_CHECKSUM;

    char buf[NMEA_MAX_SENTENCE];
    memcpy(buf, sentence, len + 1);

    char *fields[NMEA_MAX_FIELDS];
    int count = nmea_split(buf, fields, NMEA_MAX_FIELDS);

    /* fields[0] is $ttSSS. Accept any talker: GP, GN, GL, GA, BD... */
    const char *type = fields[0] + 3;
    if (strcmp(type, "RMC") == 0) return nmea_parse_rmc(state, fields, count);
    if (strcmp(type, "GGA") == 0) return nmea_parse_gga(state, fields, count);
    if (strcmp(type, "VTG") == 0) return nmea_parse_vtg(state, fields, count);
    if (strcmp(type, "GLL") == 0) return nmea_parse_gll(state, fields, count);
    return NMEA_IGNORED;
}

void nmea_stream_init(NmeaStream *stream) {
    memset(stream, 0, sizeof(*stream));
    nmea_init(&stream->state);
}

static void nmea_stream_line(NmeaStream *stream, uint64_t now_ms) {
    GpsFix before = stream->state.fix;
    NmeaResult result = nmea_parse_sentence(&stream->state, stream->line);

    if (result == NMEA_NEW_FIX) {
        /* The previous epoch was still waiting, and has now ended. */
        if (stream->pending) {
            stream->held = before;
            stream->held_ready = true;
        }
        stream->have_fix = true;
        stream->pending = true;
        stream->pending_ms = now_ms;
    } else if (result == NMEA_MERGED && stream->have_fix && !stream->pending &&
               now_ms - stream->delivered_ms >= NMEA_STREAM_REPEAT_MS &&
               stream->state.fix.speed_mps >= 0.0f &&
               stream->state.fix.speed_mps < NMEA_STREAM_STILL_MPS) {
        stream->pending = true;
        stream->pending_ms = now_ms;
    }

    if (result == NMEA_NEW_FIX || result == NMEA_MERGED || result == NMEA_NO_FIX) {
        stream->sentences++;
    }
}

void nmea_stream_feed(NmeaStream *stream, const char *data, int len, uint64_t now_ms) {
    for (int i = 0; i < len; i++) {
        char c = data[i];

        /* '$' always starts a sentence, so a missing line ending costs nothing
         * and rubbish in front of a sentence can't spoil it. */
        if (c == '$' || c == '\n' || c == '\r') {
            if (stream->line_len > 0 && !stream->overflowed) {
                stream->line[stream->line_len] = '\0';
                nmea_stream_line(stream, now_ms);
            }
            stream->line_len = 0;
            stream->overflowed = false;
        }
        if (c == '\n' || c == '\r') continue;

        if (stream->line_len < NMEA_STREAM_LINE_MAX - 1) {
            stream->line[stream->line_len++] = c;
        } else {
            stream->overflowed = true;
        }
    }
}

bool nmea_stream_waiting(const NmeaStream *stream) {
    return stream->pending || stream->held_ready;
}

bool nmea_stream_take(NmeaStream *stream, uint64_t now_ms, GpsFix *out) {
    if (stream->held_ready) {
        stream->held_ready = false;
        stream->delivered_ms = now_ms;
        *out = stream->held;
        return true;
    }
    if (!stream->pending) return false;

    const GpsFix *fix = &stream->state.fix;
    bool complete = fix->speed_mps >= 0.0f && fix->has_altitude;
    if (!complete && now_ms - stream->pending_ms < NMEA_STREAM_SETTLE_MS) return false;

    stream->pending = false;
    stream->delivered_ms = now_ms;
    *out = *fix;
    return true;
}

/* Finds "key" and parses the number after it. Returns false for missing keys,
 * JSON null, and non-finite numbers. */
static bool json_number(const char *body, const char *key, double *out) {
    const char *p = strstr(body, key);
    if (!p) return false;
    p = strchr(p + strlen(key), ':');
    if (!p) return false;
    p++;
    while (*p == ' ' || *p == '\t') p++;

    char *end = NULL;
    double v = strtod(p, &end);
    if (end == p || !isfinite(v)) return false;
    *out = v;
    return true;
}

bool gps_parse_location_json(const char *body, GpsFix *out) {
    if (!body || !out) return false;

    double lat, lon, v;
    if (!json_number(body, "\"lat\"", &lat)) return false;
    if (!json_number(body, "\"lon\"", &lon)) return false;
    if (lat < -90.0 || lat > 90.0) return false;
    if (lon < -180.0 || lon > 180.0) return false;

    gps_fix_clear(out);
    out->lat = lat;
    out->lon = lon;

    if (json_number(body, "\"acc\"", &v) && v >= 0.0) out->accuracy_m = (float)v;
    if (json_number(body, "\"spd\"", &v) && v >= 0.0) out->speed_mps = (float)v;
    if (json_number(body, "\"hdg\"", &v) && v >= 0.0 && v < 360.0) out->heading_deg = (float)v;
    if (json_number(body, "\"alt\"", &v)) {
        out->altitude_m = (float)v;
        out->has_altitude = true;
    }
    return true;
}

int gps_http_content_length(const char *headers) {
    static const char name[] = "content-length:";
    const size_t name_len = sizeof(name) - 1;

    for (const char *line = headers; line && *line; ) {
        size_t i = 0;
        while (i < name_len && line[i] &&
               tolower((unsigned char)line[i]) == name[i]) {
            i++;
        }
        if (i == name_len) {
            const char *p = line + name_len;
            while (*p == ' ' || *p == '\t') p++;
            if (*p < '0' || *p > '9') return -1;
            long value = strtol(p, NULL, 10);
            return (value < 0 || value > 0x7FFFFFFF) ? -1 : (int)value;
        }
        line = strchr(line, '\n');
        if (line) line++;
    }
    return -1;
}

bool gps_fix_predict(const GpsFix *fix, uint64_t now_ms, double *lat, double *lon) {
    *lat = fix->lat;
    *lon = fix->lon;

    if (fix->speed_mps < GPS_PREDICT_MIN_SPEED_MPS || fix->heading_deg < 0.0f) return false;
    if (now_ms <= fix->rx_ms) return false;

    uint64_t age_ms = now_ms - fix->rx_ms;
    if (age_ms > GPS_PREDICT_MAX_MS) age_ms = GPS_PREDICT_MAX_MS;

    double distance_m = (double)fix->speed_mps * (double)age_ms / 1000.0;
    double heading = (double)fix->heading_deg * DEG_TO_RAD;

    /* The distances are a few tens of metres, so a flat earth is plenty. Near
     * the poles the east-west scale collapses, so hold the position there
     * rather than divide by nothing. */
    double east_scale = cos(fix->lat * DEG_TO_RAD);
    if (east_scale < 0.01) return false;

    double new_lat = fix->lat + (distance_m * cos(heading) / EARTH_RADIUS_M) / DEG_TO_RAD;
    double new_lon = fix->lon + (distance_m * sin(heading) / (EARTH_RADIUS_M * east_scale)) / DEG_TO_RAD;

    if (new_lat > 90.0) new_lat = 90.0;
    if (new_lat < -90.0) new_lat = -90.0;
    if (new_lon > 180.0) new_lon -= 360.0;
    if (new_lon < -180.0) new_lon += 360.0;

    *lat = new_lat;
    *lon = new_lon;
    return true;
}
