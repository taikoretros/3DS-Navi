/*
 * route.c  --  OSRM response parsing and route progress.
 *
 * The parser walks the JSON structure rather than searching for key names. OSRM
 * emits "legs" before the route's own "geometry" and repeats keys like
 * "coordinates", "type" and "distance" in every step, so a text search finds
 * the first step instead of the route.
 */

#include "route.h"
#include "speedo.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define E6 1000000.0

/* Progress tracking */
#define NAV_SEARCH_BEHIND      4
#define NAV_SEARCH_AHEAD       256
#define NAV_MIN_OFF_ROUTE_M    40.0f
#define NAV_MAX_OFF_ROUTE_M    100.0f
#define NAV_OFF_ROUTE_FIXES    3
#define NAV_MIN_ARRIVE_M       20.0f
#define NAV_MAX_ARRIVE_M       50.0f   /* a vague fix must not end the route early */

/* What counts as a highway when the server gives no road class. The demo server's
 * durations are cautious (I-95 averages 71 km/h on it), so about 60 km/h for a
 * kilometre will do, or 40 km/h after a merge, which only happens onto fast roads. */
#define NAV_HIGHWAY_MIN_MPS       17.0
#define NAV_HIGHWAY_MERGE_MIN_MPS 11.0
#define NAV_HIGHWAY_MIN_LENGTH_M  1000.0

/* Arms closer than this merge into one blob once drawn as thick roads. */
#define ARM_MIN_SEPARATION_DEG 32.0f

/* A turn's way out has to lie at least this far to the announced side, and an
 * existing arm this close to the announced direction will do as that way out. */
#define ARM_AGREES_DEG 25.0f
#define ARM_MATCH_DEG  50.0f

/* -------------------------------------------------------------------------
 * Small JSON walker. Bounds-checked and non-recursive when skipping.
 * ------------------------------------------------------------------------- */

typedef struct {
    const char *p;
    const char *end;
    bool error;     /* input ended or broke mid-structure */
} Json;

static void json_ws(Json *j) {
    while (j->p < j->end && (*j->p == ' ' || *j->p == '\t' || *j->p == '\r' || *j->p == '\n')) {
        j->p++;
    }
}

static bool json_peek(Json *j, char c) {
    json_ws(j);
    return j->p < j->end && *j->p == c;
}

static bool json_take(Json *j, char c) {
    if (!json_peek(j, c)) return false;
    j->p++;
    return true;
}

/* Cutting a string at a byte count can split a multi-byte character, and street
 * names in Japan are all multi-byte. The system font draws a split one as junk. */
static void utf8_trim_end(char *s) {
    size_t n = strlen(s);
    size_t i = n;
    while (i > 0 && ((unsigned char)s[i - 1] & 0xC0) == 0x80) i--;
    if (i == 0) return;

    unsigned char lead = (unsigned char)s[i - 1];
    size_t want = (lead >= 0xF0) ? 4 : (lead >= 0xE0) ? 3 : (lead >= 0xC0) ? 2 : 1;
    if (n - (i - 1) < want) s[i - 1] = '\0';
}

/* Appends a code point as UTF-8 if it fits. */
static size_t utf8_put(char *out, size_t n, size_t out_size, unsigned cp) {
    char enc[3];
    size_t len;
    if (cp < 0x80) {
        enc[0] = (char)cp;
        len = 1;
    } else if (cp < 0x800) {
        enc[0] = (char)(0xC0 | (cp >> 6));
        enc[1] = (char)(0x80 | (cp & 0x3F));
        len = 2;
    } else {
        enc[0] = (char)(0xE0 | (cp >> 12));
        enc[1] = (char)(0x80 | ((cp >> 6) & 0x3F));
        enc[2] = (char)(0x80 | (cp & 0x3F));
        len = 3;
    }
    if (n + len >= out_size) return n;
    memcpy(out + n, enc, len);
    return n + len;
}

static int hex_value(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

/* Reads a string into out (which may be NULL to discard it). Handles escapes,
 * \uXXXX included. A surrogate becomes '?': the system font has nothing outside
 * the basic plane anyway. */
static bool json_string(Json *j, char *out, size_t out_size) {
    if (!json_take(j, '"')) return false;

    size_t n = 0;
    while (j->p < j->end && *j->p != '"') {
        char c = *j->p++;
        if (c == '\\') {
            if (j->p >= j->end) return false;
            c = *j->p++;
            switch (c) {
                case 'n': case 't': case 'r': c = ' '; break;
                case 'b': case 'f': c = ' '; break;
                case 'u': {
                    if (j->end - j->p < 4) return false;
                    unsigned cp = 0;
                    for (int i = 0; i < 4; i++) {
                        int v = hex_value(j->p[i]);
                        if (v < 0) return false;
                        cp = cp * 16 + (unsigned)v;
                    }
                    j->p += 4;
                    if (cp >= 0xD800 && cp <= 0xDFFF) cp = '?';
                    if (out) n = utf8_put(out, n, out_size, cp);
                    continue;
                }
                default: break;
            }
        }
        if (out && n + 1 < out_size) out[n++] = c;
    }
    if (out && out_size) {
        out[n] = '\0';
        utf8_trim_end(out);
    }
    return json_take(j, '"');
}

static bool json_number(Json *j, double *out) {
    json_ws(j);
    if (j->p >= j->end) return false;

    /* strtod needs a terminator; the buffer always has one (see the callers),
     * but it must not run past the JSON, so copy the token. */
    char token[40];
    size_t n = 0;
    while (j->p < j->end && n + 1 < sizeof(token) &&
           (isdigit((unsigned char)*j->p) || *j->p == '-' || *j->p == '+' ||
            *j->p == '.' || *j->p == 'e' || *j->p == 'E')) {
        token[n++] = *j->p++;
    }
    token[n] = '\0';
    if (n == 0) return false;

    char *end = NULL;
    *out = strtod(token, &end);
    return end != token;
}

/* Skips any value. */
static bool json_skip(Json *j) {
    json_ws(j);
    if (j->p >= j->end) return false;

    char c = *j->p;
    if (c == '"') return json_string(j, NULL, 0);

    if (c == '{' || c == '[') {
        int depth = 0;
        while (j->p < j->end) {
            c = *j->p;
            if (c == '"') {
                if (!json_string(j, NULL, 0)) return false;
                continue;
            }
            j->p++;
            if (c == '{' || c == '[') depth++;
            if (c == '}' || c == ']') {
                if (--depth == 0) return true;
            }
        }
        return false;
    }

    /* number, true, false, null */
    while (j->p < j->end && *j->p != ',' && *j->p != '}' && *j->p != ']' &&
           !isspace((unsigned char)*j->p)) {
        j->p++;
    }
    return true;
}

/* Iteration helper: with the cursor inside an object, reads the next key. Returns
 * false at the closing brace or on malformed input. */
static bool json_next_key(Json *j, char *key, size_t key_size, bool *first) {
    if (json_take(j, '}')) return false;
    if ((!*first && !json_take(j, ',')) ||
        !json_string(j, key, key_size) || !json_take(j, ':')) {
        j->error = true;
        return false;
    }
    *first = false;
    return true;
}

/* Same for arrays. Returns true when positioned on the next element. */
static bool json_next_item(Json *j, bool *first) {
    if (json_take(j, ']')) return false;
    if (!*first && !json_take(j, ',')) {
        j->error = true;
        return false;
    }
    *first = false;
    return true;
}

/* -------------------------------------------------------------------------
 * Building a route
 * ------------------------------------------------------------------------- */

void route_world_pixel(double lat, double lon, int32_t *x, int32_t *y) {
    double n = (double)(256u << ROUTE_PIXEL_ZOOM);
    double lat_rad = lat * M_PI / 180.0;
    *x = (int32_t)((lon + 180.0) / 360.0 * n);
    *y = (int32_t)((1.0 - asinh(tan(lat_rad)) / M_PI) / 2.0 * n);
}

static void route_clear(Route *r) {
    r->point_count = 0;
    r->step_count = 0;
    r->total_m = 0.0f;
    r->total_s = 0.0f;
    r->pool[0] = '\0';     /* offset 0 is the empty string */
    r->pool_used = 1;
}

/* Returns the offset of a stored copy, or 0 if the string is empty or the pool
 * is full. Later steps just lose their road numbers on a very long route. */
static uint16_t route_pool_add(Route *r, const char *text) {
    size_t len = strlen(text);
    if (len == 0 || (size_t)r->pool_used + len + 1 > ROUTE_POOL_SIZE) return 0;

    uint16_t offset = (uint16_t)r->pool_used;
    memcpy(r->pool + offset, text, len + 1);
    r->pool_used += (int)len + 1;
    return offset;
}

const char *route_string(const Route *route, uint16_t offset) {
    if (offset == 0 || offset >= route->pool_used) return "";
    return route->pool + offset;
}

/* Long routes can exceed ROUTE_MAX_POINTS. Dropping every other shape point
 * loses little at the zoom levels a long route is viewed at, and manoeuvre
 * points are always kept. */
static void route_thin_points(Route *r) {
    static bool keep[ROUTE_MAX_POINTS];

    for (int i = 0; i < r->point_count; i++) keep[i] = (i % 2) == 0;
    for (int s = 0; s < r->step_count; s++) keep[r->steps[s].first_point] = true;
    keep[r->point_count - 1] = true;

    int out = 0;
    int step = 0;
    for (int i = 0; i < r->point_count; i++) {
        if (!keep[i]) continue;
        while (step < r->step_count && r->steps[step].first_point == i) {
            r->steps[step++].first_point = out;
        }
        r->lat_e6[out] = r->lat_e6[i];
        r->lon_e6[out] = r->lon_e6[i];
        out++;
    }
    r->point_count = out;
}

static void route_add_point(Route *r, int32_t lat_e6, int32_t lon_e6) {
    if (r->point_count > 0 &&
        r->lat_e6[r->point_count - 1] == lat_e6 &&
        r->lon_e6[r->point_count - 1] == lon_e6) {
        return;
    }
    if (r->point_count == ROUTE_MAX_POINTS) route_thin_points(r);
    r->lat_e6[r->point_count] = lat_e6;
    r->lon_e6[r->point_count] = lon_e6;
    r->point_count++;
}

/* Computes everything derived from the points. */
static bool route_finish(Route *r) {
    if (r->point_count < 2) return false;

    float along = 0.0f;
    r->along_m[0] = 0.0f;
    route_world_pixel(r->lat_e6[0] / E6, r->lon_e6[0] / E6, &r->pixel_x[0], &r->pixel_y[0]);

    for (int i = 1; i < r->point_count; i++) {
        double lat = r->lat_e6[i] / E6;
        double lon = r->lon_e6[i] / E6;
        along += (float)speedo_distance_m(r->lat_e6[i - 1] / E6, r->lon_e6[i - 1] / E6, lat, lon);
        r->along_m[i] = along;
        route_world_pixel(lat, lon, &r->pixel_x[i], &r->pixel_y[i]);
    }

    if (r->total_m <= 0.0f) r->total_m = along;
    return true;
}

/* -------------------------------------------------------------------------
 * OSRM
 * ------------------------------------------------------------------------- */

typedef struct {
    char type[24];
    char modifier[20];
    int  exit;
    int  bearing_before;
    int  bearing_after;
} Maneuver;

static RouteTurn turn_from_modifier(const char *modifier) {
    if (strcmp(modifier, "uturn") == 0)        return ROUTE_TURN_UTURN;
    if (strcmp(modifier, "sharp right") == 0)  return ROUTE_TURN_SHARP_RIGHT;
    if (strcmp(modifier, "right") == 0)        return ROUTE_TURN_RIGHT;
    if (strcmp(modifier, "slight right") == 0) return ROUTE_TURN_SLIGHT_RIGHT;
    if (strcmp(modifier, "slight left") == 0)  return ROUTE_TURN_SLIGHT_LEFT;
    if (strcmp(modifier, "left") == 0)         return ROUTE_TURN_LEFT;
    if (strcmp(modifier, "sharp left") == 0)   return ROUTE_TURN_SHARP_LEFT;
    return ROUTE_TURN_STRAIGHT;
}

static void step_describe(RouteStep *step, const Maneuver *m, const char *name) {
    const char *type = m->type;
    const char *mod = m->modifier;
    char action[48];

    step->turn = turn_from_modifier(mod);
    step->roundabout_exit = (m->exit > 0 && m->exit < 256) ? (uint8_t)m->exit : 0;
    step->name_offset = 0;

    if (strcmp(type, "arrive") == 0) {
        step->turn = ROUTE_TURN_ARRIVE;
        snprintf(step->text, sizeof(step->text), "Arrive at destination");
        step->name_offset = (uint8_t)strlen(step->text);    /* no street name */
        return;
    }

    if (strcmp(type, "depart") == 0) {
        step->turn = ROUTE_TURN_STRAIGHT;
        step->flags |= ROUTE_STEP_MINOR;
        snprintf(action, sizeof(action), "Head off");
    } else if (strcmp(type, "roundabout") == 0 || strcmp(type, "rotary") == 0 ||
               strcmp(type, "exit roundabout") == 0 || strcmp(type, "exit rotary") == 0) {
        step->flags |= ROUTE_STEP_ROUNDABOUT;
        if (type[0] == 'e') step->flags |= ROUTE_STEP_MINOR;    /* the entry said it all */
        if (m->exit > 0) snprintf(action, sizeof(action), "Roundabout, exit %d", m->exit);
        else snprintf(action, sizeof(action), "Take the roundabout");
    } else if (strcmp(type, "merge") == 0) {
        snprintf(action, sizeof(action), mod[0] ? "Merge %s" : "Merge", mod);
    } else if (strcmp(type, "on ramp") == 0 || strcmp(type, "off ramp") == 0) {
        step->flags |= ROUTE_STEP_RAMP;
        snprintf(action, sizeof(action), mod[0] ? "Take the ramp %s" : "Take the ramp", mod);
    } else if (strcmp(type, "fork") == 0) {
        step->flags |= ROUTE_STEP_FORK;
        snprintf(action, sizeof(action), mod[0] ? "Keep %s" : "Keep ahead", mod);
    } else if (strcmp(type, "end of road") == 0) {
        snprintf(action, sizeof(action), mod[0] ? "End of road, turn %s" : "End of road", mod);
    } else if (strcmp(mod, "uturn") == 0) {
        snprintf(action, sizeof(action), "Make a U-turn");
    } else if (strcmp(mod, "straight") == 0 || mod[0] == '\0') {
        step->flags |= ROUTE_STEP_MINOR;
        snprintf(action, sizeof(action), "Continue");
    } else if (strcmp(type, "continue") == 0 || strcmp(type, "new name") == 0) {
        snprintf(action, sizeof(action), "Continue %s", mod);
    } else {
        snprintf(action, sizeof(action), "Turn %s", mod);
    }

    if (name[0]) {
        snprintf(step->text, sizeof(step->text), "%s onto %s", action, name);
        utf8_trim_end(step->text);
        step->name_offset = (uint8_t)(strlen(action) + strlen(" onto "));
    } else {
        snprintf(step->text, sizeof(step->text), "%s", action);
        step->name_offset = (uint8_t)strlen(step->text);
    }
}

const char *route_step_name(const RouteStep *step) {
    return step->text + step->name_offset;
}

static bool parse_maneuver(Json *j, Maneuver *m) {
    char key[24];
    bool first = true;

    if (!json_take(j, '{')) return false;
    while (json_next_key(j, key, sizeof(key), &first)) {
        if (strcmp(key, "type") == 0) {
            if (!json_string(j, m->type, sizeof(m->type))) return false;
        } else if (strcmp(key, "modifier") == 0) {
            if (!json_string(j, m->modifier, sizeof(m->modifier))) return false;
        } else if (strcmp(key, "exit") == 0) {
            double v;
            if (!json_number(j, &v)) return false;
            m->exit = (int)v;
        } else if (strcmp(key, "bearing_before") == 0) {
            double v;
            if (!json_number(j, &v)) return false;
            m->bearing_before = (int)v;
        } else if (strcmp(key, "bearing_after") == 0) {
            double v;
            if (!json_number(j, &v)) return false;
            m->bearing_after = (int)v;
        } else if (!json_skip(j)) {
            return false;
        }
    }
    return true;
}

/* Degrees to the two-degree steps a junction stores. */
static uint8_t bearing_store(int degrees) {
    degrees %= 360;
    if (degrees < 0) degrees += 360;
    return (uint8_t)(((degrees + 1) / 2) % 180);
}

/* What's parsed from the first intersection of a step, the one at the manoeuvre.
 * More arms than this is not a real junction, so the rest are ignored. */
#define PARSE_MAX_ARMS 16

typedef struct {
    int  count;
    int  bearings[PARSE_MAX_ARMS];
    bool entry[PARSE_MAX_ARMS];
    int  in;
    int  out;
} ParsedNode;

static bool parse_int_array(Json *j, int *out, int max, int *count) {
    bool first = true;
    *count = 0;

    if (!json_take(j, '[')) return false;
    while (json_next_item(j, &first)) {
        double v;
        if (!json_number(j, &v)) return false;
        if (*count < max) out[(*count)++] = (int)v;
    }
    return !j->error;
}

static bool parse_bool_array(Json *j, bool *out, int max) {
    bool first = true;
    int n = 0;

    if (!json_take(j, '[')) return false;
    while (json_next_item(j, &first)) {
        json_ws(j);
        if (j->p < j->end && n < max) out[n++] = (*j->p == 't');
        if (!json_skip(j)) return false;
    }
    return !j->error;
}

static uint8_t lane_bit(const char *indication) {
    if (strcmp(indication, "straight") == 0)     return ROUTE_LANE_STRAIGHT;
    if (strcmp(indication, "left") == 0)         return ROUTE_LANE_LEFT;
    if (strcmp(indication, "sharp left") == 0)   return ROUTE_LANE_LEFT;
    if (strcmp(indication, "slight left") == 0)  return ROUTE_LANE_SLIGHT_LEFT;
    if (strcmp(indication, "right") == 0)        return ROUTE_LANE_RIGHT;
    if (strcmp(indication, "sharp right") == 0)  return ROUTE_LANE_RIGHT;
    if (strcmp(indication, "slight right") == 0) return ROUTE_LANE_SLIGHT_RIGHT;
    if (strcmp(indication, "uturn") == 0)        return ROUTE_LANE_UTURN;
    return 0;   /* "none": no arrow painted */
}

static bool parse_lane(Json *j, uint8_t *lane) {
    char key[24];
    bool first = true;

    *lane = 0;
    if (!json_take(j, '{')) return false;
    while (json_next_key(j, key, sizeof(key), &first)) {
        if (strcmp(key, "valid") == 0) {
            json_ws(j);
            if (j->p < j->end && *j->p == 't') *lane |= ROUTE_LANE_RECOMMENDED;
            if (!json_skip(j)) return false;
        } else if (strcmp(key, "indications") == 0) {
            bool first_item = true;
            if (!json_take(j, '[')) return false;
            while (json_next_item(j, &first_item)) {
                char word[20];
                if (!json_string(j, word, sizeof(word))) return false;
                *lane |= lane_bit(word);
            }
        } else if (!json_skip(j)) {
            return false;
        }
    }
    return !j->error;
}

static bool parse_lanes(Json *j, RouteJunction *junction) {
    bool first = true;

    junction->lane_count = 0;
    if (!json_take(j, '[')) return false;
    while (json_next_item(j, &first)) {
        uint8_t lane;
        if (!parse_lane(j, &lane)) return false;
        if (junction->lane_count < ROUTE_MAX_LANES) junction->lanes[junction->lane_count++] = lane;
    }
    return !j->error;
}

/* Copies a parsed node into its fixed-size form. On a node with too many arms
 * the in and out arms are the ones that must survive. */
static void junction_store(RouteJunction *junction, const ParsedNode *node) {
    junction->arm_count = 0;
    junction->in_arm = ROUTE_NO_ARM;
    junction->out_arm = ROUTE_NO_ARM;
    junction->entry_mask = 0;

    int spare = ROUTE_MAX_ARMS;
    if (node->in >= 0 && node->in < node->count) spare--;
    if (node->out >= 0 && node->out < node->count && node->out != node->in) spare--;

    for (int i = 0; i < node->count; i++) {
        bool keep_always = (i == node->in || i == node->out);
        if (!keep_always) {
            if (spare <= 0) continue;
            spare--;
        }

        int slot = junction->arm_count++;
        junction->bearing2[slot] = bearing_store(node->bearings[i]);
        if (node->entry[i]) junction->entry_mask |= (uint8_t)(1u << slot);
        if (i == node->in) junction->in_arm = (uint8_t)slot;
        if (i == node->out) junction->out_arm = (uint8_t)slot;
    }
}

static bool parse_first_intersection(Json *j, RouteJunction *junction, uint8_t *flags) {
    char key[24];
    bool first = true;
    ParsedNode node;

    memset(&node, 0, sizeof(node));
    node.in = -1;
    node.out = -1;

    if (!json_take(j, '{')) return false;
    while (json_next_key(j, key, sizeof(key), &first)) {
        if (strcmp(key, "bearings") == 0) {
            if (!parse_int_array(j, node.bearings, PARSE_MAX_ARMS, &node.count)) return false;
        } else if (strcmp(key, "entry") == 0) {
            if (!parse_bool_array(j, node.entry, PARSE_MAX_ARMS)) return false;
        } else if (strcmp(key, "in") == 0) {
            double v;
            if (!json_number(j, &v)) return false;
            node.in = (int)v;
        } else if (strcmp(key, "out") == 0) {
            double v;
            if (!json_number(j, &v)) return false;
            node.out = (int)v;
        } else if (strcmp(key, "lanes") == 0) {
            if (!parse_lanes(j, junction)) return false;
        } else if (strcmp(key, "classes") == 0) {
            bool first_item = true;
            if (!json_take(j, '[')) return false;
            while (json_next_item(j, &first_item)) {
                char word[20];
                if (!json_string(j, word, sizeof(word))) return false;
                if (strcmp(word, "motorway") == 0) *flags |= ROUTE_STEP_HIGHWAY;
            }
        } else if (!json_skip(j)) {
            return false;
        }
    }
    if (j->error) return false;

    junction_store(junction, &node);
    return true;
}

/* Only the first node is the manoeuvre. The rest are roads the step passes. */
static bool parse_intersections(Json *j, RouteStep *step) {
    bool first = true;
    bool got_first = false;

    if (!json_take(j, '[')) return false;
    while (json_next_item(j, &first)) {
        if (got_first) {
            if (!json_skip(j)) return false;
        } else {
            if (!parse_first_intersection(j, &step->junction, &step->flags)) return false;
            got_first = true;
        }
    }
    return !j->error;
}

static bool parse_coordinates(Json *j, Route *r) {
    bool first = true;

    if (!json_take(j, '[')) return false;
    while (json_next_item(j, &first)) {
        double lon, lat;
        if (!json_take(j, '[')) return false;
        if (!json_number(j, &lon) || !json_take(j, ',') || !json_number(j, &lat)) return false;
        if (!json_take(j, ']')) return false;
        if (lat < -90.0 || lat > 90.0 || lon < -180.0 || lon > 180.0) return false;
        route_add_point(r, (int32_t)lrint(lat * E6), (int32_t)lrint(lon * E6));
    }
    return true;
}

static bool parse_step_geometry(Json *j, Route *r) {
    char key[24];
    bool first = true;

    if (!json_take(j, '{')) return false;
    while (json_next_key(j, key, sizeof(key), &first)) {
        if (strcmp(key, "coordinates") == 0) {
            if (!parse_coordinates(j, r)) return false;
        } else if (!json_skip(j)) {
            return false;
        }
    }
    return true;
}

/* The 3DS system font has no Arabic glyphs, so Arabic text draws as "????".
 * OSRM's demo server returns OSM names as written locally, which in Abu Dhabi
 * are often Arabic only, or Arabic and Latin side by side. Latin names are kept
 * and Arabic is never shown. Nothing is translated or invented.
 *
 * Only strings that contain Arabic are touched. Each one is split at the usual
 * separators; a piece that has Arabic in it is dropped, and so is one with no
 * Latin letters. The rest are joined with " / ". If nothing is left the string
 * becomes empty, so the UI falls back to the ref or leaves out "onto ...". */

static bool is_arabic_cp(unsigned cp) {
    return (cp >= 0x0600 && cp <= 0x06FF) || (cp >= 0x0750 && cp <= 0x077F) ||
           (cp >= 0x08A0 && cp <= 0x08FF) || (cp >= 0xFB50 && cp <= 0xFDFF) ||
           (cp >= 0xFE70 && cp <= 0xFEFF);
}

/* Reads one UTF-8 code point. A bad byte counts as its own code point. */
static unsigned utf8_next(const char **p) {
    const unsigned char *s = (const unsigned char *)*p;
    unsigned cp = s[0];
    size_t len = 1;
    if (s[0] >= 0xF0) { cp = s[0] & 0x07; len = 4; }
    else if (s[0] >= 0xE0) { cp = s[0] & 0x0F; len = 3; }
    else if (s[0] >= 0xC0) { cp = s[0] & 0x1F; len = 2; }
    if (len > 1) {
        for (size_t i = 1; i < len; i++) {
            if (s[i] == '\0' || (s[i] & 0xC0) != 0x80) { len = 1; cp = s[0]; break; }
            cp = (cp << 6) | (s[i] & 0x3F);
        }
    }
    *p += len;
    return cp;
}

static bool has_arabic(const char *s) {
    while (*s) {
        if (is_arabic_cp(utf8_next(&s))) return true;
    }
    return false;
}

static bool has_latin_letter(const char *s) {
    for (; *s; s++) {
        if ((*s >= 'A' && *s <= 'Z') || (*s >= 'a' && *s <= 'z')) return true;
    }
    return false;
}

/* Length of a separator at p, or 0. */
static size_t separator_len(const char *p) {
    if (*p == '/' || *p == '|' || *p == ';' || *p == ':') return 1;
    if (strncmp(p, " - ", 3) == 0) return 3;
    if (strncmp(p, " \xE2\x80\x93 ", 5) == 0) return 5;    /* spaced en dash */
    return 0;
}

static void strip_arabic_pieces(char *s, size_t cap) {
    if (!has_arabic(s)) return;

    char out[ROUTE_POOL_ENTRY + ROUTE_NAME_LEN] = {0};
    size_t used = 0;
    const char *p = s;

    while (*p) {
        const char *start = p;
        size_t sep = 0;
        while (*p && !(sep = separator_len(p))) p++;
        size_t n = (size_t)(p - start);
        p += sep;

        /* Trim the spaces around the piece. */
        while (n > 0 && start[0] == ' ') { start++; n--; }
        while (n > 0 && start[n - 1] == ' ') n--;
        if (n == 0) continue;

        char piece[ROUTE_POOL_ENTRY + ROUTE_NAME_LEN] = {0};
        if (n >= sizeof(piece)) n = sizeof(piece) - 1;
        memcpy(piece, start, n);
        piece[n] = '\0';
        if (has_arabic(piece) || !has_latin_letter(piece)) continue;

        const char *glue = (used > 0) ? " / " : "";
        size_t glue_len = strlen(glue);
        size_t room = sizeof(out) - 1 - used;
        if (glue_len + n > room) break;
        memcpy(out + used, glue, glue_len);
        used += glue_len;
        memcpy(out + used, piece, n);
        used += n;
        out[used] = '\0';
    }

    if (cap == 0) return;
    if (used >= cap) used = cap - 1;
    memcpy(s, out, used);
    s[used] = '\0';
    utf8_trim_end(s);
}

static bool parse_step(Json *j, Route *r) {
    char key[24];
    char name[ROUTE_NAME_LEN] = {0};
    char ref[ROUTE_POOL_ENTRY] = {0};
    char exits[ROUTE_POOL_ENTRY] = {0};
    char destinations[ROUTE_POOL_ENTRY] = {0};
    Maneuver m;
    bool first = true;
    double distance = 0.0, duration = 0.0;

    memset(&m, 0, sizeof(m));

    if (r->step_count == ROUTE_MAX_STEPS) return json_skip(j);
    RouteStep *step = &r->steps[r->step_count];
    memset(step, 0, sizeof(*step));

    /* Steps share their joining point, and route_add_point drops the duplicate,
     * so this step's manoeuvre is the last point already stored. */
    step->first_point = (r->point_count > 0) ? r->point_count - 1 : 0;

    if (!json_take(j, '{')) return false;
    while (json_next_key(j, key, sizeof(key), &first)) {
        if (strcmp(key, "geometry") == 0) {
            if (!parse_step_geometry(j, r)) return false;
        } else if (strcmp(key, "maneuver") == 0) {
            if (!parse_maneuver(j, &m)) return false;
        } else if (strcmp(key, "name") == 0) {
            if (!json_string(j, name, sizeof(name))) return false;
        } else if (strcmp(key, "distance") == 0) {
            if (!json_number(j, &distance)) return false;
        } else if (strcmp(key, "duration") == 0) {
            if (!json_number(j, &duration)) return false;
        } else if (strcmp(key, "ref") == 0) {
            if (!json_string(j, ref, sizeof(ref))) return false;
        } else if (strcmp(key, "exits") == 0) {
            if (!json_string(j, exits, sizeof(exits))) return false;
        } else if (strcmp(key, "destinations") == 0) {
            if (!json_string(j, destinations, sizeof(destinations))) return false;
        } else if (strcmp(key, "intersections") == 0) {
            if (!parse_intersections(j, step)) return false;
        } else if (!json_skip(j)) {
            return false;
        }
    }

    step->length_m = (float)distance;
    step->duration_s = (float)duration;
    strip_arabic_pieces(name, sizeof(name));
    strip_arabic_pieces(ref, sizeof(ref));
    strip_arabic_pieces(exits, sizeof(exits));
    strip_arabic_pieces(destinations, sizeof(destinations));
    step_describe(step, &m, name);

    /* The demo server sends no road classes, so a fast road has to be recognised
     * from its speed. Length stops a brief fast stretch counting as a highway. */
    if (duration > 0.0 && distance >= NAV_HIGHWAY_MIN_LENGTH_M) {
        double need = (strcmp(m.type, "merge") == 0) ? NAV_HIGHWAY_MERGE_MIN_MPS : NAV_HIGHWAY_MIN_MPS;
        if (distance / duration >= need) step->flags |= ROUTE_STEP_HIGHWAY;
    }

    step->junction.bearing_before2 = bearing_store(m.bearing_before);
    step->junction.bearing_after2 = bearing_store(m.bearing_after);
    step->ref_string = route_pool_add(r, ref);
    step->exit_string = route_pool_add(r, exits);
    step->dest_string = route_pool_add(r, destinations);
    r->step_count++;
    return true;
}

static bool parse_steps(Json *j, Route *r) {
    bool first = true;

    if (!json_take(j, '[')) return false;
    while (json_next_item(j, &first)) {
        if (!parse_step(j, r)) return false;
    }
    return true;
}

static bool parse_leg(Json *j, Route *r) {
    char key[24];
    bool first = true;

    if (!json_take(j, '{')) return false;
    while (json_next_key(j, key, sizeof(key), &first)) {
        if (strcmp(key, "steps") == 0) {
            if (!parse_steps(j, r)) return false;
        } else if (!json_skip(j)) {
            return false;
        }
    }
    return true;
}

static bool parse_route_object(Json *j, Route *r) {
    char key[24];
    bool first = true;

    if (!json_take(j, '{')) return false;
    while (json_next_key(j, key, sizeof(key), &first)) {
        if (strcmp(key, "legs") == 0) {
            bool first_leg = true;
            if (!json_take(j, '[')) return false;
            while (json_next_item(j, &first_leg)) {
                if (!parse_leg(j, r)) return false;
            }
        } else if (strcmp(key, "distance") == 0) {
            double v;
            if (!json_number(j, &v)) return false;
            r->total_m = (float)v;
        } else if (strcmp(key, "duration") == 0) {
            double v;
            if (!json_number(j, &v)) return false;
            r->total_s = (float)v;
        } else if (!json_skip(j)) {
            return false;
        }
    }
    return true;
}

bool route_parse_osrm(Route *route, const char *json, size_t size) {
    if (!route || !json || size == 0) return false;

    Json j = { json, json + size, false };
    char key[24];
    char code[16] = {0};
    bool first = true;
    bool got_route = false;

    route_clear(route);

    if (!json_take(&j, '{')) return false;
    while (json_next_key(&j, key, sizeof(key), &first)) {
        if (strcmp(key, "code") == 0) {
            if (!json_string(&j, code, sizeof(code))) return false;
        } else if (strcmp(key, "routes") == 0 && !got_route) {
            bool first_route = true;
            if (!json_take(&j, '[')) return false;
            while (json_next_item(&j, &first_route)) {
                /* Only the first route; any alternatives are skipped. */
                if (got_route) {
                    if (!json_skip(&j)) return false;
                } else {
                    if (!parse_route_object(&j, route)) return false;
                    got_route = true;
                }
            }
        } else if (!json_skip(&j)) {
            return false;
        }
    }

    /* A cut-off download must not pass as a shorter route. */
    if (j.error) return false;
    if (code[0] && strcmp(code, "Ok") != 0) return false;
    return got_route && route_finish(route);
}

bool route_parse_poly(Route *route, const char *json, size_t size) {
    if (!route || !json || size == 0) return false;

    Json j = { json, json + size, false };
    char key[24];
    bool first = true;
    bool got_poly = false;
    char next[ROUTE_NAME_LEN] = {0};
    double distance = 0.0;

    route_clear(route);

    if (!json_take(&j, '{')) return false;
    while (json_next_key(&j, key, sizeof(key), &first)) {
        if (strcmp(key, "next") == 0) {
            if (!json_string(&j, next, sizeof(next))) return false;
        } else if (strcmp(key, "distance_m") == 0) {
            if (!json_number(&j, &distance)) return false;
        } else if (strcmp(key, "poly") == 0) {
            if (!json_take(&j, '"')) return false;
            while (j.p < j.end && *j.p != '"') {
                double lat, lon;
                if (!json_number(&j, &lat) || !json_take(&j, ',') || !json_number(&j, &lon)) return false;
                route_add_point(route, (int32_t)lrint(lat * E6), (int32_t)lrint(lon * E6));
                if (j.p < j.end && *j.p == ';') j.p++;
            }
            if (!json_take(&j, '"')) return false;
            got_poly = true;
        } else if (!json_skip(&j)) {
            return false;
        }
    }

    if (j.error || !got_poly) return false;

    RouteStep *step = &route->steps[0];
    memset(step, 0, sizeof(*step));
    step->length_m = (float)distance;
    snprintf(step->text, sizeof(step->text), "%s", next);
    route->step_count = 1;
    return route_finish(route);
}

bool route_build_url(char *url, size_t size, const char *base,
                     double from_lat, double from_lon, double to_lat, double to_lon) {
    int n = snprintf(url, size,
                     "%s/route/v1/driving/%.6f,%.6f;%.6f,%.6f?overview=false&geometries=geojson&steps=true",
                     base, from_lon, from_lat, to_lon, to_lat);
    return n > 0 && (size_t)n < size;
}

/* -------------------------------------------------------------------------
 * Progress along the route
 * ------------------------------------------------------------------------- */

void nav_start(NavState *nav) {
    memset(nav, 0, sizeof(*nav));
    nav->active = true;
}

typedef struct {
    float dist_m;
    float t;        /* 0..1 along the segment */
} SegmentHit;

/* Distance from a point to a segment in a local flat projection, which is
 * accurate at the scale of a single road segment. */
static SegmentHit nearest_on_segment(const Route *r, int seg, double lat, double lon, double cos_lat) {
    const double m_per_deg = 111195.0;
    double ax = (r->lon_e6[seg] / E6 - lon) * cos_lat * m_per_deg;
    double ay = (r->lat_e6[seg] / E6 - lat) * m_per_deg;
    double bx = (r->lon_e6[seg + 1] / E6 - lon) * cos_lat * m_per_deg;
    double by = (r->lat_e6[seg + 1] / E6 - lat) * m_per_deg;

    double dx = bx - ax;
    double dy = by - ay;
    double len_sq = dx * dx + dy * dy;
    double t = (len_sq > 0.0) ? -(ax * dx + ay * dy) / len_sq : 0.0;
    if (t < 0.0) t = 0.0;
    if (t > 1.0) t = 1.0;

    double px = ax + dx * t;
    double py = ay + dy * t;

    SegmentHit hit = { (float)sqrt(px * px + py * py), (float)t };
    return hit;
}

/* Looks through a range of segments. Ties go to the earlier segment, so a road
 * that doubles back on itself isn't skipped ahead. */
static int search_segments(const Route *r, int first, int last, double lat, double lon,
                           double cos_lat, SegmentHit *best) {
    int best_seg = -1;
    best->dist_m = 1e9f;
    best->t = 0.0f;

    for (int s = first; s <= last; s++) {
        SegmentHit hit = nearest_on_segment(r, s, lat, lon, cos_lat);
        if (hit.dist_m < best->dist_m) {
            *best = hit;
            best_seg = s;
        }
    }
    return best_seg;
}

static float time_remaining(const Route *r, float progress_m) {
    if (r->step_count == 0 || r->total_m <= 0.0f) return 0.0f;

    float remaining = 0.0f;
    for (int i = 0; i < r->step_count; i++) {
        const RouteStep *step = &r->steps[i];
        float start = r->along_m[step->first_point];
        float end = (i + 1 < r->step_count) ? r->along_m[r->steps[i + 1].first_point]
                                            : r->along_m[r->point_count - 1];
        if (progress_m >= end) continue;

        if (progress_m <= start || end <= start) {
            remaining += step->duration_s;
        } else {
            remaining += step->duration_s * (end - progress_m) / (end - start);
        }
    }
    return remaining;
}

void nav_update(NavState *nav, const Route *route, const GpsFix *fix) {
    if (!nav->active || !route || route->point_count < 2 || !fix) return;

    const int last_seg = route->point_count - 2;
    double cos_lat = cos(fix->lat * M_PI / 180.0);

    int first = nav->segment - NAV_SEARCH_BEHIND;
    int last = nav->segment + NAV_SEARCH_AHEAD;
    if (first < 0) first = 0;
    if (last > last_seg) last = last_seg;

    SegmentHit hit;
    int seg = search_segments(route, first, last, fix->lat, fix->lon, cos_lat, &hit);

    float accuracy = (fix->accuracy_m > 0.0f) ? fix->accuracy_m : 0.0f;
    float limit = accuracy * 2.0f;
    if (limit < NAV_MIN_OFF_ROUTE_M) limit = NAV_MIN_OFF_ROUTE_M;
    if (limit > NAV_MAX_OFF_ROUTE_M) limit = NAV_MAX_OFF_ROUTE_M;

    /* Nothing nearby in the window: the position may have rejoined the route
     * further along, after a tunnel for example. */
    if (hit.dist_m > limit) {
        SegmentHit whole;
        int s = search_segments(route, 0, last_seg, fix->lat, fix->lon, cos_lat, &whole);
        if (whole.dist_m < hit.dist_m) {
            hit = whole;
            seg = s;
        }
    }

    nav->cross_track_m = hit.dist_m;
    nav->on_route = hit.dist_m <= limit;

    if (!nav->on_route) {
        /* Keep the last good progress; a few bad fixes shouldn't trigger a
         * reroute, so it takes several in a row. */
        if (++nav->off_count >= NAV_OFF_ROUTE_FIXES) nav->off_route = true;
        return;
    }
    nav->off_count = 0;
    nav->off_route = false;

    nav->segment = seg;
    nav->progress_m = route->along_m[seg] + (route->along_m[seg + 1] - route->along_m[seg]) * hit.t;

    double a_lat = route->lat_e6[seg] / E6, a_lon = route->lon_e6[seg] / E6;
    nav->snapped_lat = a_lat + (route->lat_e6[seg + 1] / E6 - a_lat) * (double)hit.t;
    nav->snapped_lon = a_lon + (route->lon_e6[seg + 1] / E6 - a_lon) * (double)hit.t;

    float route_len = route->along_m[route->point_count - 1];
    nav->remaining_m = route_len - nav->progress_m;
    nav->remaining_s = time_remaining(route, nav->progress_m);

    nav->next_step = route->step_count - 1;
    for (int i = 0; i < route->step_count; i++) {
        if (route->along_m[route->steps[i].first_point] > nav->progress_m + 1.0f) {
            nav->next_step = i;
            break;
        }
    }
    if (nav->next_step >= 0 && route->step_count > 0) {
        nav->next_turn_m = route->along_m[route->steps[nav->next_step].first_point] - nav->progress_m;
        if (nav->next_turn_m < 0.0f) nav->next_turn_m = 0.0f;
    }

    float arrive = (accuracy > NAV_MIN_ARRIVE_M) ? accuracy : NAV_MIN_ARRIVE_M;
    if (arrive > NAV_MAX_ARRIVE_M) arrive = NAV_MAX_ARRIVE_M;
    if (nav->remaining_m <= arrive) nav->arrived = true;
}

/* -------------------------------------------------------------------------
 * What's coming up
 * ------------------------------------------------------------------------- */

float route_segment_bearing(const Route *route, int segment) {
    if (segment < 0) segment = 0;
    if (segment > route->point_count - 2) segment = route->point_count - 2;
    if (segment < 0) return 0.0f;

    /* Web Mercator keeps angles, so world pixels give a true bearing. */
    double dx = route->pixel_x[segment + 1] - route->pixel_x[segment];
    double dy = route->pixel_y[segment + 1] - route->pixel_y[segment];
    double degrees = atan2(dx, -dy) * 180.0 / M_PI;
    return (float)((degrees < 0.0) ? degrees + 360.0 : degrees);
}

int route_next_manoeuvre(const Route *route, int from) {
    if (from < 0) from = 0;
    for (int i = from; i < route->step_count; i++) {
        if (!(route->steps[i].flags & ROUTE_STEP_MINOR)) return i;
    }
    return -1;
}

int route_upcoming(const Route *route, const NavState *nav, RouteAhead *out, int max) {
    int count = 0;
    int step = nav->next_step;

    while (count < max) {
        step = route_next_manoeuvre(route, step);
        if (step < 0) break;

        float distance = route->along_m[route->steps[step].first_point] - nav->progress_m;
        out[count].step = step;
        out[count].distance_m = (distance > 0.0f) ? distance : 0.0f;
        count++;
        step++;
    }
    return count;
}

bool route_on_highway(const Route *route, const NavState *nav) {
    int current = nav->next_step - 1;
    if (current < 0 || current >= route->step_count) return false;
    return (route->steps[current].flags & ROUTE_STEP_HIGHWAY) != 0;
}

/* -180 to 180 */
static float angle_wrap(float degrees) {
    while (degrees > 180.0f) degrees -= 360.0f;
    while (degrees <= -180.0f) degrees += 360.0f;
    return degrees;
}

static float turn_angle(RouteTurn turn) {
    static const float angles[] = { 0.0f, 35.0f, 90.0f, 140.0f, 160.0f, -140.0f, -90.0f, -35.0f, 0.0f };
    return angles[turn];
}

/* Forks arrive with arms 15 degrees apart. Sorts by angle and pushes neighbours
 * apart a little at a time, so the order, and which road is left of which, stays
 * true. Stops short of the in arm at the bottom of the picture. */
static void arms_spread(RouteArm *arms, int count) {
    for (int i = 1; i < count; i++) {
        RouteArm key = arms[i];
        int j = i - 1;
        while (j >= 0 && arms[j].angle_deg > key.angle_deg) {
            arms[j + 1] = arms[j];
            j--;
        }
        arms[j + 1] = key;
    }

    for (int pass = 0; pass < 8; pass++) {
        for (int i = 0; i + 1 < count; i++) {
            float gap = arms[i + 1].angle_deg - arms[i].angle_deg;
            if (gap < ARM_MIN_SEPARATION_DEG) {
                float push = (ARM_MIN_SEPARATION_DEG - gap) * 0.5f;
                arms[i].angle_deg -= push;
                arms[i + 1].angle_deg += push;
            }
        }
        for (int i = 0; i < count; i++) {
            if (arms[i].angle_deg < -150.0f) arms[i].angle_deg = -150.0f;
            if (arms[i].angle_deg > 150.0f) arms[i].angle_deg = 150.0f;
        }
    }
}

/* OSRM joins a short link road into one manoeuvre. Its "turn right" can sit on a
 * node where the route still runs straight, the real corner being a few metres
 * on, so a true drawing of that node would show a straight arrow beside the words
 * "Turn right". The driver must see one instruction, so the picture follows it:
 * the arm nearest the announced direction becomes the way out, or one is added. */
static void arms_match_turn(RouteArm *arms, int *count, RouteTurn turn) {
    float wanted;

    if (turn == ROUTE_TURN_LEFT || turn == ROUTE_TURN_SHARP_LEFT) wanted = -1.0f;
    else if (turn == ROUTE_TURN_RIGHT || turn == ROUTE_TURN_SHARP_RIGHT) wanted = 1.0f;
    else return;

    int out = -1;
    for (int i = 0; i < *count; i++) {
        if (arms[i].kind == ROUTE_ARM_OUT) out = i;
    }
    if (out < 0 || arms[out].angle_deg * wanted >= ARM_AGREES_DEG) return;

    float nominal = turn_angle(turn);
    int best = -1;
    float best_gap = ARM_MATCH_DEG;
    for (int i = 0; i < *count; i++) {
        float gap = fabsf(angle_wrap(arms[i].angle_deg - nominal));
        if (i != out && arms[i].kind == ROUTE_ARM_SIDE && gap < best_gap) {
            best_gap = gap;
            best = i;
        }
    }

    arms[out].kind = ROUTE_ARM_SIDE;
    if (best >= 0) {
        arms[best].kind = ROUTE_ARM_OUT;
    } else if (*count < ROUTE_MAX_ARMS) {
        arms[*count].angle_deg = nominal;
        arms[*count].kind = ROUTE_ARM_OUT;
        (*count)++;
    } else {
        /* Full node: take the old way out and bend it. */
        arms[out].angle_deg = nominal;
        arms[out].kind = ROUTE_ARM_OUT;
    }
}

int route_junction_arms(const RouteStep *step, RouteArm *arms) {
    const RouteJunction *junction = &step->junction;
    int count = 0;
    bool usable = junction->arm_count >= 2 && junction->in_arm != ROUTE_NO_ARM &&
                  junction->out_arm != ROUTE_NO_ARM && junction->in_arm != junction->out_arm;

    if (usable) {
        /* in_arm's bearing points back the way the car came. */
        float travel = (float)junction->bearing2[junction->in_arm] * 2.0f + 180.0f;

        for (int i = 0; i < junction->arm_count; i++) {
            if (i == junction->in_arm) continue;
            arms[count].angle_deg = angle_wrap((float)junction->bearing2[i] * 2.0f - travel);
            if (i == junction->out_arm) arms[count].kind = ROUTE_ARM_OUT;
            else if (junction->entry_mask & (1u << i)) arms[count].kind = ROUTE_ARM_SIDE;
            else arms[count].kind = ROUTE_ARM_NO_ENTRY;
            count++;
        }
        arms_match_turn(arms, &count, step->turn);
        arms_spread(arms, count);
    } else {
        /* No node data (the proxy format, or an odd response). The turn alone
         * still makes a truthful two-arm picture. */
        arms[0].angle_deg = turn_angle(step->turn);
        arms[0].kind = ROUTE_ARM_OUT;
        count = 1;
    }

    arms[count].angle_deg = 180.0f;
    arms[count].kind = ROUTE_ARM_IN;
    return count + 1;
}

/* -------------------------------------------------------------------------
 * Prompts
 * ------------------------------------------------------------------------- */

void route_prompt_reset(RoutePromptState *state) {
    state->step = -1;
    state->last = ROUTE_PROMPT_NONE;
}

static RoutePrompt prompt_for_distance(float distance_m, bool fast_road) {
    if (distance_m <= 100.0f) return ROUTE_PROMPT_100M;
    if (distance_m <= 300.0f) return ROUTE_PROMPT_300M;
    if (distance_m <= 700.0f) return ROUTE_PROMPT_700M;
    if (fast_road && distance_m <= 1000.0f) return ROUTE_PROMPT_1KM;
    if (fast_road && distance_m <= 2000.0f) return ROUTE_PROMPT_2KM;
    return ROUTE_PROMPT_NONE;
}

RoutePrompt route_prompt_update(RoutePromptState *state, int step, float distance_m, bool fast_road) {
    RoutePrompt now = prompt_for_distance(distance_m, fast_road);

    if (step != state->step) {
        /* A new step already inside a band is reported once, as that band. */
        state->step = step;
        state->last = now;
        return now;
    }

    if (now > state->last) {
        state->last = now;
        return now;
    }
    return ROUTE_PROMPT_NONE;
}
