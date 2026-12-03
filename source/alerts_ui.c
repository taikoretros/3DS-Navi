/*
 * alerts_ui.c  --  Alert banner, map icons, and running the feature on the 3DS.
 *
 * Drawing uses plain shapes and the text buffer from main.c, so it needs no
 * textures or sprite sheets, and reads the same on the street map and on
 * satellite imagery: everything sits on its own solid background.
 *
 * citro2d tests depth with "greater or equal" and writes it, so draw order alone
 * doesn't decide what's on top. Text from ui_text is at 0.92 and the night mode
 * overlay at 0.95. So all of this stays below 0.92, and has to be drawn before
 * that overlay, not after it, or the overlay's depth would hide it.
 *
 * The second half is the part that needs libctru, which alerts.c must not.
 */

#include "alerts_ui.h"
#include "ui_text.h"

#include <citro2d.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* Below the GPS marker, so that the car always stays visible. */
#define Z_ICON   0.66f
#define Z_BANNER 0.86f
#define Z_SHAPE  0.87f
#define Z_DETAIL 0.88f
#define Z_TOP    0.89f

#define ICON_MIN_ZOOM 12
#define ICON_MARGIN   12.0f

#define BANNER_W 236.0f
#define BANNER_H 42.0f

/* ---- text -------------------------------------------------------------- */

static void format_distance(char *out, size_t size, float metres, bool use_mph) {
    if (use_mph) {
        float feet = metres * 3.28084f;
        if (feet < 1000.0f) snprintf(out, size, "%d ft", ((int)(feet + 25.0f) / 50) * 50);
        else snprintf(out, size, "%.1f mi", (double)(metres / 1609.34f));
    } else if (metres < 950.0f) {
        snprintf(out, size, "%d m", ((int)(metres + 5.0f) / 10) * 10);
    } else {
        snprintf(out, size, "%.1f km", (double)(metres / 1000.0f));
    }
}

static int shown_limit(int limit_kmh, bool use_mph) {
    return use_mph ? (int)((float)limit_kmh * 0.621371f + 0.5f) : limit_kmh;
}

/* Text of this scale is about 30 x scale pixels tall, measured from the top. */
static void centred_text(float cx, float cy, float scale, u32 color, const char *text) {
    ui_text(cx, cy - 15.0f * scale, scale, color, C2D_AlignCenter, text);
}

/* ---- shapes ------------------------------------------------------------ */

static bool is_camera(int type) { return type == ALERT_CAMERA || type == ALERT_RED_LIGHT; }

/* A road sign's warning triangle, point up. */
static void draw_warning(float cx, float cy, float size, float z, u32 border, u32 fill) {
    float top = cy - size, bottom = cy + size * 0.8f, half = size * 1.05f;
    float t2 = size * 0.28f;

    C2D_DrawTriangle(cx, top, border, cx - half, bottom, border, cx + half, bottom, border, z);
    C2D_DrawTriangle(cx, top + t2 * 1.7f, fill, cx - half + t2 * 1.5f, bottom - t2 * 0.8f, fill,
                     cx + half - t2 * 1.5f, bottom - t2 * 0.8f, fill, z + 0.005f);
}

static void draw_camera_glyph(float cx, float cy, float size, float z, u32 body, u32 lens) {
    float w = size * 1.5f, h = size;

    C2D_DrawRectSolid(cx - w * 0.5f, cy - h * 0.5f, z, w, h, body);
    C2D_DrawRectSolid(cx - w * 0.2f, cy - h * 0.72f, z, w * 0.4f, h * 0.3f, body);
    C2D_DrawCircleSolid(cx, cy, z + 0.005f, h * 0.32f, lens);
}

/* One symbol for each type, roughly 2 x size across, on whatever is behind it. */
static void draw_glyph(int type, float cx, float cy, float size, float z) {
    const u32 white = C2D_Color32f(1.0f, 1.0f, 1.0f, 1.0f);
    const u32 ink = C2D_Color32f(0.08f, 0.08f, 0.10f, 1.0f);
    const u32 red = C2D_Color32f(0.85f, 0.10f, 0.12f, 1.0f);
    const u32 amber = C2D_Color32f(0.98f, 0.72f, 0.12f, 1.0f);

    switch (type) {
        case ALERT_CAMERA:
            draw_camera_glyph(cx, cy, size * 0.95f, z, white, red);
            break;
        case ALERT_RED_LIGHT:
            C2D_DrawRectSolid(cx - size * 0.45f, cy - size, z, size * 0.9f, size * 2.0f, ink);
            C2D_DrawCircleSolid(cx, cy - size * 0.5f, z + 0.005f, size * 0.32f, red);
            C2D_DrawCircleSolid(cx, cy + size * 0.1f, z + 0.005f, size * 0.26f, white);
            C2D_DrawCircleSolid(cx, cy + size * 0.62f, z + 0.005f, size * 0.26f, white);
            break;
        case ALERT_BUMP:
            draw_warning(cx, cy, size, z, red, white);
            /* The hump of the bump, on a road line. */
            C2D_DrawCircleSolid(cx, cy + size * 0.32f, z + 0.01f, size * 0.32f, ink);
            C2D_DrawRectSolid(cx - size * 0.62f, cy + size * 0.32f, z + 0.012f, size * 1.24f, size * 0.14f, ink);
            C2D_DrawRectSolid(cx - size * 0.62f, cy + size * 0.46f, z + 0.012f, size * 1.24f, size * 0.14f, white);
            break;
        case ALERT_RUMBLE:
            draw_warning(cx, cy, size, z, red, white);
            for (int i = 0; i < 3; i++) {
                C2D_DrawRectSolid(cx - size * 0.5f + (float)i * size * 0.4f, cy - size * 0.05f, z + 0.01f,
                                  size * 0.18f, size * 0.55f, ink);
            }
            break;
        case ALERT_SIGNAL:
            C2D_DrawRectSolid(cx - size * 0.45f, cy - size, z, size * 0.9f, size * 2.0f, ink);
            C2D_DrawCircleSolid(cx, cy - size * 0.5f, z + 0.005f, size * 0.26f, red);
            C2D_DrawCircleSolid(cx, cy + size * 0.1f, z + 0.005f, size * 0.26f, amber);
            C2D_DrawCircleSolid(cx, cy + size * 0.62f, z + 0.005f, size * 0.26f,
                                C2D_Color32f(0.2f, 0.75f, 0.3f, 1.0f));
            break;
        default:
            draw_warning(cx, cy, size, z, ink, amber);
            C2D_DrawRectSolid(cx - size * 0.09f, cy - size * 0.32f, z + 0.01f, size * 0.18f, size * 0.62f, ink);
            C2D_DrawRectSolid(cx - size * 0.09f, cy + size * 0.38f, z + 0.01f, size * 0.18f, size * 0.17f, ink);
            break;
    }
}

static u32 type_color(int type) {
    if (is_camera(type)) return C2D_Color32f(0.72f, 0.09f, 0.11f, 1.0f);
    if (type == ALERT_HAZARD) return C2D_Color32f(0.42f, 0.20f, 0.62f, 1.0f);
    if (type == ALERT_SIGNAL) return C2D_Color32f(0.16f, 0.22f, 0.30f, 1.0f);
    return C2D_Color32f(0.80f, 0.42f, 0.04f, 1.0f);
}

/* White disc, red ring, black number: what a limit looks like on the road. */
static void draw_sign(int value, float cx, float cy, float radius, float z, bool over) {
    char text[8];
    bool flash = over && (osGetTime() / 250) % 2 == 0;
    float scale = radius * (value >= 100 ? 0.033f : 0.05f);

    if (over) {
        C2D_DrawCircleSolid(cx, cy, z, radius + 3.0f,
                            flash ? C2D_Color32f(1.0f, 0.95f, 0.2f, 1.0f) : C2D_Color32f(1.0f, 0.2f, 0.15f, 1.0f));
    }
    C2D_DrawCircleSolid(cx, cy, z + 0.002f, radius, C2D_Color32f(0.82f, 0.08f, 0.10f, 1.0f));
    C2D_DrawCircleSolid(cx, cy, z + 0.004f, radius * 0.76f, C2D_Color32f(1.0f, 1.0f, 1.0f, 1.0f));

    snprintf(text, sizeof(text), "%d", value);
    centred_text(cx, cy, scale, C2D_Color32f(0.05f, 0.05f, 0.07f, 1.0f), text);
}

/* ---- public drawing ---------------------------------------------------- */

void alerts_ui_draw_icons(const AlertsResult *r, double center_lat, double center_lon, int zoom,
                          float rotation_deg, int screen_w, int screen_h) {
    if (!r || r->upcoming_count == 0 || zoom < ICON_MIN_ZOOM || zoom > 22) return;

    /* A straight scale from the map centre, rather than the full Mercator sum per
     * icon each frame. All of these are within a mile or so. */
    double world = 256.0 * (double)(1 << zoom);
    float px_per_e5_lon = (float)(world / 36000000.0);
    float px_per_e5_lat = (float)(world / 36000000.0 / cos(center_lat * M_PI / 180.0));
    int32_t center_lat_e5 = (int32_t)floor(center_lat * 100000.0 + 0.5);
    int32_t center_lon_e5 = (int32_t)floor(center_lon * 100000.0 + 0.5);

    float a = -rotation_deg * (float)M_PI / 180.0f;
    float sin_a = sinf(a), cos_a = cosf(a);
    float half_w = (float)screen_w * 0.5f, half_h = (float)screen_h * 0.5f;

    for (int i = 0; i < r->upcoming_count; i++) {
        const AlertIcon *icon = &r->upcoming[i];
        float dx = (float)(icon->lon_e5 - center_lon_e5) * px_per_e5_lon;
        float dy = -(float)(icon->lat_e5 - center_lat_e5) * px_per_e5_lat;
        float x = half_w + dx * cos_a - dy * sin_a;
        float y = half_h + dx * sin_a + dy * cos_a;

        if (x < -ICON_MARGIN || x > (float)screen_w + ICON_MARGIN ||
            y < -ICON_MARGIN || y > (float)screen_h + ICON_MARGIN) {
            continue;
        }

        if (icon->ahead) {
            C2D_DrawCircleSolid(x, y, Z_ICON, 11.0f, C2D_Color32f(1.0f, 1.0f, 1.0f, 0.95f));
            C2D_DrawCircleSolid(x, y, Z_ICON + 0.002f, 9.5f, type_color(icon->type));
            draw_glyph(icon->type, x, y, 6.0f, Z_ICON + 0.004f);
        } else {
            /* Not on this road, or facing the other way: there, but not for us. */
            C2D_DrawCircleSolid(x, y, Z_ICON, 5.5f, C2D_Color32f(1.0f, 1.0f, 1.0f, 0.75f));
            C2D_DrawCircleSolid(x, y, Z_ICON + 0.002f, 4.0f,
                                is_camera(icon->type) ? C2D_Color32f(0.60f, 0.25f, 0.27f, 0.85f)
                                                      : C2D_Color32f(0.62f, 0.50f, 0.25f, 0.85f));
        }
    }
}

void alerts_ui_draw_banner(const AlertsResult *r, bool use_mph, float x, float y) {
    if (!r || !r->live || r->active.type == ALERT_NONE) return;

    const u32 white = C2D_Color32f(1.0f, 1.0f, 1.0f, 1.0f);
    const AlertHit *hit = &r->active;
    char distance[24];

    /* A thin white edge keeps it apart from satellite imagery of any colour. */
    C2D_DrawRectSolid(x - 1.0f, y - 1.0f, Z_BANNER, BANNER_W + 2.0f, BANNER_H + 2.0f, white);
    C2D_DrawRectSolid(x, y, Z_BANNER + 0.002f, BANNER_W, BANNER_H, type_color(hit->type));

    draw_glyph(hit->type, x + 22.0f, y + 21.0f, 13.0f, Z_SHAPE);

    format_distance(distance, sizeof(distance), hit->distance_m, use_mph);
    ui_text(x + 46.0f, y + 2.0f, 0.70f, white, 0, distance);
    ui_text(x + 46.0f, y + 25.0f, 0.42f, white, 0, alerts_type_name((AlertType)hit->type));

    if (is_camera(hit->type) && hit->limit_kmh > 0) {
        draw_sign(shown_limit(hit->limit_kmh, use_mph), x + BANNER_W - 22.0f, y + 21.0f, 17.0f,
                  Z_DETAIL, r->over_limit);
    }
}

void alerts_ui_draw_limit_sign(const AlertsResult *r, bool use_mph, float cx, float cy, float radius) {
    if (!r || !r->live || r->limit_kmh <= 0) return;
    draw_sign(shown_limit(r->limit_kmh, use_mph), cx, cy, radius, Z_DETAIL, r->over_limit);
}

void alerts_ui_draw_compact(const AlertsResult *r, bool use_mph, float x, float y, float w, float h) {
    if (!r || !r->live) return;

    const u32 white = C2D_Color32f(1.0f, 1.0f, 1.0f, 1.0f);
    const AlertHit *hit = r->active.type != ALERT_NONE ? &r->active : &r->next;
    float cy = y + h * 0.5f;
    float radius = h * 0.5f - 3.0f;
    float text_x = x + 4.0f;
    char line[24];

    C2D_DrawRectSolid(x, y, Z_BANNER, w, h,
                      r->active.type != ALERT_NONE ? type_color(r->active.type)
                                                   : C2D_Color32f(0.11f, 0.14f, 0.18f, 1.0f));

    if (r->limit_kmh > 0) {
        draw_sign(shown_limit(r->limit_kmh, use_mph), x + radius + 4.0f, cy, radius, Z_DETAIL, r->over_limit);
        text_x += radius * 2.0f + 6.0f;
    }

    if (hit->type != ALERT_NONE) {
        draw_glyph(hit->type, text_x + 10.0f, cy, 9.0f, Z_SHAPE);
        format_distance(line, sizeof(line), hit->distance_m, use_mph);
        ui_text(text_x + 24.0f, cy - 9.0f, 0.56f, white, 0, line);
    } else if (r->over_limit) {
        snprintf(line, sizeof(line), "+%d", shown_limit(r->over_by_kmh, use_mph));
        ui_text(text_x + 4.0f, cy - 9.0f, 0.56f, C2D_Color32f(1.0f, 0.75f, 0.70f, 1.0f), 0, line);
    }
}

#define MARK_BUTTON_W 60.0f
#define MARK_BUTTON_H 36.0f

void alerts_ui_draw_mark_button(float x, float y, bool just_saved) {
    C2D_DrawRectSolid(x, y, Z_BANNER, MARK_BUTTON_W, MARK_BUTTON_H,
                      just_saved ? C2D_Color32f(0.16f, 0.52f, 0.30f, 1.0f) : C2D_Color32f(0.42f, 0.20f, 0.62f, 1.0f));
    if (!just_saved) draw_glyph(ALERT_HAZARD, x + 13.0f, y + 18.0f, 8.0f, Z_SHAPE);
    ui_text(just_saved ? x + 30.0f : x + 40.0f, y + 11.0f, 0.42f, C2D_Color32f(1.0f, 1.0f, 1.0f, 1.0f),
            C2D_AlignCenter, just_saved ? "Saved" : "Mark");
}

bool alerts_ui_mark_button_hit(float x, float y, int touch_x, int touch_y) {
    return (float)touch_x >= x && (float)touch_x < x + MARK_BUTTON_W &&
           (float)touch_y >= y && (float)touch_y < y + MARK_BUTTON_H;
}

/* ---- running the feature on the console -------------------------------- */

#ifdef __3DS__

#include <3ds.h>
#include <curl/curl.h>
#include <stdlib.h>
#include <time.h>
#include "beep.h"
#include "logging.h"
#include "network.h"

#define OVERPASS_CONFIG_FILE "sdmc:/3ds_google_maps/overpass.cfg"

/* overpass-api.de refuses TLS 1.2, which is all mbedTLS 2.28 has, so it's plain
 * HTTP there. Tested with mbedTLS itself on 2026-11-01. These two mirrors do take
 * TLS 1.2. A position in a query to any of them says roughly where the car is. */
static const char *const g_default_endpoints[] = {
    "http://overpass-api.de/api/interpreter",
    "https://overpass.private.coffee/api/interpreter",
    "https://overpass.kumi.systems/api/interpreter",
};
#define ENDPOINT_COUNT 3

#define FETCH_STACK_SIZE (128 * 1024)
#define FETCH_THREAD_PRIO 0x3B
#define FETCH_EXIT_WAIT_NS 5000000000ULL
#define FETCH_MAX_POINTS 4000
#define FETCH_MAX_SEGMENTS 60000
#define FETCH_TIMEOUT_S 90L
#define FETCH_AUTO_RADIUS_KM 15.0f
#define FETCH_ROUTE_PAD_KM 2.0f

static AlertsEngine *g_engine = NULL;
static AlertsPack *g_base_pack = NULL;
static AlertsPack *g_area_pack = NULL;
static bool g_auto_update = true;
static char g_status[48] = "No alert data yet";

static Thread g_fetch_thread = NULL;
static volatile bool g_fetch_done = false;
static volatile bool g_fetch_ok = false;
static volatile bool g_fetch_stop = false;
static char g_query[8192];
static AlertsBox g_fetch_coverage;
static char g_custom_endpoint[128] = {0};
static u64 g_last_try_ms = 0;
static int g_failures = 0;

static void update_status(void) {
    unsigned points = 0;
    if (g_base_pack) points += alerts_pack_info(g_base_pack)->point_count;
    if (g_area_pack) points += alerts_pack_info(g_area_pack)->point_count;

    if (g_base_pack || g_area_pack) snprintf(g_status, sizeof(g_status), "Alerts: %u points", points);
    else snprintf(g_status, sizeof(g_status), "No alert data yet");
}

static AlertsPack *open_pack(const char *path) {
    AlertsPack *pack = NULL;
    AlertsError err = alerts_pack_open_file(&pack, path);

    if (err == ALERTS_OK) {
        const AlertsPackInfo *info = alerts_pack_info(pack);
        log_write("[ALERTS] %s: %lu points, %lu road segments, %lu bytes, %s\n", path,
                  (unsigned long)info->point_count, (unsigned long)info->seg_count,
                  (unsigned long)info->file_size, info->source);
    } else if (err != ALERTS_ERR_IO) {
        log_write("[ALERTS] %s refused: %s\n", path, alerts_error_text(err));
    }
    return pack;
}

void alerts_app_init(void) {
    if (g_engine) return;

    g_engine = alerts_engine_new();
    if (!g_engine) {
        log_write("[ALERTS] out of memory\n");
        return;
    }

    FILE *cfg = fopen(OVERPASS_CONFIG_FILE, "r");
    if (cfg) {
        if (fgets(g_custom_endpoint, sizeof(g_custom_endpoint), cfg)) {
            g_custom_endpoint[strcspn(g_custom_endpoint, " \t\r\n")] = '\0';
        }
        fclose(cfg);
    }

    g_base_pack = open_pack(ALERTS_PACK_PATH);
    g_area_pack = open_pack(ALERTS_AREA_PATH);
    alerts_engine_set_pack(g_engine, 0, g_base_pack);
    alerts_engine_set_pack(g_engine, 1, g_area_pack);

    int marks = alerts_marks_load(g_engine, ALERTS_MARKS_PATH);
    if (marks > 0) log_write("[ALERTS] %d personal marks\n", marks);

    update_status();
    beep_init();
}

void alerts_app_exit(void) {
    g_fetch_stop = true;
    if (g_fetch_thread) {
        if (R_SUCCEEDED(threadJoin(g_fetch_thread, FETCH_EXIT_WAIT_NS))) threadFree(g_fetch_thread);
        g_fetch_thread = NULL;
    }

    beep_exit();

    alerts_engine_free(g_engine);
    alerts_pack_close(g_base_pack);
    alerts_pack_close(g_area_pack);
    g_engine = NULL;
    g_base_pack = NULL;
    g_area_pack = NULL;
}

/* The reply goes straight into the scanner as it arrives. It's never all in
 * memory at once, which download_url would need, and download_url's 15 second
 * limit is too short for a busy Overpass server. */
static size_t fetch_write(char *data, size_t size, size_t nmemb, void *userdata) {
    size_t bytes = size * nmemb;
    if (g_fetch_stop) return 0;
    return alerts_scanner_feed((AlertsScanner *)userdata, data, bytes) ? bytes : 0;
}

static int fetch_progress(void *userdata, curl_off_t dl_total, curl_off_t dl_now,
                          curl_off_t ul_total, curl_off_t ul_now) {
    (void)userdata; (void)dl_total; (void)dl_now; (void)ul_total; (void)ul_now;
    return g_fetch_stop ? 1 : 0;
}

/* One attempt at one server, into a fresh builder: a half read reply must leave
 * nothing behind. */
static bool fetch_from(const char *endpoint) {
    AlertsBuilder *builder = alerts_builder_new(FETCH_MAX_POINTS, FETCH_MAX_SEGMENTS);
    AlertsScanner *scanner = builder ? alerts_scanner_new(builder, false) : NULL;
    CURL *curl = scanner ? curl_easy_init() : NULL;
    bool ok = false;

    if (curl) {
        long status = 0;

        curl_easy_setopt(curl, CURLOPT_URL, endpoint);
        curl_easy_setopt(curl, CURLOPT_POSTFIELDS, g_query);
        curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, fetch_write);
        curl_easy_setopt(curl, CURLOPT_WRITEDATA, scanner);
        curl_easy_setopt(curl, CURLOPT_XFERINFOFUNCTION, fetch_progress);
        curl_easy_setopt(curl, CURLOPT_NOPROGRESS, 0L);
        curl_easy_setopt(curl, CURLOPT_USERAGENT, APP_USER_AGENT_ALERTS);
        curl_easy_setopt(curl, CURLOPT_TIMEOUT, FETCH_TIMEOUT_S);
        curl_easy_setopt(curl, CURLOPT_CONNECTTIMEOUT, 15L);
        curl_easy_setopt(curl, CURLOPT_SSL_VERIFYPEER, 0L);
        curl_easy_setopt(curl, CURLOPT_SSL_VERIFYHOST, 0L);
        curl_easy_setopt(curl, CURLOPT_BUFFERSIZE, 16384L);
        curl_easy_setopt(curl, CURLOPT_ACCEPT_ENCODING, "");

        CURLcode res = curl_easy_perform(curl);
        curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &status);
        curl_easy_cleanup(curl);

        ok = res == CURLE_OK && status == 200 && alerts_scanner_finish(scanner);
        log_write("[ALERTS] %s: %s, HTTP %ld, %d elements\n", endpoint,
                  curl_easy_strerror(res), status, alerts_scanner_elements(scanner));
    }

    alerts_scanner_free(scanner);

    if (ok) {
        /* Written beside the live pack. The main thread swaps it in when it's whole. */
        FILE *f = fopen(ALERTS_AREA_TMP, "wb+");
        ok = f != NULL;
        if (ok) {
            ok = alerts_builder_write(builder, f, &g_fetch_coverage, (uint32_t)time(NULL));
            if (fclose(f) != 0) ok = false;
            log_write("[ALERTS] built %d points, %d road segments, %d dropped\n",
                      alerts_builder_points(builder), alerts_builder_segments(builder),
                      alerts_builder_dropped(builder));
        }
        if (!ok) remove(ALERTS_AREA_TMP);
    }

    alerts_builder_free(builder);
    return ok;
}

static void fetch_thread(void *arg) {
    (void)arg;

    bool ok = g_custom_endpoint[0] && fetch_from(g_custom_endpoint);
    for (int i = 0; i < ENDPOINT_COUNT && !ok && !g_fetch_stop; i++) {
        ok = fetch_from(g_default_endpoints[i]);
    }

    g_fetch_ok = ok;
    g_fetch_done = true;
}

static bool start_fetch(const AlertsBox *boxes, int count) {
    if (g_fetch_thread || !g_engine || count <= 0 || !is_connected()) return false;
    if (!alerts_build_query(g_query, sizeof(g_query), boxes, count, false)) return false;

    /* Only the nearest box counts as coverage. It keeps the rule simple: leaving
     * it fetches again, from wherever the car has got to by then. */
    g_fetch_coverage = boxes[0];
    g_last_try_ms = osGetTime();
    g_fetch_stop = false;
    g_fetch_done = false;
    g_fetch_ok = false;

    g_fetch_thread = threadCreate(fetch_thread, NULL, FETCH_STACK_SIZE, FETCH_THREAD_PRIO, -2, false);
    return g_fetch_thread != NULL;
}

bool alerts_app_fetch_area(double lat, double lon, float radius_km) {
    double dlat = (double)radius_km / 111.0;
    double dlon = dlat / cos(lat * M_PI / 180.0);
    AlertsBox box = { lat - dlat, lon - dlon, lat + dlat, lon + dlon };
    return start_fetch(&box, 1);
}

bool alerts_app_fetch_route(const Route *route, float progress_m) {
    AlertsBox boxes[ALERTS_MAX_BOXES];
    int count = alerts_route_boxes(route, progress_m, FETCH_ROUTE_PAD_KM, boxes, ALERTS_MAX_BOXES);
    return start_fetch(boxes, count);
}

void alerts_app_set_auto_update(bool enabled) { g_auto_update = enabled; }

void alerts_app_on_fix(const AlertsInput *in, const Route *route, const NavState *nav) {
    if (!g_engine || !in) return;

    const AlertsResult *r = alerts_engine_update(g_engine, in, route, nav);

    if (r->fired_now) {
        if (r->fired_type == ALERT_CAMERA || r->fired_type == ALERT_RED_LIGHT) beep_play(BEEP_CAMERA);
        else beep_play(BEEP_BUMP);
    } else if (r->over_limit_edge) {
        beep_play(BEEP_OVERSPEED);
    }

    if (g_auto_update && !g_fetch_thread && is_connected() &&
        alerts_refresh_due(g_base_pack ? alerts_pack_info(g_base_pack) : NULL,
                           g_area_pack ? alerts_pack_info(g_area_pack) : NULL,
                           in->lat, in->lon, (uint32_t)time(NULL), osGetTime(), g_last_try_ms, g_failures)) {
        bool on_route = route && nav && nav->active && !nav->off_route;
        if (on_route) alerts_app_fetch_route(route, nav->progress_m);
        else alerts_app_fetch_area(in->lat, in->lon, FETCH_AUTO_RADIUS_KM);
    }
}

/* A file can't be replaced while it's open, so this happens here, between uses,
 * rather than on the fetch thread. */
static void swap_in_area_pack(void) {
    alerts_engine_set_pack(g_engine, 1, NULL);
    alerts_pack_close(g_area_pack);
    g_area_pack = NULL;

    remove(ALERTS_AREA_PATH);
    if (rename(ALERTS_AREA_TMP, ALERTS_AREA_PATH) != 0) {
        log_write("[ALERTS] couldn't move the new area pack into place\n");
        remove(ALERTS_AREA_TMP);
    }

    g_area_pack = open_pack(ALERTS_AREA_PATH);
    alerts_engine_set_pack(g_engine, 1, g_area_pack);
    update_status();
}

AlertsFetchState alerts_app_tick(uint64_t now_ms) {
    if (!g_engine) return ALERTS_FETCH_IDLE;

    alerts_engine_tick(g_engine, now_ms);

    if (!g_fetch_thread) return ALERTS_FETCH_IDLE;
    if (!g_fetch_done) return ALERTS_FETCH_BUSY;

    threadJoin(g_fetch_thread, U64_MAX);
    threadFree(g_fetch_thread);
    g_fetch_thread = NULL;

    if (!g_fetch_ok) {
        g_failures++;
        return ALERTS_FETCH_FAILED;
    }

    g_failures = 0;
    swap_in_area_pack();
    return ALERTS_FETCH_DONE;
}

const AlertsResult *alerts_app_result(void) { return alerts_engine_result(g_engine); }
AlertsEngine *alerts_app_engine(void) { return g_engine; }

bool alerts_app_mark(double lat, double lon, float heading_deg, bool has_heading) {
    return alerts_mark_add(g_engine, ALERTS_MARKS_PATH, lat, lon, ALERT_HAZARD, heading_deg, has_heading);
}

int alerts_app_unmark(double lat, double lon) {
    return alerts_mark_remove_near(g_engine, ALERTS_MARKS_PATH, lat, lon, 50.0f);
}

const char *alerts_app_status(void) { return g_status; }

#endif /* __3DS__ */
