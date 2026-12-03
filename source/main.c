#include <3ds.h>
#include <citro2d.h>
#include <citro3d.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <ctype.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include "map_tiles.h"
#include "network.h"
#include "gps.h"
#include "logging.h"
#include "stb_image.h"
#include "qrcode.h"
#include "nav.h"
#include "speedo.h"
#include "speedo_ui.h"
#include "ui_text.h"
#include "app_settings.h"
#include "map3d.h"
#include "voice.h"
#include "nav_guidance.h"
#include "en_vpk.h"
#include "ja_vpk.h"
#include "speedo_render.h"
#include "map_birdseye.h"
#include "navi_retro.h"
#include "alerts.h"
#include "alerts_ui.h"
#include "skin.h"
#include "beep.h"
#include "alerts_pack_bin.h"
#include "perf.h" // PERF

#define SCREEN_WIDTH_TOP    400
#define SCREEN_HEIGHT_TOP   240
#define SCREEN_WIDTH_BOTTOM 320
#define SCREEN_HEIGHT_BOTTOM 240

#define TILE_SIZE 256

// While nothing on screen is changing, redraw this often instead of every frame.
#define IDLE_REDRAW_MS 250
#define IDLE_AFTER_INPUT_MS 400
#define RETRO_FRAME_MS 33  // 3D navigation view: about 30 fps
#define CAMERA_SETTLED_DEG 0.0000001

// How old a fix can be before the marker shows it as out of date.
#define GPS_MARKER_STALE_MS 5000

// Half the diagonal of the top screen, rounded up: the area a rotated map has to
// cover so the corners of the screen never show a gap.
#define ROTATED_VIEW_SIZE 468

// Zoom used when the map starts following the GPS. Street level.
#define FOLLOW_ZOOM 16

#define SETTINGS_FILE "sdmc:/3ds_google_maps/settings.cfg"
#define SETTINGS_SAVE_INTERVAL_MS 120000

// Messages (set_status_message) stay on the top screen this long.
#define STATUS_MS 3000

// Search results near this far from the map centre are preferred, not required.
#define SEARCH_BIAS_DEGREES 1.0

// Tap target for marking a hazard, top right of the main panel.
#define MARK_BUTTON_X 252
#define MARK_BUTTON_Y 4

// Zoom strip rectangles: the head unit's, and the one that fits between the Japanese
// cruise panel and its buttons.
#define HEAD_ZOOM_X 298
#define HEAD_ZOOM_Y 46
#define HEAD_ZOOM_W 20
#define HEAD_ZOOM_H 140
#define NAVI_ZOOM_X 298
#define NAVI_ZOOM_Y 106
#define NAVI_ZOOM_W 20
#define NAVI_ZOOM_H 78

void zoom_in(void);
void zoom_out(void);

// A touch inside the strip is ours: "+" zooms in, "-" zooms out, the middle does nothing.
static bool zoom_strip_touched(int px, int py, int x, int y, int w, int h) {
    if (px < x || px >= x + w || py < y || py >= y + h) return false;
    int d = skin_zoom_strip_hit((float)x, (float)y, (float)w, (float)h, px, py);
    if (d > 0) zoom_in();
    else if (d < 0) zoom_out();
    return true;
}


// Result list on the bottom screen.
#define PICK_MAX 5
#define PICK_ROW_TOP 40
#define PICK_ROW_HEIGHT 38
#define PICK_VISIBLE 5   /* rows that fit under the title */

/* The app version, shown in About. The Makefile sets it. */
#ifndef APP_VERSION
#define APP_VERSION "1.0.0"
#endif

typedef struct {
    double lat;
    double lon;
    int zoom;
    int offset_x;
    int offset_y;
    bool dragging;
    int drag_start_x;
    int drag_start_y;
    bool gps_tracking;  // Follow GPS position
} MapState;

typedef struct {
    double lat;
    double lon;
    char name[96];
} RecentPlace;

typedef enum {
    TOUCH_ACTION_NONE = 0,
    TOUCH_ACTION_NAVIGATE,
    TOUCH_ACTION_SPEEDO,
    TOUCH_ACTION_PHONE,
    TOUCH_ACTION_MORE,
    TOUCH_ACTION_HEADING,  // quick row: heading up / north up
    TOUCH_ACTION_NIGHT,    // quick row: Night mode
    TOUCH_ACTION_ALERTS,   // quick row: road alerts on / off
    TOUCH_ACTION_ZOOM_OUT,
    TOUCH_ACTION_ZOOM_IN
} TouchAction;

typedef enum {
    APP_SCREEN_MAIN = 0,
    APP_SCREEN_SETTINGS,
    APP_SCREEN_SPEEDO,
    APP_SCREEN_PAIR,
    APP_SCREEN_PICK,
    APP_SCREEN_ABOUT,
} AppScreenMode;

typedef enum {
    SETTINGS_TAB_DISPLAY = 0,
    SETTINGS_TAB_VOICE,
    SETTINGS_TAB_GPS,
    SETTINGS_TAB_COUNT
} SettingsTab;

typedef enum {
    SETTINGS_HIT_NONE = 0,
    SETTINGS_HIT_CLOSE,
    SETTINGS_HIT_TAB_DISPLAY,
    SETTINGS_HIT_TAB_VOICE,
    SETTINGS_HIT_TAB_GPS,
    SETTINGS_HIT_ABOUT,
    /* Display tab */
    SETTINGS_HIT_NAVI_VIEW,
    SETTINGS_HIT_ALERTS,
    SETTINGS_HIT_SD_CACHE,
    SETTINGS_HIT_CLEAR_CACHE,
    SETTINGS_HIT_DOWNLOAD_REGION,
    /* Voice tab */
    SETTINGS_HIT_VOICE_CYCLE,
    SETTINGS_HIT_VOICE_TEST,
    /* GPS tab */
    SETTINGS_HIT_GPS_MODE_CLIENT,
    SETTINGS_HIT_GPS_MODE_SERVER,
    SETTINGS_HIT_GPS_MODE_SIM,
    SETTINGS_HIT_GPS_START_STOP,
} SettingsHitTarget;

/* Destination list (Navigate): rows of saved places, or the search results. */
typedef enum {
    PICK_SEARCH = 0,   /* results of a search */
    PICK_SAVED,        /* "Type an address", favorites, recents, manage favorites */
} PickSource;

/* About text: embedded from assets/ABOUT.txt (source/about_text.s), laid out when the
 * screen opens (see the About section). */
extern const char about_text_start[];
extern const char about_text_end[];

#define MAX_RECENTS 10
#define MAX_FAVORITES 16
#define FAVORITES_FILE "sdmc:/3ds_google_maps/favorites.txt"

static MapState map_state;
static C3D_RenderTarget* top_screen;
static C3D_RenderTarget* bottom_screen;
static C2D_TextBuf g_ui_text_buf;
static PrintConsole g_modal_console;
static bool g_should_exit = false;
static u64 g_last_interaction_ms = 0;
static RecentPlace g_recents[MAX_RECENTS];
static int g_recent_count = 0;
static RecentPlace g_favorites[MAX_FAVORITES];
static int g_favorite_count = 0;
static char g_last_place_name[96] = {0};
static u64 g_last_place_ms = 0;
static char g_status_message[96] = {0};
static u64 g_status_message_ms = 0;
static bool g_retro_nav = false;
static bool g_head_unit_open = false;   // Menu pressed during a route: show the four tiles
static bool g_birdseye_ok = false;
static bool g_map3d_tried = false;   // map3d_init attempted once this run
static GuideState g_voice_guide;
static float g_retro_heading = 0.0f;
static NaviInfo g_navi;
static bool g_alerts_on = true;
static u64 g_marked_ms = 0;
static u32 g_fps = 0;
static u64 g_fps_last_ms = 0;
static u32 g_fps_frames = 0;
// Off by default: OSM's tile policy counts any fetch ahead of what the user is
// viewing as bulk downloading. network_prefetch_allowed() enforces that for OSM.
static int g_prefetch_ring = 0;            // 0 disables prefetch
static int g_prefetch_every_n_frames = 1;  // 1 = every frame, 2 = every other frame, etc.

static bool g_night_mode = false;
static AppScreenMode g_screen_mode = APP_SCREEN_MAIN;
static SettingsTab g_settings_tab = SETTINGS_TAB_DISPLAY;
static SettingsHitTarget g_last_settings_hit = SETTINGS_HIT_NONE;
static u64 g_last_settings_hit_ms = 0;
static PickSource g_pick_source = PICK_SEARCH;
static int g_pick_scroll = 0;             /* first visible row of the destination list */
static int g_about_page = 0;               /* About: 0 the text, 1 the credits */
static bool g_status_bar_shown = false;   /* the top-screen message bar was drawn last frame */

static uint8_t g_qr_modules[QR_MAX_MODULES * QR_MAX_MODULES];
static int g_qr_size = 0;
static bool g_qr_valid = false;
static bool g_pair_help = false;   /* pairing screen: instructions and URL shown */

typedef struct {
    bool active;
    C2D_Image image;
    int tex_w;
    int tex_h;
    int img_w;
    int img_h;
    double center_lat;
    double center_lon;
    float yaw_deg;
    float pitch_deg;
    u64 last_ms;
} PanoState;

static PanoState g_pano = {0};

// Smooth camera state.
static double g_target_lat = 0.0;
static double g_target_lon = 0.0;
static int g_target_zoom = 0;
static u64 g_last_zoom_step_ms = 0;

static Speedo g_speedo;
static bool g_use_mph = false;   // km/h only; kept so older call sites compile
static int  g_speedo_smoothing = 1;
static int  g_voice_lang = 0;
static bool g_map3d = false;
static u32 g_last_fix_seq = 0;
static bool g_followed_first_fix = false;
static bool g_gps_autostarted = false;
static bool g_route_waiting = false;
static u64 g_settings_saved_ms = 0;
static bool g_heading_up = false;
static u64 g_last_draw_ms = 0;

static TouchAction g_last_touch_action = TOUCH_ACTION_NONE;
static u64 g_last_touch_action_ms = 0;
static int g_console_ui_depth = 0;
static u64 g_last_dpad_pan_ms = 0;

// Function prototypes
void init_graphics(void);
void cleanup_graphics(void);
void update_input(void);
void render_map(void);
void handle_touch_input(touchPosition* touch);
void zoom_in(void);
void zoom_out(void);
void pan_map(int dx, int dy);

static bool url_encode_component(const char* input, char* output, size_t output_size);
typedef struct {
    double lat;
    double lon;
    char name[96];
} GeocodeResult;

// FIX: drops bytes that do not form whole UTF-8 characters. Names are cut at a
// byte count, so a truncated Arabic name can end in a lead byte.
static void utf8_clean(char* s) {
    unsigned char* r = (unsigned char*)s;
    unsigned char* w = (unsigned char*)s;
    while (*r) {
        unsigned char c = *r;
        size_t len = c < 0x80 ? 1 : (c >= 0xC2 && c <= 0xDF) ? 2 : (c >= 0xE0 && c <= 0xEF) ? 3 :
                     (c >= 0xF0 && c <= 0xF4) ? 4 : 0;
        bool ok = len > 0;
        for (size_t i = 1; ok && i < len; i++) ok = ((r[i] & 0xC0) == 0x80);
        if (ok) {
            for (size_t i = 0; i < len; i++) *w++ = r[i];
            r += len;
        } else {
            r++;
        }
    }
    *w = '\0';
}

static const char* skip_ws(const char* p, const char* end);
static bool extract_json_string_field(const char* start, const char* end, const char* key, char* out, size_t out_size);
static int parse_geocode_results_json(const char* json, u32 json_size, GeocodeResult* out_results, int max_results);
static bool parse_reverse_geocode_json(const char* json, u32 json_size, GeocodeResult* out_result);
static void open_reverse_geocode_center(void);
static void open_menu(void);
static void close_menu(const char* status_message);
static void open_destination_list(void);
static void route_keyboard(void);
static void render_about_panel(void);
static void update_about_input(u32 kDown, u32 kHeld, const touchPosition* touch);
static void render_about_top(void);
static void about_open(void);
static void draw_status_top(void);
static void open_favorites(void);
static void open_cache_stats(void);

// Results waiting for the user to choose one.
static GeocodeResult g_pick_results[PICK_MAX];
static int g_pick_count = 0;
static bool g_pick_for_route = false;
static void open_route_to_address(void);
static void route_search_query(const char* query);
#ifdef EMU_SCRIPT_SEARCH
static void address_search_query(const char* query);
#endif
#ifdef EMU_SCRIPT_SEARCH
bool emu_search_take(const char** query, bool* for_route);  // tests/emu/emu_script.c
#endif
static int geocode_search(const char* query, double lat, double lon, GeocodeResult* results, int max_results);
static int geocode_search_ui(const char* query);
static void show_results(int count, bool for_route);
static void render_pick_panel(void);
static void update_pick_input(u32 kDown, const touchPosition* touch);
static void start_route_to(const GeocodeResult* dest);
static void save_settings(void);
static void update_retro(float dt_s);
static bool map3d_active(void);
static void speak_guidance(void);
static void speak_status(void);
static void speak_repeat(void);
static void install_voice_packs(void);
static bool phone_linked(void);
static void apply_alerts_setting(void);
static void install_alerts_pack(void);
static void render_route_overlay(double center_lat, double center_lon, int zoom, int screen_width, int screen_height);
static void render_gps_marker(double center_lat, double center_lon, int zoom, int screen_width, int screen_height);
static void render_nav_banner(void);
static void render_attribution(void);
static void render_speedo_screens(void);
static void update_speedo_input(u32 kDown, const touchPosition* touch);
static void poll_gps_and_nav(void);
static bool view_is_settled(u64 now_ms);
static void start_gps_from_ui(void);
static void open_phone_pairing(void);
static void render_pair_panel(void);
static void update_pair_input(u32 kDown, const touchPosition* touch);
static void follow_gps(void);
static void format_distance(char* out, size_t out_size, float metres);
static void open_panorama_at_center(void);
static void render_panorama(void);
static void update_panorama_input(void);
static void jump_to_location(double lat, double lon);
static bool favorites_load(void);
static bool favorites_save(void);
static void add_favorite(const char* name, double lat, double lon);
static void set_last_place_name(const char* name);
static void set_status_message(const char* message);
static void begin_bottom_console_ui(void);
static void end_bottom_console_ui(const char* status_message);
static TouchAction get_touch_action(const touchPosition* touch);
static bool handle_touch_button_action(TouchAction action);
static int circle_pad_axis_to_pan(int axis);
static void draw_ui_text(float x, float y, float scale_x, float scale_y, u32 color, u32 flags, const char* text);
static void render_bottom_panel(void);
static void render_settings_panel(void);
static void render_qr_top_screen(void);
static void draw_zoom_strip(float x, float y, float w, float h);
static SettingsHitTarget get_settings_hit(const touchPosition* touch);
static void apply_settings_hit(SettingsHitTarget hit);
static bool point_in_rect(int px, int py, int x, int y, int w, int h);
static bool is_recent_settings_hit(SettingsHitTarget hit, u64 now_ms);
static void open_offline_download(void);

static void ensure_app_data_dir(void) {
    mkdir("sdmc:/3ds_google_maps", 0777);
}

static void set_status_message(const char* message) {
    if (!message) message = "";
    strncpy(g_status_message, message, sizeof(g_status_message) - 1);
    g_status_message[sizeof(g_status_message) - 1] = 0;
    g_status_message_ms = osGetTime();
}

static int circle_pad_axis_to_pan(int axis) {
    const int deadzone = 20;
    const int max_speed = 10;

    if (axis > -deadzone && axis < deadzone) {
        return 0;
    }

    if (axis > 0) {
        axis -= deadzone;
    } else {
        axis += deadzone;
    }

    axis /= 10;
    if (axis > max_speed) return max_speed;
    if (axis < -max_speed) return -max_speed;
    return axis;
}

static bool point_in_rect(int px, int py, int x, int y, int w, int h) {
    return px >= x && px < (x + w) && py >= y && py < (y + h);
}

static bool is_recent_settings_hit(SettingsHitTarget hit, u64 now_ms) {
    return g_last_settings_hit == hit && (now_ms - g_last_settings_hit_ms) < 180;
}

static void close_menu(const char* status_message) {
    g_screen_mode = APP_SCREEN_MAIN;
    g_last_settings_hit = SETTINGS_HIT_NONE;
    g_last_settings_hit_ms = 0;
    if (status_message && status_message[0]) {
        set_status_message(status_message);
    }
}

static void begin_bottom_console_ui(void) {
    if (g_console_ui_depth == 0) {
        consoleInit(GFX_TOP, &g_modal_console);
    }
    g_console_ui_depth++;
    consoleSelect(&g_modal_console);
    consoleClear();
}

static void end_bottom_console_ui(const char* status_message) {
    u16 fb_width = 0;
    u16 fb_height = 0;
    u8* fb = NULL;

    if (g_console_ui_depth <= 0) return;

    g_console_ui_depth--;
    if (g_console_ui_depth == 0) {
        consoleClear();

        gfxSetScreenFormat(GFX_TOP, GSP_BGR8_OES);
        gfxSetDoubleBuffering(GFX_TOP, true);

        fb = gfxGetFramebuffer(GFX_TOP, GFX_LEFT, &fb_width, &fb_height);
        if (fb && fb_width > 0 && fb_height > 0) {
            memset(fb, 0, (size_t)fb_width * (size_t)fb_height * 3);
        }
        gfxScreenSwapBuffers(GFX_TOP, false);
        gspWaitForVBlank();

        fb = gfxGetFramebuffer(GFX_TOP, GFX_LEFT, &fb_width, &fb_height);
        if (fb && fb_width > 0 && fb_height > 0) {
            memset(fb, 0, (size_t)fb_width * (size_t)fb_height * 3);
        }
        gfxScreenSwapBuffers(GFX_TOP, false);
        gspWaitForVBlank();

        if (status_message && status_message[0]) {
            set_status_message(status_message);
        }
    }
}

static void pano_free(void) {
    if (g_pano.image.tex) {
        C3D_TexDelete(g_pano.image.tex);
        free(g_pano.image.tex);
        g_pano.image.tex = NULL;
    }
    if (g_pano.image.subtex) {
        free((void*)g_pano.image.subtex);
        g_pano.image.subtex = NULL;
    }
    memset(&g_pano, 0, sizeof(g_pano));
}

static unsigned char* rgba_to_tiled_rgba8(const unsigned char* rgba, int w, int h, int* out_tex_w, int* out_tex_h) {
    if (!rgba || w <= 0 || h <= 0) return NULL;

    int tex_w = (w + 7) & ~7;
    int tex_h = (h + 7) & ~7;
    if (out_tex_w) *out_tex_w = tex_w;
    if (out_tex_h) *out_tex_h = tex_h;

    // Pad to multiples of 8 so our 8x8 Morton tiling works.
    unsigned char* padded = (unsigned char*)calloc((size_t)tex_w * (size_t)tex_h * 4, 1);
    if (!padded) return NULL;

    for (int y = 0; y < h; y++) {
        memcpy(padded + (size_t)y * (size_t)tex_w * 4, rgba + (size_t)y * (size_t)w * 4, (size_t)w * 4);
    }

    unsigned char* tiled = (unsigned char*)malloc((size_t)tex_w * (size_t)tex_h * 4);
    if (!tiled) {
        free(padded);
        return NULL;
    }

    for (int y = 0; y < tex_h; y++) {
        for (int x = 0; x < tex_w; x++) {
            int src_idx = (y * tex_w + x) * 4;

            int tile_x = x >> 3;
            int tile_y = y >> 3;
            int in_tile_x = x & 7;
            int in_tile_y = y & 7;

            int morton =
                ((in_tile_x & 1) << 0) | ((in_tile_y & 1) << 1) |
                ((in_tile_x & 2) << 1) | ((in_tile_y & 2) << 2) |
                ((in_tile_x & 4) << 2) | ((in_tile_y & 4) << 3);

            int tiles_per_row = tex_w >> 3;
            int tile_offset = (tile_y * tiles_per_row + tile_x) * 64;
            int dst_idx = (tile_offset + morton) * 4;

            tiled[dst_idx + 0] = padded[src_idx + 3];
            tiled[dst_idx + 1] = padded[src_idx + 2];
            tiled[dst_idx + 2] = padded[src_idx + 1];
            tiled[dst_idx + 3] = padded[src_idx + 0];
        }
    }

    free(padded);
    return tiled;
}

// FIX: download_url on a worker thread. The caller keeps calling aptMainLoop, so
// HOME still responds while the request runs. On success the caller owns *buf.
typedef struct {
    char url[512];
    u8* buf;
    u32 size;
    bool ok;
    volatile bool done;
} DownloadJob;

static DownloadJob g_download_job;

static void download_thread(void* arg) {
    DownloadJob* job = (DownloadJob*)arg;
    job->ok = download_url(job->url, &job->buf, &job->size);
    job->done = true;
}

static bool download_wait(const char* url, u8** buf, u32* size) {
    DownloadJob* job = &g_download_job;
    memset(job, 0, sizeof(*job));
    snprintf(job->url, sizeof(job->url), "%s", url);

    Thread t = threadCreate(download_thread, job, 128 * 1024, 0x38, -2, false);
    if (!t) return false;
    while (!job->done && aptMainLoop() && !g_should_exit) {
        svcSleepThread(50000000LL);
    }
    threadJoin(t, U64_MAX);
    threadFree(t);

    if (!job->ok || !job->buf) {
        if (job->buf) free(job->buf);
        job->buf = NULL;
        return false;
    }
    *buf = job->buf;
    *size = job->size;
    job->buf = NULL;
    return true;
}

// FIX: download, JPEG decode and tiling are plain CPU and network work, so they
// run on a worker thread. The GPU texture upload stays on the main thread.
typedef struct {
    char url[512];
    volatile bool done;
    bool ok;
    unsigned char* tiled;  // owned by the job until pano_install takes it
    int tex_w, tex_h, img_w, img_h;
} PanoJob;

static PanoJob g_pano_job;

static void pano_worker(void* arg) {
    PanoJob* job = (PanoJob*)arg;
    u8* buf = NULL;
    u32 size = 0;
    if (download_url(job->url, &buf, &size) && buf && size >= 16) {
        int w = 0, h = 0, comp = 0;
        unsigned char* rgba = stbi_load_from_memory((const unsigned char*)buf, (int)size, &w, &h, &comp, 4);
        free(buf);
        buf = NULL;
        if (rgba && w > 0 && h > 0) {
            int tex_w = 0, tex_h = 0;
            unsigned char* tiled = rgba_to_tiled_rgba8(rgba, w, h, &tex_w, &tex_h);
            if (tiled) {
                job->tiled = tiled;
                job->tex_w = tex_w;
                job->tex_h = tex_h;
                job->img_w = w;
                job->img_h = h;
                job->ok = true;
            }
        }
        if (rgba) stbi_image_free(rgba);
    }
    if (buf) free(buf);
    job->done = true;
}

static bool pano_install(PanoJob* job, double lat, double lon) {
    int w = job->img_w, h = job->img_h;
    int tex_w = job->tex_w, tex_h = job->tex_h;
    unsigned char* tiled = job->tiled;
    job->tiled = NULL;

    C3D_Tex* tex = (C3D_Tex*)malloc(sizeof(C3D_Tex));
    if (!tex) {
        free(tiled);
        return false;
    }

    if (!C3D_TexInit(tex, tex_w, tex_h, GPU_RGBA8)) {
        free(tex);
        free(tiled);
        return false;
    }
    C3D_TexUpload(tex, tiled);
    free(tiled);

    C3D_TexSetFilter(tex, GPU_LINEAR, GPU_LINEAR);
    C3D_TexSetWrap(tex, GPU_CLAMP_TO_EDGE, GPU_CLAMP_TO_EDGE);

    Tex3DS_SubTexture* st = (Tex3DS_SubTexture*)malloc(sizeof(Tex3DS_SubTexture));
    if (!st) {
        C3D_TexDelete(tex);
        free(tex);
        return false;
    }

    st->width = tex_w;
    st->height = tex_h;
    st->left = 0.0f;
    st->top = 1.0f;
    st->right = (float)w / (float)tex_w;
    st->bottom = 1.0f - ((float)h / (float)tex_h);

    pano_free();
    g_pano.image.tex = tex;
    g_pano.image.subtex = st;
    g_pano.tex_w = tex_w;
    g_pano.tex_h = tex_h;
    g_pano.img_w = w;
    g_pano.img_h = h;
    g_pano.center_lat = lat;
    g_pano.center_lon = lon;
    g_pano.yaw_deg = 0.0f;
    g_pano.pitch_deg = 0.0f;
    g_pano.last_ms = osGetTime();
    g_pano.active = true;
    return true;
}

static bool pano_load_from_proxy(double lat, double lon) {
    if (!is_connected()) return false;

    PanoJob* job = &g_pano_job;  // FIX: worker, see pano_worker
    memset(job, 0, sizeof(*job));
    snprintf(job->url, sizeof(job->url), PROXY_BASE_URL "/pano?lat=%.6f&lon=%.6f", lat, lon);

    Thread t = threadCreate(pano_worker, job, 128 * 1024, 0x38, -2, false);
    if (!t) return false;
    while (!job->done && aptMainLoop() && !g_should_exit) {
        svcSleepThread(50000000LL);
    }
    threadJoin(t, U64_MAX);
    threadFree(t);

    if (!job->ok) {
        if (job->tiled) free(job->tiled);
        job->tiled = NULL;
        return false;
    }
    return pano_install(job, lat, lon);
}

#ifdef EMU_SCRIPT_SEARCH
static bool parse_latlon(const char* s, double* out_lat, double* out_lon) {
    if (!s || !out_lat || !out_lon) return false;

    // Accept: "lat,lon" with optional spaces.
    while (*s == ' ' || *s == '\t') s++;
    char* end1 = NULL;
    double lat = strtod(s, &end1);
    if (!end1 || end1 == s) return false;

    while (*end1 == ' ' || *end1 == '\t') end1++;
    if (*end1 != ',') return false;
    end1++;
    while (*end1 == ' ' || *end1 == '\t') end1++;

    char* end2 = NULL;
    double lon = strtod(end1, &end2);
    if (!end2 || end2 == end1) return false;

    while (*end2 == ' ' || *end2 == '\t' || *end2 == '\r' || *end2 == '\n') end2++;
    if (*end2 != '\0') return false;

    if (lat < -90.0 || lat > 90.0) return false;
    if (lon < -180.0 || lon > 180.0) return false;

    *out_lat = lat;
    *out_lon = lon;
    return true;
}
#endif

static double approach_lon(double current, double target, double alpha) {
    double diff = target - current;
    if (diff > 180.0) diff -= 360.0;
    if (diff < -180.0) diff += 360.0;
    current += diff * alpha;
    while (current > 180.0) current -= 360.0;
    while (current < -180.0) current += 360.0;
    return current;
}

static void set_camera_target(double lat, double lon, int zoom, bool snap_now) {
    g_target_lat = lat;
    g_target_lon = lon;
    g_target_zoom = zoom;

    if (snap_now) {
        map_state.lat = lat;
        map_state.lon = lon;
        map_state.zoom = zoom;
        map_tiles_prefetch_reset();
    }
}

static void update_camera_smooth(void) {
    // Smoothly approach target (pan) and step zoom over time.
    const double alpha = map_state.dragging ? 0.35 : 0.18;
    map_state.lat += (g_target_lat - map_state.lat) * alpha;
    map_state.lon = approach_lon(map_state.lon, g_target_lon, alpha);

    // Clamp latitude / wrap longitude.
    if (map_state.lat > 85.0511) map_state.lat = 85.0511;
    if (map_state.lat < -85.0511) map_state.lat = -85.0511;
    while (map_state.lon > 180.0) map_state.lon -= 360.0;
    while (map_state.lon < -180.0) map_state.lon += 360.0;

    if (map_state.zoom != g_target_zoom) {
        u64 now_ms = osGetTime();
        // Step zoom every ~90ms (animated zoom).
        if (now_ms - g_last_zoom_step_ms >= 90) {
            g_last_zoom_step_ms = now_ms;
            if (map_state.zoom < g_target_zoom) map_state.zoom++;
            else if (map_state.zoom > g_target_zoom) map_state.zoom--;
            map_tiles_prefetch_reset();
        }
    }
}

static void add_recent(const char* name, double lat, double lon) {
    if (!name || !name[0]) name = "(search result)";

    // De-dup by exact name + very small coord tolerance.
    for (int i = 0; i < g_recent_count; i++) {
        if (strncmp(g_recents[i].name, name, sizeof(g_recents[i].name)) == 0 &&
            fabs(g_recents[i].lat - lat) < 0.000001 &&
            fabs(g_recents[i].lon - lon) < 0.000001) {
            // Move to front.
            RecentPlace tmp = g_recents[i];
            for (int j = i; j > 0; j--) g_recents[j] = g_recents[j - 1];
            g_recents[0] = tmp;
            return;
        }
    }

    // Insert at front.
    for (int j = (g_recent_count < MAX_RECENTS ? g_recent_count : (MAX_RECENTS - 1)); j > 0; j--) {
        g_recents[j] = g_recents[j - 1];
    }
    memset(&g_recents[0], 0, sizeof(g_recents[0]));
    strncpy(g_recents[0].name, name, sizeof(g_recents[0].name) - 1);
    g_recents[0].lat = lat;
    g_recents[0].lon = lon;
    if (g_recent_count < MAX_RECENTS) g_recent_count++;
}

static void set_last_place_name(const char* name) {
    if (!name || !name[0]) {
        g_last_place_name[0] = '\0';
        g_last_place_ms = 0;
        return;
    }

    strncpy(g_last_place_name, name, sizeof(g_last_place_name) - 1);
    g_last_place_name[sizeof(g_last_place_name) - 1] = '\0';
    g_last_place_ms = osGetTime();
}

static bool favorites_save(void) {
    ensure_app_data_dir();
    FILE* f = fopen(FAVORITES_FILE, "wb");
    if (!f) return false;

    for (int i = 0; i < g_favorite_count; i++) {
        char clean_name[96];
        size_t out = 0;
        const char* src = g_favorites[i].name;
        while (*src && out + 1 < sizeof(clean_name)) {
            char c = *src++;
            if (c == '\r' || c == '\n' || c == '\t') c = ' ';
            clean_name[out++] = c;
        }
        clean_name[out] = '\0';
        fprintf(f, "%.8f\t%.8f\t%s\n", g_favorites[i].lat, g_favorites[i].lon, clean_name);
    }

    fclose(f);
    return true;
}

static bool favorites_load(void) {
    g_favorite_count = 0;
    FILE* f = fopen(FAVORITES_FILE, "rb");
    if (!f) return false;

    char line[256];
    while (fgets(line, sizeof(line), f) && g_favorite_count < MAX_FAVORITES) {
        char* tab1 = strchr(line, '\t');
        if (!tab1) continue;
        char* tab2 = strchr(tab1 + 1, '\t');
        if (!tab2) continue;

        *tab1 = '\0';
        *tab2 = '\0';

        char* name = tab2 + 1;
        char* nl = strpbrk(name, "\r\n");
        if (nl) *nl = '\0';
        if (!name[0]) continue;

        g_favorites[g_favorite_count].lat = strtod(line, NULL);
        g_favorites[g_favorite_count].lon = strtod(tab1 + 1, NULL);
        strncpy(g_favorites[g_favorite_count].name, name, sizeof(g_favorites[g_favorite_count].name) - 1);
        g_favorites[g_favorite_count].name[sizeof(g_favorites[g_favorite_count].name) - 1] = '\0';
        g_favorite_count++;
    }

    fclose(f);
    return g_favorite_count > 0;
}

static void add_favorite(const char* name, double lat, double lon) {
    if (!name || !name[0]) name = "(favorite)";

    for (int i = 0; i < g_favorite_count; i++) {
        if (strncmp(g_favorites[i].name, name, sizeof(g_favorites[i].name)) == 0 &&
            fabs(g_favorites[i].lat - lat) < 0.000001 &&
            fabs(g_favorites[i].lon - lon) < 0.000001) {
            RecentPlace tmp = g_favorites[i];
            for (int j = i; j > 0; j--) g_favorites[j] = g_favorites[j - 1];
            g_favorites[0] = tmp;
            favorites_save();
            return;
        }
    }

    for (int j = (g_favorite_count < MAX_FAVORITES ? g_favorite_count : (MAX_FAVORITES - 1)); j > 0; j--) {
        g_favorites[j] = g_favorites[j - 1];
    }
    memset(&g_favorites[0], 0, sizeof(g_favorites[0]));
    snprintf(g_favorites[0].name, sizeof(g_favorites[0].name), "%s", name);
    g_favorites[0].lat = lat;
    g_favorites[0].lon = lon;
    if (g_favorite_count < MAX_FAVORITES) g_favorite_count++;
    favorites_save();
}

// Marks the hazard at the current position (the Mark tile, or the navi Mark button).
static void mark_hazard_here(void) {
    double lat, lon;
    if (gps_get_position(&lat, &lon) &&
        alerts_app_mark(lat, lon, g_speedo.heading_deg, g_speedo.has_heading)) {
        g_marked_ms = osGetTime();
        set_status_message("Hazard marked");
    }
}

static void jump_to_location(double lat, double lon) {
    map_state.offset_x = 0;
    map_state.offset_y = 0;
    map_state.dragging = false;
    map_state.gps_tracking = false;
    set_camera_target(lat, lon, g_target_zoom, true);
    g_last_interaction_ms = osGetTime();
}

// POWER: New 3DS clock speed (804 MHz, L2 cache) costs battery, so it is on only
// while the 3D map or the panorama is on screen. update_cpu_speed() is called once
// per frame and touches the clock only when the wanted state changes. Old 3DS
// ignores it.
static bool g_speedup_on = false;

static void update_cpu_speed(void) {
    // PERF: always on. Turning it off outside the 3D views made the New 3DS feel
    // laggy (tile decode, menus); speed matters more than the small battery saving.
    bool want = true;
    if (want == g_speedup_on) return;
    osSetSpeedupEnable(want);
    g_speedup_on = want;
}

// POWER: the bottom backlight goes off after BACKLIGHT_DIM_MS with no touch or key
// while navigating on the map. Any touch or key turns it back on. Off only while
// the map is the active screen with a route running; every other screen keeps it.
#define BACKLIGHT_DIM_MS 30000
static bool g_lcd_ok = false;
static bool g_backlight_off = false;

static void update_backlight(u64 now_ms) {
    if (!g_lcd_ok) return;
    bool want_off = !g_should_exit && g_screen_mode == APP_SCREEN_MAIN && nav_is_active() &&
                    (now_ms - g_last_interaction_ms) > BACKLIGHT_DIM_MS;
    if (want_off == g_backlight_off) return;
    if (want_off) {
        GSPLCD_PowerOffBacklight(GSPLCD_SCREEN_BOTTOM);
    } else {
        GSPLCD_PowerOnBacklight(GSPLCD_SCREEN_BOTTOM);
    }
    g_backlight_off = want_off;
}

// Quick toggles: the bottom-panel row.
static void toggle_heading_up(void) {
    g_heading_up = !g_heading_up;
    set_status_message(g_heading_up ? "Map: heading up" : "Map: north up");
    save_settings();
}

static void toggle_night_mode(void) {
    g_night_mode = !g_night_mode;
    set_status_message(g_night_mode ? "Night mode on" : "Night mode off");
    save_settings();
}

static void toggle_alerts(void) {
    g_alerts_on = !g_alerts_on;
    apply_alerts_setting();
    set_status_message(g_alerts_on ? "Road alerts on" : "Road alerts off");
    save_settings();
}

int main(int argc, char* argv[]) {
    // Initialize services
    // The New 3DS clock is set per frame by update_cpu_speed(), not here.
    romfsInit();   // the Abu Dhabi 3D pack ships here
    gfxInitDefault();
    g_lcd_ok = R_SUCCEEDED(gspLcdInit());  // POWER: needed for update_backlight()
    log_init();
    cfguInit();
    sslcInit(0);
    httpcInit(0);
    acInit();
    
    // Initialize graphics
    init_graphics();
    // BRAND: no boot splash. Both screens stay black while the app loads, then the map.
    C3D_FrameBegin(C3D_FRAME_SYNCDRAW);  // BRAND
    C2D_TargetClear(top_screen, C2D_Color32f(0.0f, 0.0f, 0.0f, 1.0f));  // BRAND
    C2D_TargetClear(bottom_screen, C2D_Color32f(0.0f, 0.0f, 0.0f, 1.0f));  // BRAND
    C3D_FrameEnd(0);  // BRAND
    
    // Initialize network. Runs without WiFi too: offline tile packs and the SD
    // cache don't need it, and it can come up later.
    network_init();

    // Initialize map state, picking up where the last run left off
    AppSettings settings;
    app_settings_defaults(&settings);
    app_settings_load(SETTINGS_FILE, &settings);
    g_speedo_smoothing = settings.speedo_smoothing;
    g_voice_lang = settings.voice_lang;
    g_map3d = settings.map3d;
    g_heading_up = settings.heading_up;
    g_night_mode = settings.night_mode;
    g_retro_nav = true;   /* the Japanese navi is the only navigation view */
    g_alerts_on = settings.alerts_on;

    map_state.lat = settings.lat;
    map_state.lon = settings.lon;
    map_state.zoom = settings.zoom;
    map_state.offset_x = 0;
    map_state.offset_y = 0;
    map_state.dragging = false;
    map_state.gps_tracking = false;

    set_camera_target(map_state.lat, map_state.lon, map_state.zoom, true);
    
    // Initialize map tiles system
    if (!map_tiles_init()) {
        consoleInit(GFX_BOTTOM, NULL);
        printf("Failed to initialize map tiles!\n");
        printf("Press START to exit.\n");
        while (aptMainLoop()) {
            hidScanInput();
            u32 kDown = hidKeysDown();
            if (kDown & KEY_START) break;
        }
        goto cleanup;
    }

    ensure_app_data_dir();
    favorites_load();
    nav_module_init();
    speedo_init(&g_speedo);
    speedo_set_smoothing(&g_speedo, g_speedo_smoothing);
    install_voice_packs();
    voice_init();
    voice_set_language((VoiceLang)g_voice_lang);
    nav_guidance_reset(&g_voice_guide);
    // Listen for the phone from the moment there's WiFi, but leave scanning the
    // network until the user asks: the hotspot case needs no scan, and it's the one
    // part of this that could get in the way of tile downloads.
    gps_set_source_mode(GPS_SOURCE_AUTO);
    gps_allow_network_scan(false);

    install_alerts_pack();
    alerts_app_init();
    alerts_app_set_auto_update(false);
    apply_alerts_setting();
    set_status_message(is_connected() ? "Ready" : "No WiFi: offline tiles only");

    g_last_interaction_ms = osGetTime();
    g_settings_saved_ms = g_last_interaction_ms;
    g_fps_last_ms = g_last_interaction_ms;
    g_last_zoom_step_ms = g_last_interaction_ms;
    
    // Main loop
    static int frame_counter = 0;
    while (aptMainLoop() && !g_should_exit) {
        frame_counter++;
        perf_frame_begin(); // PERF

        u64 now_ms = osGetTime();
        static u64 last_frame_ms = 0;
        u32 frame_dt_ms = last_frame_ms ? (u32)(now_ms - last_frame_ms) : 16;
        last_frame_ms = now_ms;
        if (now_ms - g_fps_last_ms >= 1000) {
            g_fps = g_fps_frames;
            g_fps_frames = 0;
            g_fps_last_ms = now_ms;
        }

        // Update GPS if connected
        gps_update();
        poll_gps_and_nav();
        update_cpu_speed(); // POWER: before the early-continue paths below

        if (g_pano.active) {
            update_panorama_input();
            if (g_should_exit) break;
            render_panorama();
            continue;
        }

        // If GPS tracking is on and we have a fix, update position. The predicted
        // position glides between fixes rather than jumping once a second.
        bool had_new_fix = false;
        if (map_state.gps_tracking && gps_has_fix()) {
            double gps_lat, gps_lon;
            if (gps_get_predicted_position(&gps_lat, &gps_lon)) {
                set_camera_target(gps_lat, gps_lon, g_target_zoom, false);
            }
        }

        update_input();
        if (g_should_exit) break;
        update_backlight(now_ms); // POWER

        update_camera_smooth();

        // Upload any tiles that the background download thread has finished.
        u64 t_upload = perf_now(); // PERF
        int tiles_uploaded = map_tiles_process_downloads();
        perf_add(PERF_UPLOAD, perf_now() - t_upload); // PERF

        bool retro_on_screen = g_retro_nav && g_birdseye_ok && g_screen_mode != APP_SCREEN_SPEEDO;
        if (retro_on_screen) update_retro((float)frame_dt_ms / 1000.0f);

        // Prefetch a 1-tile ring around the view after ~0.5s of user idle.
        // This is throttled (one tile per frame) to keep things responsive.
        if (!map_state.gps_tracking && g_screen_mode != APP_SCREEN_SPEEDO &&
            network_prefetch_allowed()) {
            if (now_ms - g_last_interaction_ms > 500) {
                if (g_prefetch_ring > 0 && g_prefetch_every_n_frames > 0) {
                    if ((frame_counter % g_prefetch_every_n_frames) == 0) {
                        map_tiles_prefetch_step(map_state.lat, map_state.lon, map_state.zoom,
                                                SCREEN_WIDTH_TOP, SCREEN_HEIGHT_TOP,
                                                g_prefetch_ring);
                    }
                }
            }
        }

        // Nothing changing on screen: skip the frame. Drawing both screens at
        // 60 Hz to show the same picture is the biggest avoidable battery cost.
        had_new_fix = g_speedo.last_seq != g_last_fix_seq;
        g_last_fix_seq = g_speedo.last_seq;
        // POWER: while the 3D view follows the car, draw at most RETRO_FRAME_MS apart.
        bool retro_moving = retro_on_screen && map_state.gps_tracking;
        bool retro_too_soon = retro_moving && (now_ms - g_last_draw_ms) < RETRO_FRAME_MS;
        // The message bar is redrawn until it goes.
        bool status_busy = g_status_bar_shown ||
                           (g_status_message[0] && (now_ms - g_status_message_ms) < STATUS_MS);
        if (!had_new_fix && tiles_uploaded == 0 && !status_busy &&
            (retro_too_soon || (!retro_moving && view_is_settled(now_ms)))) {
            perf_frame_skipped(); // PERF
            gspWaitForVBlank();
            continue;
        }

        g_last_draw_ms = now_ms;
        g_fps_frames++;
        perf_update_done(); // PERF
        if (g_screen_mode == APP_SCREEN_SPEEDO) {
            render_speedo_screens();
        } else {
            render_map();
        }
        perf_frame_end(); // PERF
    }

cleanup:
    // Cleanup
    if (g_backlight_off) GSPLCD_PowerOnBacklight(GSPLCD_SCREEN_BOTTOM);  // POWER
    if (g_lcd_ok) gspLcdExit();                                          // POWER
    save_settings();
    voice_shutdown();
    alerts_app_exit();
    gps_cleanup();
    nav_module_cleanup();
    map_tiles_cleanup();
    network_cleanup();
    cleanup_graphics();
    log_close();
    httpcExit();
    sslcExit();
    acExit();
    cfguExit();
    gfxExit();
    
    return 0;
}

void init_graphics(void) {
    gfxSetScreenFormat(GFX_TOP, GSP_BGR8_OES);
    gfxSetScreenFormat(GFX_BOTTOM, GSP_BGR8_OES);
    gfxSetDoubleBuffering(GFX_TOP, true);
    gfxSetDoubleBuffering(GFX_BOTTOM, true);

    C3D_Init(C3D_DEFAULT_CMDBUF_SIZE);
    C2D_Init(C2D_DEFAULT_MAX_OBJECTS);
    C2D_Prepare();
    g_ui_text_buf = C2D_TextBufNew(4096);
    
    // Main map uses hardware rendering on both screens. Console screens are still used for modal text menus.
    top_screen = C2D_CreateScreenTarget(GFX_TOP, GFX_LEFT);
    bottom_screen = C2D_CreateScreenTarget(GFX_BOTTOM, GFX_LEFT);
    g_birdseye_ok = map_birdseye_init();
}

void cleanup_graphics(void) {
    map3d_shutdown();
    map_birdseye_exit();
    if (g_ui_text_buf) {
        C2D_TextBufDelete(g_ui_text_buf);
        g_ui_text_buf = NULL;
    }
    C2D_Fini();
    C3D_Fini();
}

void update_input(void) {
    hidScanInput();
    u32 kDown = hidKeysDown();
    u32 kHeld = hidKeysHeld();
    touchPosition touch;

    if (kDown || kHeld) {
        g_last_interaction_ms = osGetTime();
    }

    hidTouchRead(&touch);

#ifdef EMU_SCRIPT_SEARCH
    {   // The scripted search in place of typing into the keyboard.
        const char* emu_query = NULL;
        bool emu_route = false;
        if (emu_search_take(&emu_query, &emu_route)) {
            char q[128];
            snprintf(q, sizeof(q), "%s", emu_query);
            if (emu_route) route_search_query(q);
            else address_search_query(q);
        }
    }
#endif

    // Exit on START
    if (kDown & KEY_START) {
        g_should_exit = true;
        return;
    }

    if (g_screen_mode == APP_SCREEN_SPEEDO) {
        update_speedo_input(kDown, &touch);
        return;
    }

    if (g_screen_mode == APP_SCREEN_PAIR) {
        update_pair_input(kDown, &touch);
        return;
    }

    if (g_screen_mode == APP_SCREEN_PICK) {
        update_pick_input(kDown, &touch);
        return;
    }

    if (g_screen_mode == APP_SCREEN_ABOUT) {
        update_about_input(kDown, kHeld, &touch);
        return;
    }

    if (g_screen_mode == APP_SCREEN_SETTINGS) {
        if (kDown & KEY_B) {
            close_menu("Closed settings");
            return;
        }
        if (kDown & KEY_DLEFT) {
            if (g_settings_tab > 0) {
                g_settings_tab = (SettingsTab)(g_settings_tab - 1);
            }
            return;
        }
        if (kDown & KEY_DRIGHT) {
            if (g_settings_tab + 1 < SETTINGS_TAB_COUNT) {
                g_settings_tab = (SettingsTab)(g_settings_tab + 1);
            }
            return;
        }
        if ((kDown & KEY_TOUCH) && touch.px >= 0 && touch.py >= 0) {
            apply_settings_hit(get_settings_hit(&touch));
        }
        return;
    }
    
    // Zoom controls (X = zoom in, Y = zoom out)
    if (kDown & KEY_X) {
        zoom_in();
    }
    if (kDown & KEY_Y) {
        zoom_out();
    }

    // SELECT toggles night mode.
    if (kDown & KEY_SELECT) {
        toggle_night_mode();
        return;
    }

    // Menu
    if (kDown & KEY_R) {
        open_menu();
        return;
    }

    // L repeats the next instruction while navigating. Every other map key is in use, so
    // reverse geocoding (its usual job) is only reached when no route is active.
    if (kDown & KEY_L) {
        if (nav_is_active()) speak_repeat();
        else open_reverse_geocode_center();
        return;
    }

    // GPS controls. B closes the head unit opened from a route instead.
    if ((kDown & KEY_B) && g_head_unit_open && nav_is_active()) {
        g_head_unit_open = false;
        return;
    }
    if (kDown & KEY_B) {
        open_phone_pairing();
    }
    if (kDown & KEY_A) {
        if (gps_is_connected()) {
            map_state.gps_tracking = !map_state.gps_tracking;
            set_status_message(map_state.gps_tracking ? "GPS tracking ON" : "GPS tracking OFF");
        } else {
            set_status_message("Connect GPS first");
        }
    }
    
    // While tracking the D-Pad isn't panning, so Up can switch the map direction.
    if (map_state.gps_tracking && (kDown & KEY_DUP)) {
        g_heading_up = !g_heading_up;
        set_status_message(g_heading_up ? "Map: heading up" : "Map: north up");
    }

    // Pan controls with D-Pad (disable if GPS tracking)
    if (!map_state.gps_tracking) {
        int pan_speed = 5;
        u64 now_ms = osGetTime();
        bool allow_dpad_pan = (kDown & (KEY_DUP | KEY_DDOWN | KEY_DLEFT | KEY_DRIGHT)) ||
                      (now_ms - g_last_dpad_pan_ms >= 60);

        if (allow_dpad_pan) {
            bool did_pan = false;

            if (kHeld & KEY_DUP) {
                pan_map(0, -pan_speed);
                did_pan = true;
            }
            if (kHeld & KEY_DDOWN) {
                pan_map(0, pan_speed);
                did_pan = true;
            }
            if (kHeld & KEY_DLEFT) {
                pan_map(-pan_speed, 0);
                did_pan = true;
            }
            if (kHeld & KEY_DRIGHT) {
                pan_map(pan_speed, 0);
                did_pan = true;
            }

            if (did_pan) {
                g_last_dpad_pan_ms = now_ms;
            }
        }

        {
            circlePosition cp;
            int circle_dx;
            int circle_dy;

            hidCircleRead(&cp);
            circle_dx = circle_pad_axis_to_pan(cp.dx);
            circle_dy = circle_pad_axis_to_pan(cp.dy);

            if (circle_dx != 0 || circle_dy != 0) {
                pan_map(circle_dx, -circle_dy);
                g_last_interaction_ms = now_ms;
            }
        }
    }
    
    if ((kDown & KEY_TOUCH) && gps_has_fix() &&
        alerts_ui_mark_button_hit(MARK_BUTTON_X, MARK_BUTTON_Y, touch.px, touch.py)) {
        mark_hazard_here();
        return;
    }

    // During a route, Menu brings up the head unit (Speedo and the rest).
    // B, or any of its buttons, goes back to the guidance panels.
    if (g_head_unit_open) {
        if (!nav_is_active()) {
            g_head_unit_open = false;
        } else if (kDown & KEY_B) {
            g_head_unit_open = false;
            return;
        }
    }

    // With a route running, the Japanese panels take the bottom screen: their buttons
    // and the zoom strip. Otherwise the head unit below does, and the map can be panned.
    if (g_retro_nav && g_birdseye_ok && nav_is_active() && !g_head_unit_open) {
        if (kDown & KEY_TOUCH) {
            if (!zoom_strip_touched(touch.px, touch.py, NAVI_ZOOM_X, NAVI_ZOOM_Y, NAVI_ZOOM_W, NAVI_ZOOM_H)) {
                switch (navi_retro_touch(&g_navi, touch.px, touch.py)) {
                    case NAVI_ACTION_DAY_NIGHT:
                        g_night_mode = !g_night_mode;
                        break;
                    case NAVI_ACTION_NAVIGATE:
                    case NAVI_ACTION_END_ROUTE:
                        open_route_to_address();
                        break;
                    case NAVI_ACTION_MENU:
                        g_head_unit_open = true;
                        break;
                    case NAVI_ACTION_MARK:
                        if (gps_has_fix()) mark_hazard_here();
                        break;
                    default:
                        break;
                }
            }
        }
        return;
    }

    if ((kDown & KEY_TOUCH) && zoom_strip_touched(touch.px, touch.py, HEAD_ZOOM_X, HEAD_ZOOM_Y, HEAD_ZOOM_W, HEAD_ZOOM_H)) {
        g_last_interaction_ms = osGetTime();
        return;
    }

    // Touch input: bottom button grid triggers actions, upper area still drag-pans.
    {
        if (touch.px > 0 && touch.py > 0) {
            g_last_interaction_ms = osGetTime();

            TouchAction action = get_touch_action(&touch);
            if (action != TOUCH_ACTION_NONE) {
                map_state.dragging = false;
                if (kDown & KEY_TOUCH) {
                    handle_touch_button_action(action);
                }
            } else if (!map_state.gps_tracking) {
                handle_touch_input(&touch);
            } else if (map_state.dragging) {
                map_state.dragging = false;
            }
        } else {
            // End dragging when touch is released
            if (map_state.dragging) {
                g_last_interaction_ms = osGetTime();
                map_state.dragging = false;
            }
        }
    }
}

// The whole main panel. Everything else lives behind More.
typedef struct {
    int x, y, w, h;
    TouchAction action;
} PanelButton;

static const PanelButton g_panel_buttons[] = {
    {   4,  46, 140, 68, TOUCH_ACTION_NAVIGATE },
    { 150,  46, 140, 68, TOUCH_ACTION_SPEEDO },
    {   4, 118, 140, 68, TOUCH_ACTION_PHONE },
    { 150, 118, 140, 68, TOUCH_ACTION_MORE },
};

// Quick row under the tiles: heading up, night mode, road alerts.
#define QUICK_Y 196
#define QUICK_H 36
#define QUICK_W 102
#define QUICK_HEADING_X 4
#define QUICK_NIGHT_X 109
#define QUICK_ALERTS_X 214
#define PANEL_BUTTON_COUNT ((int)(sizeof(g_panel_buttons) / sizeof(g_panel_buttons[0])))

static TouchAction get_touch_action(const touchPosition* touch) {
    if (!touch) return TOUCH_ACTION_NONE;

    for (int i = 0; i < PANEL_BUTTON_COUNT; i++) {
        const PanelButton* b = &g_panel_buttons[i];
        if (point_in_rect(touch->px, touch->py, b->x, b->y, b->w, b->h)) return b->action;
    }
    if (point_in_rect(touch->px, touch->py, QUICK_HEADING_X, QUICK_Y, QUICK_W, QUICK_H)) return TOUCH_ACTION_HEADING;
    if (point_in_rect(touch->px, touch->py, QUICK_NIGHT_X, QUICK_Y, QUICK_W, QUICK_H)) return TOUCH_ACTION_NIGHT;
    if (point_in_rect(touch->px, touch->py, QUICK_ALERTS_X, QUICK_Y, QUICK_W, QUICK_H)) return TOUCH_ACTION_ALERTS;
    return TOUCH_ACTION_NONE;
}

static bool handle_touch_button_action(TouchAction action) {
    g_head_unit_open = false;
    g_last_touch_action = action;
    g_last_touch_action_ms = osGetTime();

    switch (action) {
        case TOUCH_ACTION_NAVIGATE:
            open_route_to_address();
            return true;
        case TOUCH_ACTION_SPEEDO:
            g_screen_mode = APP_SCREEN_SPEEDO;
            return true;
        case TOUCH_ACTION_PHONE:
            // Once there's a position this button becomes Follow Me. Dragging the
            // map is what stops following, so this never needs to turn it off.
            if (gps_has_fix()) {
                follow_gps();
                set_status_message("Following you");
            } else {
                open_phone_pairing();
            }
            return true;
        case TOUCH_ACTION_MORE:
            open_menu();
            return true;
        case TOUCH_ACTION_HEADING:
            toggle_heading_up();
            return true;
        case TOUCH_ACTION_NIGHT:
            toggle_night_mode();
            return true;
        case TOUCH_ACTION_ALERTS:
            toggle_alerts();
            return true;
        case TOUCH_ACTION_ZOOM_OUT:
            zoom_out();
            return true;
        case TOUCH_ACTION_ZOOM_IN:
            zoom_in();
            return true;
        default:
            return false;
    }
}

static void open_panorama_at_center(void) {
    if (!network_has_proxy()) {
        set_status_message("Panorama needs proxy");
        return;
    }

    begin_bottom_console_ui();
    consoleClear();
    printf("Loading panorama at map center...\n");
    printf("Center: %.6f, %.6f\n\n", map_state.lat, map_state.lon);
    printf("B = cancel   START = exit\n");

    // Enable gyro (fails harmlessly on some hardware).
    HIDUSER_EnableGyroscope();

    if (!pano_load_from_proxy(map_state.lat, map_state.lon)) {
        consoleClear();
        printf("No pano found (or proxy error).\n\n");
        printf("Tip: ensure proxy has MAPILLARY_ACCESS_TOKEN set.\n\n");
        printf("Press B to return\n");
        while (aptMainLoop() && !g_should_exit) {
            hidScanInput();
            u32 kd = hidKeysDown();
            if (kd & KEY_START) {
                g_should_exit = true;
                end_bottom_console_ui(NULL);
                return;
            }
            if (kd & KEY_B) {
                end_bottom_console_ui("Panorama unavailable");
                return;
            }
            svcSleepThread(60000000LL);
        }
        end_bottom_console_ui(NULL);
        return;
    }

    end_bottom_console_ui("Panorama loaded");
    set_status_message("Panorama loaded");
}

static void update_panorama_input(void) {
    hidScanInput();
    u32 kDown = hidKeysDown();
    u32 kHeld = hidKeysHeld();

    if (kDown || kHeld) {
        g_last_interaction_ms = osGetTime();
    }

    if (kDown & KEY_START) {
        g_should_exit = true;
        return;
    }
    if (kDown & KEY_B) {
        pano_free();
        HIDUSER_DisableGyroscope();
        set_status_message("Closed panorama");
        return;
    }

    // Manual tweak (Circle Pad) for systems without gyro / comfort.
    circlePosition cp;
    hidCircleRead(&cp);
    g_pano.yaw_deg += (float)cp.dx * 0.05f;
    g_pano.pitch_deg -= (float)cp.dy * 0.05f;

    // Gyro look-around: integrate angular rate.
    u64 now = osGetTime();
    float dt = (float)(now - g_pano.last_ms) / 1000.0f;
    if (dt < 0.0f) dt = 0.0f;
    if (dt > 0.2f) dt = 0.2f;
    g_pano.last_ms = now;

    angularRate gyro;
    hidGyroRead(&gyro);
    // Empirical scaling; adjust if needed.
    const float sens = 0.0035f;
    g_pano.yaw_deg += (float)gyro.z * dt * (1.0f / sens);
    g_pano.pitch_deg += (float)gyro.x * dt * (1.0f / sens);

    // Clamp pitch and wrap yaw.
    if (g_pano.pitch_deg > 85.0f) g_pano.pitch_deg = 85.0f;
    if (g_pano.pitch_deg < -85.0f) g_pano.pitch_deg = -85.0f;
    while (g_pano.yaw_deg >= 360.0f) g_pano.yaw_deg -= 360.0f;
    while (g_pano.yaw_deg < 0.0f) g_pano.yaw_deg += 360.0f;
}

static void render_panorama(void) {
    if (!g_pano.active || !g_pano.image.tex || !g_pano.image.subtex) {
        return;
    }

    // Choose an equirectangular view window.
    const float hfov_deg = 90.0f;
    const float vfov_deg = 60.0f;

    float center_u = g_pano.yaw_deg / 360.0f;
    float center_v = 0.5f - (g_pano.pitch_deg / 180.0f);
    float half_u = (hfov_deg / 360.0f) * 0.5f;
    float half_v = (vfov_deg / 180.0f) * 0.5f;

    float u0 = center_u - half_u;
    float u1 = center_u + half_u;
    float v0 = center_v - half_v;
    float v1 = center_v + half_v;

    if (v0 < 0.0f) v0 = 0.0f;
    if (v1 > 1.0f) v1 = 1.0f;

    // Start rendering frame
    C3D_FrameBegin(C3D_FRAME_SYNCDRAW);
    C2D_TargetClear(top_screen, C2D_Color32f(0.0f, 0.0f, 0.0f, 1.0f));
    C2D_SceneBegin(top_screen);

    // We need to handle horizontal wrap manually.
    Tex3DS_SubTexture* st = (Tex3DS_SubTexture*)g_pano.image.subtex;

    // Convert v into the project's flipped texture convention.
    float top = 1.0f - v0;
    float bottom = 1.0f - v1;
    if (top < bottom) {
        float tmp = top;
        top = bottom;
        bottom = tmp;
    }

    if (u0 >= 0.0f && u1 <= 1.0f) {
        st->left = u0;
        st->right = u1;
        st->top = top;
        st->bottom = bottom;
        C2D_DrawImageAt(g_pano.image, 0.0f, 0.0f, 0.0f, NULL,
                        (float)SCREEN_WIDTH_TOP, (float)SCREEN_HEIGHT_TOP);
    } else {
        // Wrap: draw right segment then left segment.
        float u0w = u0;
        float u1w = u1;
        while (u0w < 0.0f) { u0w += 1.0f; u1w += 1.0f; }
        while (u0w > 1.0f) { u0w -= 1.0f; u1w -= 1.0f; }

        // Segment A: [u0w, 1]
        float a0 = u0w;
        float a1 = 1.0f;
        // Segment B: [0, u1w-1]
        float b0 = 0.0f;
        float b1 = u1w - 1.0f;
        if (b1 < 0.0f) b1 = u1w;

        float a_frac = (a1 - a0) / (u1 - u0);
        if (a_frac < 0.0f) a_frac = 0.0f;
        if (a_frac > 1.0f) a_frac = 1.0f;

        float a_w = (float)SCREEN_WIDTH_TOP * a_frac;
        float b_w = (float)SCREEN_WIDTH_TOP - a_w;

        st->left = a0;
        st->right = a1;
        st->top = top;
        st->bottom = bottom;
        C2D_DrawImageAt(g_pano.image, 0.0f, 0.0f, 0.0f, NULL, a_w, (float)SCREEN_HEIGHT_TOP);

        st->left = b0;
        st->right = b1;
        st->top = top;
        st->bottom = bottom;
        C2D_DrawImageAt(g_pano.image, a_w, 0.0f, 0.0f, NULL, b_w, (float)SCREEN_HEIGHT_TOP);
    }

    C2D_TargetClear(bottom_screen, C2D_Color32f(0.03f, 0.04f, 0.06f, 1.0f));
    C2D_SceneBegin(bottom_screen);
    C2D_TextBufClear(g_ui_text_buf);
    draw_ui_text(12.0f, 12.0f, 0.62f, 0.62f, C2D_Color32f(0.96f, 0.97f, 0.99f, 1.0f), 0, "Panorama");

    {
        char line[96];
        snprintf(line, sizeof(line), "Center %.5f, %.5f", g_pano.center_lat, g_pano.center_lon);
        draw_ui_text(12.0f, 38.0f, 0.38f, 0.38f, C2D_Color32f(0.77f, 0.84f, 0.91f, 1.0f), 0, line);
        snprintf(line, sizeof(line), "Yaw %3.0f  Pitch %3.0f", g_pano.yaw_deg, g_pano.pitch_deg);
        draw_ui_text(12.0f, 60.0f, 0.46f, 0.46f, C2D_Color32f(0.92f, 0.94f, 0.97f, 1.0f), 0, line);
    }

    C2D_DrawRectSolid(12.0f, 96.0f, 0.2f, 296.0f, 56.0f, C2D_Color32f(0.16f, 0.22f, 0.30f, 1.0f));
    C2D_DrawRectSolid(12.0f, 96.0f, 0.3f, 296.0f, 6.0f, C2D_Color32f(0.62f, 0.78f, 0.94f, 1.0f));
    draw_ui_text(160.0f, 118.0f, 0.50f, 0.50f, C2D_Color32f(0.96f, 0.98f, 1.0f, 1.0f), C2D_AlignCenter, "B: Back");
    draw_ui_text(160.0f, 180.0f, 0.38f, 0.38f, C2D_Color32f(0.73f, 0.82f, 0.92f, 1.0f), C2D_AlignCenter, "START: Exit");

    C3D_FrameEnd(0);
}

void handle_touch_input(touchPosition* touch) {
    if (!map_state.dragging) {
        // Start dragging
        map_state.dragging = true;
        map_state.drag_start_x = touch->px;
        map_state.drag_start_y = touch->py;
    } else {
        // Continue dragging
        int dx = touch->px - map_state.drag_start_x;
        int dy = touch->py - map_state.drag_start_y;
        
        if (abs(dx) > 2 || abs(dy) > 2) {
            // The map follows the finger, so the view moves the opposite way.
            pan_map(-dx, -dy);
            map_state.drag_start_x = touch->px;
            map_state.drag_start_y = touch->py;
        }
    }
}

void zoom_in(void) {
    if (g_target_zoom < 18) {
        g_target_zoom++;
        g_last_interaction_ms = osGetTime();
    }
}

void zoom_out(void) {
    if (g_target_zoom > 1) {
        g_target_zoom--;
        g_last_interaction_ms = osGetTime();
    }
}

void pan_map(int dx, int dy) {
    map_state.offset_x += dx;
    map_state.offset_y += dy;
    
    // Convert pixel offset to lat/lon offset. Web Mercator stretches north-south
    // distance by 1/cos(lat), so a pixel covers fewer degrees of latitude.
    double lon_per_pixel = 360.0 / (TILE_SIZE * pow(2, map_state.zoom));
    double lat_per_pixel = lon_per_pixel * cos(g_target_lat * M_PI / 180.0);
    
    g_target_lat -= dy * lat_per_pixel;
    g_target_lon += dx * lon_per_pixel;
    
    // Clamp latitude
    if (g_target_lat > 85.0511) g_target_lat = 85.0511;
    if (g_target_lat < -85.0511) g_target_lat = -85.0511;
    
    // Wrap longitude
    while (g_target_lon > 180.0) g_target_lon -= 360.0;
    while (g_target_lon < -180.0) g_target_lon += 360.0;
    
    // Reset offsets after converting to lat/lon
    map_state.offset_x = 0;
    map_state.offset_y = 0;
}

void render_map(void) {
    // Start rendering frame
    u64 t_map = perf_now(); // PERF
    C3D_FrameBegin(C3D_FRAME_SYNCDRAW);
    perf_add(PERF_SYNC, perf_now() - t_map); // PERF
    C2D_TextBufClear(g_ui_text_buf);

    // Show QR code on top screen while pairing, or on the settings GPS tab
    bool show_qr = g_qr_valid &&
                   (g_screen_mode == APP_SCREEN_PAIR ||
                    (g_screen_mode == APP_SCREEN_SETTINGS && g_settings_tab == SETTINGS_TAB_GPS));

    // Render top screen
    if (show_qr) {
        C2D_TargetClear(top_screen, C2D_Color32f(1.0f, 1.0f, 1.0f, 1.0f));
        C2D_SceneBegin(top_screen);
        render_qr_top_screen();
    } else if (g_screen_mode == APP_SCREEN_ABOUT) {
        C2D_TargetClear(top_screen, C2D_Color32f(0.05f, 0.07f, 0.10f, 1.0f));
        C2D_SceneBegin(top_screen);
        render_about_top();
    } else {
        if (g_night_mode) {
            C2D_TargetClear(top_screen, C2D_Color32f(0.05f, 0.06f, 0.08f, 1.0f));
        } else {
            C2D_TargetClear(top_screen, C2D_Color32f(0.7f, 0.8f, 1.0f, 1.0f));
        }
        C2D_SceneBegin(top_screen);

        if (g_retro_nav && g_birdseye_ok) {
            BirdseyeView view;
            memset(&view, 0, sizeof(view));
            view.lat = map_state.lat;
            view.lon = map_state.lon;
            view.heading_deg = g_retro_heading;
            view.zoom = map_state.zoom;
            view.night = g_night_mode;
            if (nav_is_active()) {
                view.route = nav_route();
                view.route_segment = nav_state()->segment;
            }

            // With no 3D data where the car is, the tilted tile view is better than
            // an empty sky.
            Map3DStats m3;
            memset(&m3, 0, sizeof(m3));
            if (map3d_active()) map3d_stats(&m3);
            if (map3d_active() && m3.tiles_loaded > 0) {
                C2D_Flush();
                u64 t_3d = perf_now(); // PERF
                map3d_draw(top_screen, 0.0f);
                perf_add(PERF_3D, perf_now() - t_3d); // PERF
                C2D_Prepare();
                C2D_SceneBegin(top_screen);
            } else {
                u64 t_bev = perf_now(); // PERF
                map_birdseye_render(&view);
                perf_add(PERF_BIRDSEYE, perf_now() - t_bev); // PERF
                C2D_Prepare();
            }
            navi_retro_draw_top(&g_navi);
            alerts_ui_draw_banner(alerts_app_result(), g_use_mph, 6.0f, 48.0f);
            render_attribution();
        } else {
            bool rotate = g_heading_up && map_state.gps_tracking && g_speedo.has_heading;
            if (rotate) {
                // Turn the world around the screen centre. The tile grid then has to
                // cover the screen's diagonal rather than just its rectangle.
                C2D_Flush();
                C2D_ViewReset();
                C2D_ViewTranslate(SCREEN_WIDTH_TOP / 2.0f, SCREEN_HEIGHT_TOP / 2.0f);
                C2D_ViewRotateDegrees(-g_speedo.heading_deg);
                C2D_ViewTranslate(-SCREEN_WIDTH_TOP / 2.0f, -SCREEN_HEIGHT_TOP / 2.0f);

                u64 t_tiles = perf_now(); // PERF
                map_tiles_render(map_state.lat, map_state.lon, map_state.zoom,
                                 (SCREEN_WIDTH_TOP - ROTATED_VIEW_SIZE) / 2,
                                 (SCREEN_HEIGHT_TOP - ROTATED_VIEW_SIZE) / 2,
                                 ROTATED_VIEW_SIZE, ROTATED_VIEW_SIZE, false);
                perf_add(PERF_TILES, perf_now() - t_tiles); // PERF
            } else {
                u64 t_tiles = perf_now(); // PERF
                map_tiles_render(map_state.lat, map_state.lon, map_state.zoom,
                                map_state.offset_x, map_state.offset_y,
                                SCREEN_WIDTH_TOP, SCREEN_HEIGHT_TOP, !map_state.gps_tracking);
                perf_add(PERF_TILES, perf_now() - t_tiles); // PERF
            }

            render_route_overlay(map_state.lat, map_state.lon, map_state.zoom, SCREEN_WIDTH_TOP, SCREEN_HEIGHT_TOP);
            render_gps_marker(map_state.lat, map_state.lon, map_state.zoom, SCREEN_WIDTH_TOP, SCREEN_HEIGHT_TOP);

            if (rotate) {
                C2D_Flush();
                C2D_ViewReset();
            }

            // Below the banners in depth: citro2d tests depth, so anything drawn
            // after this at a lower depth wouldn't show.
            if (g_night_mode) {
                C2D_DrawRectSolid(0.0f, 0.0f, 0.80f, (float)SCREEN_WIDTH_TOP, (float)SCREEN_HEIGHT_TOP,
                                  C2D_Color32f(0.0f, 0.0f, 0.0f, 0.35f));
            }

            const AlertsResult *alert = alerts_app_result();
            alerts_ui_draw_icons(alert, map_state.lat, map_state.lon, map_state.zoom,
                                 rotate ? g_speedo.heading_deg : 0.0f, SCREEN_WIDTH_TOP, SCREEN_HEIGHT_TOP);
            render_nav_banner();
            alerts_ui_draw_banner(alert, g_use_mph, 6.0f, nav_is_active() ? 48.0f : 6.0f);
            alerts_ui_draw_limit_sign(alert, g_use_mph, 30.0f, 208.0f, 24.0f);
            render_attribution();
        }
    }

    C2D_SceneBegin(top_screen);
    draw_status_top();

    perf_add(PERF_MAP, perf_now() - t_map); // PERF
    u64 t_ui = perf_now(); // PERF
    C2D_TargetClear(bottom_screen, C2D_Color32f(0.05f, 0.07f, 0.10f, 1.0f));
    C2D_SceneBegin(bottom_screen);
    if (g_screen_mode == APP_SCREEN_SETTINGS) {
        render_settings_panel();
    } else if (g_screen_mode == APP_SCREEN_ABOUT) {
        render_about_panel();
    } else if (g_screen_mode == APP_SCREEN_PAIR) {
        render_pair_panel();
    } else if (g_screen_mode == APP_SCREEN_PICK) {
        render_pick_panel();
    } else if (g_retro_nav && g_birdseye_ok && nav_is_active() && !g_head_unit_open) {
        skin_bg_select(SKIN_BG_NONE);
        navi_retro_draw_bottom(&g_navi);
        draw_zoom_strip((float)NAVI_ZOOM_X, (float)NAVI_ZOOM_Y, (float)NAVI_ZOOM_W, (float)NAVI_ZOOM_H);
    } else {
        render_bottom_panel();
    }

    perf_add(PERF_UI, perf_now() - t_ui); // PERF

    // End frame rendering
    u64 t_end = perf_now(); // PERF
    C3D_FrameEnd(0);
    perf_add(PERF_SYNC, perf_now() - t_end); // PERF
}

// Tracks new fixes for the speedometer and route, whichever screen is showing,
// so a trip keeps recording while the map is open and vice versa.
static void poll_gps_and_nav(void) {
    GpsFix fix;
    bool new_fix = gps_get_fix(&fix) && fix.seq != g_speedo.last_seq;

    if (!gps_has_fix()) g_followed_first_fix = false;

    // GPS2IP needs nothing from the user: as soon as there's WiFi, start looking.
    if (!g_gps_autostarted && is_connected()) {
        g_gps_autostarted = true;
        if (!gps_is_started()) gps_init();
    }

    // The first position is the moment everything starts working: go there and
    // follow it, without being asked.
    if (new_fix && !g_followed_first_fix) {
        g_followed_first_fix = true;
        if (g_screen_mode == APP_SCREEN_PAIR) g_screen_mode = APP_SCREEN_MAIN;
        follow_gps();
        set_status_message("GPS connected");
    }

    if (new_fix) {
        speedo_feed(&g_speedo, &fix);
        if (nav_on_fix(&fix)) set_status_message("Off route, recalculating");
        speak_guidance();

        AlertsInput alert_in = { fix.lat, fix.lon, g_speedo.speed_mps, g_speedo.heading_deg,
                                 g_speedo.has_heading, fix.accuracy_m, osGetTime() };
        bool routed = nav_is_active();
        alerts_app_on_fix(&alert_in, routed ? nav_route() : NULL, routed ? nav_state() : NULL);
    }
    speedo_tick(&g_speedo, osGetTime());
    speak_status();
    alerts_app_tick(osGetTime());

    switch (nav_poll_request()) {
        case NAV_REQUEST_READY:
            set_status_message(g_route_waiting ? "Route ready" : "Route updated");
            navi_retro_reset();
            if (g_route_waiting) {
                g_route_waiting = false;
                if (gps_has_fix()) {
                    follow_gps();
                } else {
                    const Route* route = nav_route();
                    set_camera_target(route->lat_e6[0] / 1000000.0, route->lon_e6[0] / 1000000.0, FOLLOW_ZOOM, true);
                }
            }
            break;
        case NAV_REQUEST_FAILED:
            g_route_waiting = false;
            set_status_message("No route found, try again");
            break;
        default:
            break;
    }

    // While GPS is live a closed lid must not suspend the app, or the phone link
    // and the trip would stop.
    aptSetSleepAllowed(!(gps_fix_age_ms() < 10000 || nav_is_active()));

    u64 now_ms = osGetTime();
    if (now_ms - g_settings_saved_ms >= SETTINGS_SAVE_INTERVAL_MS) {
        save_settings();
    }
}

// Fills in what the Japanese-style screens need and turns the map smoothly.
// The 3D city needs the Abu Dhabi pack on the SD card. It's loaded the first
// time it's wanted, so it costs nothing for anyone who doesn't use it.
// Spoken guidance, in every screen. Called once per fix, which is what
// nav_guidance_tick expects; each threshold is announced once.
static void speak_guidance(void) {
    if (g_voice_lang == VOICE_LANG_OFF) {
        nav_guidance_reset(&g_voice_guide);
        return;
    }
    if (!nav_is_active()) return;
    const NavState* nav = nav_state();
    if (nav->off_route) return;

    GuideInstruction gi;
    nav_guidance_get(nav_route(), nav, &gi);
    GuideEvent ev = nav_guidance_tick(&g_voice_guide, &gi);
    if (ev == GUIDE_EVENT_NONE) return;

    VoiceUtterance u;
    if (voice_compose((VoiceLang)g_voice_lang, &gi, ev, &u)) voice_play(&u, voice_priority_for(ev));
}

// Per frame: route start, off route, GPS lost or regained, and the break reminder.
static int speak_local_hour(void) {
    time_t now = time(NULL);
    struct tm* local = localtime(&now);
    return local ? local->tm_hour : -1;
}

static void speak_status(void) {
    if (g_voice_lang == VOICE_LANG_OFF) return;
    bool routed = nav_is_active();
    bool off = routed && nav_state()->off_route;
    GuideEvent ev = nav_guidance_status(&g_voice_guide, routed, off, gps_has_fix(), osGetTime());
    if (ev == GUIDE_EVENT_NONE) return;

    VoiceLang lang = (VoiceLang)g_voice_lang;
    VoiceUtterance u;
    bool ok = (ev == GUIDE_EVENT_START) ? voice_compose_start(lang, speak_local_hour(), &u)
                                        : voice_compose(lang, NULL, ev, &u);
    if (ok) voice_play(&u, voice_priority_for(ev));
}

// L while navigating: the next instruction, the distance left and the arrival time.
static void speak_repeat(void) {
    if (g_voice_lang == VOICE_LANG_OFF) {
        set_status_message("Choose a voice first");
        return;
    }
    if (!nav_is_active()) return;
    const NavState* nav = nav_state();
    GuideInstruction gi;
    nav_guidance_get(nav_route(), nav, &gi);
    int hour = -1, minute = -1;
    if (gi.remaining_s > 0.0f) {
        time_t arrive = time(NULL) + (time_t)gi.remaining_s;
        struct tm* lt = localtime(&arrive);
        if (lt) {
            hour = lt->tm_hour;
            minute = lt->tm_min;
        }
    }
    VoiceUtterance u;
    if (voice_compose_repeat((VoiceLang)g_voice_lang, &gi, hour, minute, &u)) voice_play(&u, VOICE_PRIO_NORMAL);
}

// "Searching for a route. Please wait." when a destination is picked.
static void speak_route_search(void) {
    if (g_voice_lang == VOICE_LANG_OFF) return;
    VoiceUtterance u;
    if (voice_compose_search((VoiceLang)g_voice_lang, &u)) voice_play(&u, VOICE_PRIO_NORMAL);
}

// The voice packs ship inside the app, like the alerts pack. A pack of a
// different size on the card is replaced, so app updates bring new clips.
static void install_voice_pack(const char* path, const u8* data, u32 size) {
    struct stat st;
    if (stat(path, &st) == 0 && st.st_size == (off_t)size) return;
    FILE* f = fopen(path, "wb");
    if (!f) return;
    // FIX: a short write (full card) left a partial file, which the size check above
    // then accepted on every later start. Remove it so the next start retries.
    bool ok = fwrite(data, 1, size, f) == size;
    if (fclose(f) != 0) ok = false;
    if (!ok) remove(path);
}

static void install_voice_packs(void) {
    mkdir("sdmc:/3ds_google_maps/voice", 0777);
    install_voice_pack("sdmc:/3ds_google_maps/voice/en.vpk", en_vpk, en_vpk_size);
    install_voice_pack("sdmc:/3ds_google_maps/voice/ja.vpk", ja_vpk, ja_vpk_size);
}

// The Abu Dhabi pack ships in the app's RomFS and is copied to the SD card, where
// map3d reads it a tile at a time. A pack of a different size on the card (an older
// one, or the small test pack) is replaced; a pack built by hand at another path is
// untouched.
static void install_geo_pack(void) {
    const char* src = "romfs:/geo/abudhabi.geo";
    struct stat in_st, out_st;
    if (stat(src, &in_st) != 0) return;
    if (stat(GEO_PACK_PATH, &out_st) == 0 && out_st.st_size == in_st.st_size) return;

    mkdir("sdmc:/3ds_google_maps/geo", 0777);
    FILE* in = fopen(src, "rb");
    if (!in) return;
    FILE* out = fopen("sdmc:/3ds_google_maps/geo/abudhabi.tmp", "wb");
    if (!out) {
        fclose(in);
        return;
    }
    static u8 buf[32 * 1024];
    size_t n;
    bool ok = true;
    while ((n = fread(buf, 1, sizeof(buf), in)) > 0) {
        if (fwrite(buf, 1, n, out) != n) { ok = false; break; }
    }
    fclose(in);
    if (fclose(out) != 0) ok = false;
    if (ok) {
        remove(GEO_PACK_PATH);
        ok = rename("sdmc:/3ds_google_maps/geo/abudhabi.tmp", GEO_PACK_PATH) == 0;
    }
    if (!ok) remove("sdmc:/3ds_google_maps/geo/abudhabi.tmp");
    log_write("[MAP3D] installed the Abu Dhabi pack: %s\n", ok ? "ok" : "failed");
}

static bool map3d_active(void) {
    if (!g_map3d) return false;
    if (!g_map3d_tried) {
        g_map3d_tried = true;
        install_geo_pack();
        if (!map3d_init(GEO_PACK_PATH)) log_write("[MAP3D] no pack at %s, using the tile view\n", GEO_PACK_PATH);
    }
    return map3d_ready();
}

static void update_retro(float dt_s) {
    bool routed = nav_is_active();
    const NavState* nav = nav_state();

    if (map3d_active()) {
        Map3DView v3;
        memset(&v3, 0, sizeof(v3));
        v3.lat = map_state.lat;
        v3.lon = map_state.lon;
        v3.heading_deg = g_retro_heading;
        v3.speed_mps = g_speedo.speed_mps;
        v3.has_fix = gps_has_fix();
        v3.route = routed ? nav_route() : NULL;
        v3.nav = routed ? nav : NULL;
        v3.next_turn_m = routed ? nav->next_turn_m : -1.0f;
        v3.night = g_night_mode;
        map3d_update(&v3, (u32)(dt_s * 1000.0f));
    }

    float target = g_speedo.has_heading ? g_speedo.heading_deg : g_retro_heading;
    if (routed && nav->on_route) target = route_segment_bearing(nav_route(), nav->segment);
    g_retro_heading = birdseye_turn_towards(g_retro_heading, target, dt_s);

    memset(&g_navi, 0, sizeof(g_navi));
    g_navi.route = routed ? nav_route() : NULL;
    g_navi.nav = routed ? nav : NULL;
    g_navi.lat = map_state.lat;
    g_navi.speed_mps = g_speedo.speed_mps;
    g_navi.has_speed = g_speedo.signal == SPEEDO_SIGNAL_OK;
    g_navi.heading_deg = g_speedo.heading_deg;
    g_navi.has_heading = g_speedo.has_heading;
    g_navi.zoom = map_state.zoom;
    g_navi.use_mph = g_use_mph;
    g_navi.night = g_night_mode;
    // Prompts are written in the language they're spoken in. Japanese unless
    // English speech was chosen.
    g_navi.japanese_labels = g_voice_lang != VOICE_LANG_EN;
    g_navi.clock_minutes = navi_retro_clock_minutes();

    bool speaking = g_voice_lang != VOICE_LANG_OFF && voice_available((VoiceLang)g_voice_lang);
    if (navi_retro_tick(&g_navi, dt_s) != ROUTE_PROMPT_NONE && !speaking) beep_play(BEEP_BUMP);
}

static void apply_alerts_setting(void) {
    static const AlertType types[] = { ALERT_CAMERA, ALERT_RED_LIGHT, ALERT_BUMP, ALERT_RUMBLE, ALERT_HAZARD };
    AlertsEngine* engine = alerts_app_engine();
    if (!engine) return;
    for (size_t i = 0; i < sizeof(types) / sizeof(types[0]); i++) {
        alerts_engine_set_type_enabled(engine, types[i], g_alerts_on);
    }
}

// The Abu Dhabi data ships inside the app, so nothing needs copying by hand. A pack
// already on the card, such as one built with tools/build_alerts.py, is left alone.
static void install_alerts_pack(void) {
    struct stat st;
    if (stat(ALERTS_PACK_PATH, &st) == 0) return;

    FILE* f = fopen(ALERTS_PACK_PATH, "wb");
    if (!f) return;
    // FIX: as for the voice packs, drop a partial write so it is retried next start.
    bool ok = fwrite(alerts_pack_bin, 1, alerts_pack_bin_size, f) == alerts_pack_bin_size;
    if (fclose(f) != 0) ok = false;
    if (!ok) remove(ALERTS_PACK_PATH);
}

static void save_settings(void) {
    AppSettings settings;
    app_settings_defaults(&settings);
    settings.use_mph = false;
    settings.speedo_smoothing = g_speedo_smoothing;
    settings.voice_lang = g_voice_lang;
    settings.map3d = g_map3d;
    settings.heading_up = g_heading_up;
    settings.night_mode = g_night_mode;
    settings.retro_nav = g_retro_nav;
    settings.alerts_on = g_alerts_on;
    settings.lat = map_state.lat;
    settings.lon = map_state.lon;
    settings.zoom = g_target_zoom;

    ensure_app_data_dir();
    app_settings_save(SETTINGS_FILE, &settings);
    g_settings_saved_ms = osGetTime();
}

static bool view_is_settled(u64 now_ms) {
    if (now_ms - g_last_draw_ms >= IDLE_REDRAW_MS) return false;
    if (now_ms - g_last_interaction_ms < IDLE_AFTER_INPUT_MS) return false;
    if (map_state.dragging || map_state.zoom != g_target_zoom) return false;
    return fabs(map_state.lat - g_target_lat) < CAMERA_SETTLED_DEG &&
           fabs(map_state.lon - g_target_lon) < CAMERA_SETTLED_DEG;
}

// Jumps straight to the current position at street level and stays with it.
// Jumping matters: easing across a whole country would request every tile on the
// way, all of them useless by the time they arrived.
static void follow_gps(void) {
    double lat, lon;
    if (!gps_get_position(&lat, &lon)) return;

    map_state.gps_tracking = true;
    map_state.dragging = false;
    set_camera_target(lat, lon, (g_target_zoom > FOLLOW_ZOOM) ? g_target_zoom : FOLLOW_ZOOM, true);
}

// One tap: starts the server if needed and shows the QR code. The screen closes
// by itself when the first position arrives.
static void open_phone_pairing(void) {
    GpsSourceMode mode = gps_get_source_mode();
    if (mode != GPS_SOURCE_HTTPS_SERVER && mode != GPS_SOURCE_AUTO) {
        start_gps_from_ui();
        return;
    }
    if (!is_connected()) {
        set_status_message("Connect the 3DS to WiFi first");
        return;
    }
    if (!gps_is_started() && !gps_init()) {
        set_status_message("GPS failed to start");
        return;
    }
    gps_allow_network_scan(true);

    char svr_url[64];
    gps_get_server_url(svr_url, sizeof(svr_url));
    g_qr_valid = svr_url[0] && qr_encode(svr_url, strlen(svr_url), g_qr_modules, &g_qr_size);
    g_pair_help = false;
    g_screen_mode = APP_SCREEN_PAIR;
}

/* The "?" button on the pairing screen, bottom right. */
#define PAIR_HELP_X 282
#define PAIR_HELP_Y 6
#define PAIR_HELP_W 34
#define PAIR_HELP_H 26

static bool pair_help_hit(int px, int py) {
    return point_in_rect(px, py, PAIR_HELP_X, PAIR_HELP_Y, PAIR_HELP_W, PAIR_HELP_H);
}

/* "?" shows the instructions and URL. While they show, a tap hides them. Other
 * touches and B close the pairing screen, as before. */
static void update_pair_input(u32 kDown, const touchPosition* touch) {
    if ((kDown & KEY_TOUCH) && pair_help_hit(touch->px, touch->py)) {
        g_pair_help = !g_pair_help;
        return;
    }
    if (g_pair_help && (kDown & KEY_TOUCH)) {
        g_pair_help = false;
        return;
    }
    if (kDown & (KEY_B | KEY_TOUCH)) {
        g_screen_mode = APP_SCREEN_MAIN;
        g_pair_help = false;
    }
}

static void render_pair_help(void) {
    const u32 white = C2D_Color32f(0.95f, 0.97f, 1.0f, 1.0f);
    const u32 soft = C2D_Color32f(0.73f, 0.82f, 0.92f, 1.0f);
    const u32 cyan = C2D_Color32f(0.60f, 0.88f, 0.98f, 1.0f);
    char url[64];

    gps_get_server_url(url, sizeof(url));
    skin_draw_card(0.0f, 0.0f, (float)SCREEN_WIDTH_BOTTOM, (float)SCREEN_HEIGHT_BOTTOM, 0.3f);
    draw_ui_text(14.0f, 12.0f, 0.56f, 0.56f, white, 0, "Connect your phone");
    draw_ui_text(14.0f, 44.0f, 0.42f, 0.42f, white, 0, "1. Scan the QR code with your phone");
    draw_ui_text(14.0f, 66.0f, 0.42f, 0.42f, white, 0, "2. Accept the security warning");
    draw_ui_text(14.0f, 88.0f, 0.42f, 0.42f, white, 0, "3. Allow location");
    draw_ui_text(14.0f, 110.0f, 0.42f, 0.42f, white, 0, "4. Keep the phone screen on");
    draw_ui_text(14.0f, 138.0f, 0.42f, 0.42f, soft, 0, "Or just open GPS2IP on your phone");
    draw_ui_text(14.0f, 162.0f, 0.38f, 0.38f, cyan, 0, url);
    draw_ui_text(14.0f, 204.0f, 0.38f, 0.38f, soft, 0, "Waiting for the phone...");

    skin_draw_button(PAIR_HELP_X, PAIR_HELP_Y, PAIR_HELP_W, PAIR_HELP_H, SKIN_BTN_ACTIVE, 0.4f);
    draw_ui_text(PAIR_HELP_X + PAIR_HELP_W / 2.0f, PAIR_HELP_Y + 6.0f, 0.46f, 0.46f,
                 skin_button_text(SKIN_BTN_ACTIVE), C2D_AlignCenter, "?");
}

/* Bottom screen: one line, the cancel hint and the "?" button. The QR code is on
 * the top screen; the instructions are behind "?". */
static void render_pair_panel(void) {
    const u32 white = C2D_Color32f(0.95f, 0.97f, 1.0f, 1.0f);

    skin_bg_select(SKIN_BG_INFO);
    if (!skin_bg_draw_bottom()) skin_draw_backdrop((float)SCREEN_WIDTH_BOTTOM, (float)SCREEN_HEIGHT_BOTTOM);

    draw_ui_text(160.0f, 96.0f, 0.74f, 0.74f, white, C2D_AlignCenter, "Scan with your phone");

    skin_draw_button(12.0f, 198.0f, 112.0f, 28.0f, SKIN_BTN_NORMAL, 0.2f);
    draw_ui_text(68.0f, 205.0f, 0.42f, 0.42f, skin_button_text(SKIN_BTN_NORMAL), C2D_AlignCenter, "B: Cancel");

    if (!g_pair_help) {
        skin_draw_button(PAIR_HELP_X, PAIR_HELP_Y, PAIR_HELP_W, PAIR_HELP_H, SKIN_BTN_NORMAL, 0.2f);
        draw_ui_text(PAIR_HELP_X + PAIR_HELP_W / 2.0f, PAIR_HELP_Y + 6.0f, 0.46f, 0.46f,
                     skin_button_text(SKIN_BTN_NORMAL), C2D_AlignCenter, "?");
    } else {
        render_pair_help();
    }
}

static void start_gps_from_ui(void) {
    if (gps_is_started()) {
        set_status_message(gps_is_connected() ? "GPS already connected" : "Still looking for GPS");
    } else if (gps_init()) {
        set_status_message("GPS started");
    } else {
        set_status_message("GPS failed to start");
    }
}

static void format_distance(char* out, size_t out_size, float metres) {
    if (g_use_mph) {
        float miles = metres / 1609.344f;
        if (miles >= 0.1f) snprintf(out, out_size, "%.1f mi", (double)miles);
        else snprintf(out, out_size, "%d yd", ((int)(metres * 1.09361f) / 10) * 10);
    } else if (metres >= 1000.0f) {
        snprintf(out, out_size, "%.1f km", (double)(metres / 1000.0f));
    } else {
        snprintf(out, out_size, "%d m", ((int)metres / 10) * 10);
    }
}

// The phone is linked even when its last fix is old, so the speedometer can
// tell "no GPS signal" apart from "no phone".
static bool phone_linked(void) {
    GpsStatus st;
    gps_get_status(&st);
    switch (st.code) {
        case GPS_STATUS_PAGE_WAITING:
        case GPS_STATUS_APP_NO_FIX:
        case GPS_STATUS_LIVE_APP:
        case GPS_STATUS_LIVE_BROWSER:
        case GPS_STATUS_LIVE_SIM:
            return true;
        default:
            return false;
    }
}

static void render_speedo_screens(void) {
    skin_bg_select(SKIN_BG_NONE);
    C3D_FrameBegin(C3D_FRAME_SYNCDRAW);
    C2D_TextBufClear(g_ui_text_buf);

    C2D_TargetClear(top_screen, C2D_Color32(0, 0, 0, 255));
    C2D_SceneBegin(top_screen);
    speedo_ui_draw_top(&g_speedo, false);
    draw_status_top();

    static const char* const source_names[] = { "Phone app", "Phone page", "Simulated", "Phone" };
    C2D_TargetClear(bottom_screen, C2D_Color32(0, 0, 0, 255));
    C2D_SceneBegin(bottom_screen);
    speedo_ui_draw_bottom(&g_speedo, false,
                          phone_linked(),
                          source_names[gps_get_source_mode()]);

    C3D_FrameEnd(0);
}

static void update_speedo_input(u32 kDown, const touchPosition* touch) {
    SpeedoAction action = SPEEDO_ACTION_NONE;

    if (kDown & KEY_B) action = SPEEDO_ACTION_BACK;
    if (kDown & KEY_X) action = SPEEDO_ACTION_SMOOTHING;
    if (kDown & KEY_TOUCH) action = speedo_ui_hit_test(touch->px, touch->py);

    switch (action) {
        case SPEEDO_ACTION_BACK:
            g_screen_mode = APP_SCREEN_MAIN;
            break;
        case SPEEDO_ACTION_SMOOTHING:
            g_speedo_smoothing = (g_speedo_smoothing + 1) % 3;
            speedo_set_smoothing(&g_speedo, g_speedo_smoothing);
            save_settings();
            break;
        case SPEEDO_ACTION_RESET:
            speedo_reset_trip(&g_speedo);
            break;
        default:
            break;
    }
}

static void draw_turn_arrow(float cx, float cy, RouteTurn turn) {
    static const float angles[] = { 0.0f, 45.0f, 90.0f, 135.0f, 180.0f, -135.0f, -90.0f, -45.0f };
    const u32 white = C2D_Color32f(1.0f, 1.0f, 1.0f, 1.0f);

    if (turn == ROUTE_TURN_ARRIVE) {
        C2D_DrawCircleSolid(cx, cy, 0.9f, 11.0f, white);
        C2D_DrawCircleSolid(cx, cy, 0.91f, 5.0f, C2D_Color32f(0.10f, 0.36f, 0.62f, 1.0f));
        return;
    }

    float a = angles[turn] * (float)M_PI / 180.0f;
    float dx = sinf(a), dy = -cosf(a);
    float tip_x = cx + dx * 15.0f, tip_y = cy + dy * 15.0f;
    float base_x = cx + dx * 3.0f, base_y = cy + dy * 3.0f;

    C2D_DrawLine(cx, cy + 14.0f, white, cx, cy, white, 5.0f, 0.9f);
    C2D_DrawLine(cx, cy, white, base_x, base_y, white, 5.0f, 0.9f);
    C2D_DrawTriangle(tip_x, tip_y, white,
                     base_x - dy * 9.0f, base_y + dx * 9.0f, white,
                     base_x + dy * 9.0f, base_y - dx * 9.0f, white, 0.9f);
}

static void render_nav_banner(void) {
    if (!nav_is_active()) return;

    const Route* route = nav_route();
    const NavState* nav = nav_state();
    if (route->step_count == 0) return;

    char dist[24];
    char line[96];
    const RouteStep* step = &route->steps[nav->next_step];
    const u32 white = C2D_Color32f(1.0f, 1.0f, 1.0f, 1.0f);

    u32 fill = nav->off_route ? C2D_Color32f(0.62f, 0.26f, 0.12f, 0.92f)
                              : C2D_Color32f(0.10f, 0.36f, 0.62f, 0.92f);
    C2D_DrawRectSolid(0.0f, 0.0f, 0.85f, (float)SCREEN_WIDTH_TOP, 44.0f, fill);

    if (nav->off_route) {
        draw_ui_text(12.0f, 13.0f, 0.6f, 0.6f, white, 0, "Off route, recalculating");
        return;
    }

    draw_turn_arrow(26.0f, 22.0f, nav->arrived ? ROUTE_TURN_ARRIVE : step->turn);
    if (nav->arrived) {
        draw_ui_text(54.0f, 13.0f, 0.6f, 0.6f, white, 0, "You have arrived");
        return;
    }
    format_distance(dist, sizeof(dist), nav->next_turn_m);
    snprintf(line, sizeof(line), "%s", dist);
    draw_ui_text(54.0f, 3.0f, 0.62f, 0.62f, white, 0, line);
    draw_ui_text(54.0f, 24.0f, 0.46f, 0.46f, white, 0, step->text);
}

// Required by the tile licences, and visible on every map view.
static void render_attribution(void) {
    const char* text = "\xC2\xA9 OpenStreetMap contributors";
    C2D_DrawRectSolid(SCREEN_WIDTH_TOP - 136.0f, SCREEN_HEIGHT_TOP - 12.0f, 0.85f, 136.0f, 12.0f,
                      C2D_Color32f(1.0f, 1.0f, 1.0f, 0.6f));
    draw_ui_text(SCREEN_WIDTH_TOP - 3.0f, SCREEN_HEIGHT_TOP - 11.0f, 0.34f, 0.34f,
                 C2D_Color32f(0.1f, 0.1f, 0.1f, 1.0f), C2D_AlignRight, text);
}

// Latest position, with accuracy circle and direction of travel. Grey means the
// fix is old, so a stopped feed can't be mistaken for standing still.
static void render_gps_marker(double center_lat, double center_lon, int zoom, int screen_width, int screen_height) {
    GpsFix fix;
    if (!gps_get_fix(&fix)) return;

    int center_px, center_py, px, py;
    lat_lon_to_pixel(center_lat, center_lon, zoom, &center_px, &center_py);
    double marker_lat = fix.lat;
    double marker_lon = fix.lon;
    (void)gps_get_predicted_position(&marker_lat, &marker_lon);
    lat_lon_to_pixel(marker_lat, marker_lon, zoom, &px, &py);

    float x = (float)(px - center_px + screen_width / 2);
    float y = (float)(py - center_py + screen_height / 2);

    bool stale = gps_fix_age_ms() > GPS_MARKER_STALE_MS;
    u32 dot = stale ? C2D_Color32f(0.55f, 0.57f, 0.60f, 1.0f) : C2D_Color32f(0.13f, 0.47f, 0.95f, 1.0f);

    if (fix.accuracy_m > 0.0f) {
        double metres_per_pixel = 40075016.686 * cos(fix.lat * M_PI / 180.0) / (double)(TILE_SIZE << zoom);
        float radius = (float)((double)fix.accuracy_m / metres_per_pixel);
        if (radius >= 8.0f && radius < 200.0f) {
            C2D_DrawCircleSolid(x, y, 0.70f, radius, C2D_Color32f(0.13f, 0.47f, 0.95f, 0.18f));
        }
    }

    float heading = g_speedo.has_heading ? g_speedo.heading_deg : -1.0f;
    if (heading >= 0.0f && !stale) {
        float a = heading * (float)M_PI / 180.0f;
        float dx = sinf(a), dy = -cosf(a);
        C2D_DrawTriangle(x + dx * 17.0f, y + dy * 17.0f, dot,
                         x - dy * 8.0f, y + dx * 8.0f, dot,
                         x + dy * 8.0f, y - dx * 8.0f, dot, 0.72f);
    }

    C2D_DrawCircleSolid(x, y, 0.73f, 8.0f, C2D_Color32f(1.0f, 1.0f, 1.0f, 1.0f));
    C2D_DrawCircleSolid(x, y, 0.74f, 6.0f, dot);
}

void ui_text(float x, float y, float scale, u32 color, u32 flags, const char* text) {
    draw_ui_text(x, y, scale, scale, color, flags, text);
}

/* Labels were parsed again every frame. Short strings are now parsed once into a
 * second buffer and reused until the buffer fills, when it is flushed. That is
 * most of the bottom-panel and settings text on Old 3DS, where parsing costs
 * CPU that the 268 MHz core lacks. Long strings still take the per-frame path. */
#define UI_TEXT_CACHE_ENTRIES 40
#define UI_TEXT_CACHE_KEY     96
#define UI_TEXT_CACHE_GLYPHS  1536

typedef struct {
    char key[UI_TEXT_CACHE_KEY];
    C2D_Text text;
} UiTextCacheEntry;

static C2D_TextBuf g_ui_cache_buf = NULL;
static UiTextCacheEntry g_ui_cache[UI_TEXT_CACHE_ENTRIES];
static int g_ui_cache_count = 0;
static size_t g_ui_cache_glyphs = 0;

static void ui_text_cache_flush(void) {
    if (g_ui_cache_buf) C2D_TextBufClear(g_ui_cache_buf);
    g_ui_cache_count = 0;
    g_ui_cache_glyphs = 0;
}

static C2D_Text* ui_text_cached(const char* text) {
    size_t len = strlen(text);
    if (len >= UI_TEXT_CACHE_KEY) return NULL;
    if (!g_ui_cache_buf) g_ui_cache_buf = C2D_TextBufNew(UI_TEXT_CACHE_GLYPHS);
    if (!g_ui_cache_buf) return NULL;

    for (int i = 0; i < g_ui_cache_count; i++) {
        if (strcmp(g_ui_cache[i].key, text) == 0) return &g_ui_cache[i].text;
    }
    if (g_ui_cache_count == UI_TEXT_CACHE_ENTRIES || g_ui_cache_glyphs + len > UI_TEXT_CACHE_GLYPHS) {
        ui_text_cache_flush();
    }

    UiTextCacheEntry* e = &g_ui_cache[g_ui_cache_count++];
    strcpy(e->key, text);
    C2D_TextParse(&e->text, g_ui_cache_buf, text);
    C2D_TextOptimize(&e->text);
    g_ui_cache_glyphs += len;
    return &e->text;
}

static void draw_ui_text(float x, float y, float scale_x, float scale_y, u32 color, u32 flags, const char* text) {
    C2D_Text parsed;

    if (!g_ui_text_buf || !text || !text[0]) return;

    C2D_Text* cached = ui_text_cached(text);
    if (cached) {
        C2D_DrawText(cached, flags | C2D_WithColor, x, y, 0.92f, scale_x, scale_y, color);
        return;
    }

    C2D_TextParse(&parsed, g_ui_text_buf, text);
    C2D_TextOptimize(&parsed);
    C2D_DrawText(&parsed, flags | C2D_WithColor, x, y, 0.92f, scale_x, scale_y, color);
}

/* The code alone on the top screen: as large as the 240 lines allow, with a whole
 * number of pixels per module and the 4-module quiet zone. Only the code's own box
 * is white; the rest of the screen stays dark. */
static void render_qr_top_screen(void) {
    if (!g_qr_valid || g_qr_size == 0) return;

    const int quiet = 4;
    int total_mods = g_qr_size + 2 * quiet;
    int px = SCREEN_HEIGHT_TOP / total_mods;
    if (px < 1) px = 1;
    int side = total_mods * px;
    int x0 = (SCREEN_WIDTH_TOP - side) / 2;
    int y0 = (SCREEN_HEIGHT_TOP - side) / 2;

    C2D_DrawRectSolid(0.0f, 0.0f, 0.0f, (float)SCREEN_WIDTH_TOP, (float)SCREEN_HEIGHT_TOP,
                      C2D_Color32f(0.02f, 0.03f, 0.07f, 1.0f));
    C2D_DrawRectSolid((float)x0, (float)y0, 0.1f, (float)side, (float)side,
                      C2D_Color32f(1.0f, 1.0f, 1.0f, 1.0f));

    for (int r = 0; r < g_qr_size; r++) {
        for (int c = 0; c < g_qr_size; c++) {
            if (g_qr_modules[r * g_qr_size + c]) {
                C2D_DrawRectSolid((float)(x0 + (c + quiet) * px), (float)(y0 + (r + quiet) * px), 0.2f,
                                  (float)px, (float)px, C2D_Color32f(0.0f, 0.0f, 0.0f, 1.0f));
            }
        }
    }
}

static SettingsHitTarget get_settings_hit(const touchPosition* touch) {
    if (!touch) return SETTINGS_HIT_NONE;

    /* Close button — top-right header area */
    if (point_in_rect(touch->px, touch->py, 246, 10, 62, 24)) return SETTINGS_HIT_CLOSE;

    /* Tabs: x = 6 + i*62, w = 58, y = 50, h = 24. About sits at the end of the strip. */
    if (point_in_rect(touch->px, touch->py,   6, 50, 58, 24)) return SETTINGS_HIT_TAB_DISPLAY;
    if (point_in_rect(touch->px, touch->py,  68, 50, 58, 24)) return SETTINGS_HIT_TAB_VOICE;
    if (point_in_rect(touch->px, touch->py, 130, 50, 58, 24)) return SETTINGS_HIT_TAB_GPS;
    if (point_in_rect(touch->px, touch->py, 192, 50, 58, 24)) return SETTINGS_HIT_ABOUT;

    switch (g_settings_tab) {
        case SETTINGS_TAB_DISPLAY:
            if (point_in_rect(touch->px, touch->py,  12,  86, 142, 42)) return SETTINGS_HIT_NAVI_VIEW;
            if (point_in_rect(touch->px, touch->py, 166,  86, 142, 42)) return SETTINGS_HIT_ALERTS;
            if (point_in_rect(touch->px, touch->py,  12, 132, 142, 42)) return SETTINGS_HIT_SD_CACHE;
            if (point_in_rect(touch->px, touch->py, 166, 132, 142, 42)) return SETTINGS_HIT_CLEAR_CACHE;
            if (point_in_rect(touch->px, touch->py,  12, 178, 296, 42)) return SETTINGS_HIT_DOWNLOAD_REGION;
            break;
        case SETTINGS_TAB_VOICE:
            if (point_in_rect(touch->px, touch->py, 12, 86, 296, 56)) return SETTINGS_HIT_VOICE_CYCLE;
            if (point_in_rect(touch->px, touch->py, 12, 150, 296, 56)) return SETTINGS_HIT_VOICE_TEST;
            break;
        case SETTINGS_TAB_GPS:
            /* [Client] / [Auto] / [Sim] source mode buttons */
            if (point_in_rect(touch->px, touch->py, 152, 101, 48, 28)) return SETTINGS_HIT_GPS_MODE_CLIENT;
            if (point_in_rect(touch->px, touch->py, 204, 101, 48, 28)) return SETTINGS_HIT_GPS_MODE_SERVER;
            if (point_in_rect(touch->px, touch->py, 256, 101, 44, 28)) return SETTINGS_HIT_GPS_MODE_SIM;
            /* Info / start-stop card */
            if (point_in_rect(touch->px, touch->py, 12, 150, 296, 74)) return SETTINGS_HIT_GPS_START_STOP;
            break;
        default:
            break;
    }

    return SETTINGS_HIT_NONE;
}

static void apply_settings_hit(SettingsHitTarget hit) {
    if (hit == SETTINGS_HIT_NONE) return;

    g_last_settings_hit = hit;
    g_last_settings_hit_ms = osGetTime();

    switch (hit) {
        case SETTINGS_HIT_CLOSE:
            close_menu("Closed settings");
            break;
        case SETTINGS_HIT_TAB_DISPLAY:
            g_settings_tab = SETTINGS_TAB_DISPLAY;
            break;
        case SETTINGS_HIT_TAB_VOICE:
            g_settings_tab = SETTINGS_TAB_VOICE;
            break;
        case SETTINGS_HIT_TAB_GPS:
            g_settings_tab = SETTINGS_TAB_GPS;
            break;
        case SETTINGS_HIT_ABOUT:
            about_open();
            break;
        case SETTINGS_HIT_NAVI_VIEW:
            /* Tile view and 3D city, one or the other. */
            if (!g_map3d) {
                g_map3d = true;
                if (!map3d_active()) {
                    g_map3d = false;
                    set_status_message("No 3D city data on the SD card");
                    break;
                }
            } else {
                g_map3d = false;
            }
            set_status_message(g_map3d ? "Navi view: 3D city" : "Navi view: tile");
            save_settings();
            break;
        case SETTINGS_HIT_VOICE_CYCLE:
            g_voice_lang = (g_voice_lang + 1) % 3;
            voice_set_language((VoiceLang)g_voice_lang);
            nav_guidance_reset(&g_voice_guide);
            set_status_message(g_voice_lang == VOICE_LANG_EN ? "Voice: English" :
                               g_voice_lang == VOICE_LANG_JA ? "Voice: Japanese" : "Voice off");
            save_settings();
            break;
        case SETTINGS_HIT_VOICE_TEST: {
            GuideInstruction gi;
            memset(&gi, 0, sizeof(gi));
            gi.phase = GUIDE_PHASE_ARRIVED;
            gi.turn = GUIDE_TURN_ARRIVE;
            gi.step = -1;
            gi.road_name = "";
            gi.exit_ref = "";
            VoiceUtterance u;
            if (g_voice_lang == VOICE_LANG_OFF) {
                set_status_message("Choose a voice first");
            } else if (!voice_available((VoiceLang)g_voice_lang)) {
                set_status_message("Voice still loading, or no sound");
            } else if (voice_compose((VoiceLang)g_voice_lang, &gi, GUIDE_EVENT_ARRIVED, &u)) {
                voice_play(&u, VOICE_PRIO_NORMAL);
            }
            break;
        }
        case SETTINGS_HIT_ALERTS:
            g_alerts_on = !g_alerts_on;
            apply_alerts_setting();
            set_status_message(g_alerts_on ? "Road alerts on" : "Road alerts off");
            save_settings();
            break;
        case SETTINGS_HIT_SD_CACHE:
            network_set_disk_cache_enabled(!network_get_disk_cache_enabled());
            set_status_message(network_get_disk_cache_enabled() ? "SD cache ON" : "SD cache OFF");
            break;
        case SETTINGS_HIT_CLEAR_CACHE:
            if (network_clear_disk_tile_cache()) {
                set_status_message("SD cache cleared");
            } else {
                set_status_message("SD cache clear failed");
            }
            break;
        case SETTINGS_HIT_DOWNLOAD_REGION:
            open_offline_download();
            break;

        /* ---- GPS tab -------------------------------------------------- */
        case SETTINGS_HIT_GPS_MODE_CLIENT:
            gps_cleanup();
            gps_set_source_mode(GPS_SOURCE_NMEA_CLIENT);
            g_qr_valid = false;
            set_status_message("GPS: NMEA TCP client mode");
            break;
        case SETTINGS_HIT_GPS_MODE_SIM:
            gps_cleanup();
            gps_set_source_mode(GPS_SOURCE_SIMULATED);
            g_qr_valid = false;
            gps_init();
            set_status_message("GPS: simulated drive");
            break;
        case SETTINGS_HIT_GPS_MODE_SERVER:
            log_write("[SETTINGS] Server button tapped\n");
            gps_cleanup();
            gps_set_source_mode(GPS_SOURCE_AUTO);
            g_qr_valid = false;
            /* Auto-start the server so the QR code appears immediately */
            log_write("[SETTINGS] Calling gps_init() for HTTPS server...\n");
            if (gps_init()) {
                log_write("[SETTINGS] gps_init() succeeded\n");
                char svr_url[64];
                gps_get_server_url(svr_url, sizeof(svr_url));
                log_write("[SETTINGS] server URL = '%s'\n", svr_url);
                if (svr_url[0] && qr_encode(svr_url, strlen(svr_url),
                                             g_qr_modules, &g_qr_size)) {
                    g_qr_valid = true;
                    log_write("[SETTINGS] QR code generated, size=%d\n", g_qr_size);
                } else {
                    log_write("[SETTINGS] QR encode FAILED (url='%s', len=%d)\n", svr_url, (int)strlen(svr_url));
                }
                set_status_message(svr_url[0] ? svr_url : "GPS server started");
            } else {
                log_write("[SETTINGS] gps_init() FAILED\n");
                set_status_message("GPS server failed to start");
            }
            break;
        case SETTINGS_HIT_GPS_START_STOP:
            log_write("[SETTINGS] GPS start/stop card tapped, mode=%d connected=%d\n",
                      gps_get_source_mode(), gps_is_connected());
            if (gps_get_source_mode() == GPS_SOURCE_AUTO) {
                if (gps_is_connected()) {
                    log_write("[SETTINGS] Stopping GPS server\n");
                    gps_cleanup();
                    g_qr_valid = false;
                    set_status_message("GPS server stopped");
                } else {
                    log_write("[SETTINGS] Starting GPS server via start/stop card\n");
                    if (gps_init()) {
                        log_write("[SETTINGS] gps_init() succeeded (start/stop)\n");
                        char svr_url[64];
                        gps_get_server_url(svr_url, sizeof(svr_url));
                        log_write("[SETTINGS] server URL = '%s'\n", svr_url);
                        if (svr_url[0] && qr_encode(svr_url, strlen(svr_url),
                                                     g_qr_modules, &g_qr_size)) {
                            g_qr_valid = true;
                            log_write("[SETTINGS] QR generated, size=%d\n", g_qr_size);
                        } else {
                            log_write("[SETTINGS] QR encode FAILED\n");
                        }
                        set_status_message(svr_url[0] ? svr_url : "GPS server started");
                    } else {
                        log_write("[SETTINGS] gps_init() FAILED (start/stop)\n");
                        set_status_message("GPS server failed to start");
                    }
                }
            }
            break;
        default:
            break;
    }
}

/* Settings chrome: a button is "on" (cyan) when its value is set, else pressed
 * (light) for a moment after a touch, else plain navy. */
static SkinButtonState btn_state(bool on, bool pressed) {
    if (on) return SKIN_BTN_ACTIVE;
    return pressed ? SKIN_BTN_PRESSED : SKIN_BTN_NORMAL;
}

/* A card that lights up while its row is touched. */
static void draw_card_state(float x, float y, float w, float h, bool pressed) {
    skin_draw_card(x, y, w, h, 0.2f);
    if (pressed) C2D_DrawRectSolid(x, y, 0.22f, w, h, C2D_Color32f(0.45f, 0.85f, 1.0f, 0.22f));
}

/* Settings: three tabs (Display, Voice, GPS) and About at the end of the tab strip.
 * The rectangles are the ones get_settings_hit() uses, so touch targets match. */
static void draw_value_row(float x, float y, float w, float h, const char* title, const char* value,
                           SkinButtonState st, bool pressed) {
    const u32 white = C2D_Color32f(0.96f, 0.98f, 1.0f, 1.0f);
    const u32 soft = C2D_Color32f(0.72f, 0.82f, 0.90f, 1.0f);
    draw_card_state(x, y, w, h, pressed);
    draw_ui_text(x + 12.0f, y + 12.0f, 0.40f, 0.40f, white, 0, title);
    if (value) {
        skin_draw_button(x + w - 62.0f, y + 11.0f, 52.0f, 20.0f, st, 0.3f);
        draw_ui_text(x + w - 36.0f, y + 14.0f, 0.30f, 0.30f, skin_button_text(st), C2D_AlignCenter, value);
    } else {
        draw_ui_text(x + 12.0f, y + 25.0f, 0.30f, 0.30f, soft, 0, "Save map tiles for offline use");
    }
}

static void render_settings_panel(void) {
    static const char* tab_names[SETTINGS_TAB_COUNT] = { "Display", "Voice", "GPS" };
    static const char* tab_hints[SETTINGS_TAB_COUNT] = {
        "Map view, road alerts and saved tiles",
        "Spoken guidance",
        "Where the position comes from"
    };
    const u32 white = C2D_Color32f(0.96f, 0.98f, 1.0f, 1.0f);
    const u32 soft = C2D_Color32f(0.72f, 0.82f, 0.90f, 1.0f);
    const u32 cyan = C2D_Color32f(0.60f, 0.88f, 0.98f, 1.0f);
    const u32 dim = C2D_Color32f(0.56f, 0.62f, 0.70f, 1.0f);
    u64 now_ms = osGetTime();
    char line[128];

    skin_bg_select(SKIN_BG_DEST);
    if (!skin_bg_draw_bottom()) skin_draw_backdrop((float)SCREEN_WIDTH_BOTTOM, (float)SCREEN_HEIGHT_BOTTOM);

    skin_draw_header((float)SCREEN_WIDTH_BOTTOM, 42.0f, 0.1f);
    draw_ui_text(14.0f, 8.0f, 0.52f, 0.52f, white, 0, "S E T T I N G S");
    draw_ui_text(14.0f, 27.0f, 0.30f, 0.30f, soft, 0, tab_hints[g_settings_tab]);

    /* Back, top right: the same hit area as get_settings_hit(). */
    {
        bool pressed = is_recent_settings_hit(SETTINGS_HIT_CLOSE, now_ms);
        SkinButtonState st = pressed ? SKIN_BTN_PRESSED : SKIN_BTN_NORMAL;
        skin_draw_button(246.0f, 9.0f, 62.0f, 26.0f, st, 0.2f);
        draw_ui_text(277.0f, 15.0f, 0.42f, 0.42f, skin_button_text(st), C2D_AlignCenter, "Back");
    }

    /* Tab strip under the header: tabs at x = 6 + i*62, w = 58, then About. */
    C2D_DrawRectSolid(0.0f, 42.0f, 0.1f, (float)SCREEN_WIDTH_BOTTOM, 38.0f, C2D_Color32f(0.02f, 0.04f, 0.12f, 0.80f));
    C2D_DrawRectSolid(0.0f, 79.0f, 0.15f, (float)SCREEN_WIDTH_BOTTOM, 1.0f, C2D_Color32f(0.30f, 0.85f, 1.0f, 0.90f));
    for (int i = 0; i < SETTINGS_TAB_COUNT; i++) {
        float x = 6.0f + (float)i * 62.0f;
        bool selected = (i == g_settings_tab);
        bool pressed = (i == SETTINGS_TAB_DISPLAY && is_recent_settings_hit(SETTINGS_HIT_TAB_DISPLAY, now_ms)) ||
                       (i == SETTINGS_TAB_VOICE   && is_recent_settings_hit(SETTINGS_HIT_TAB_VOICE, now_ms)) ||
                       (i == SETTINGS_TAB_GPS     && is_recent_settings_hit(SETTINGS_HIT_TAB_GPS, now_ms));
        SkinButtonState st = selected ? SKIN_BTN_ACTIVE : (pressed ? SKIN_BTN_PRESSED : SKIN_BTN_NORMAL);
        skin_draw_button(x, 50.0f, 58.0f, 24.0f, st, 0.2f);
        draw_ui_text(x + 29.0f, 56.0f, 0.38f, 0.38f, skin_button_text(st), C2D_AlignCenter, tab_names[i]);
    }
    {
        bool pressed = is_recent_settings_hit(SETTINGS_HIT_ABOUT, now_ms);
        SkinButtonState st = pressed ? SKIN_BTN_PRESSED : SKIN_BTN_NORMAL;
        skin_draw_button(192.0f, 50.0f, 58.0f, 24.0f, st, 0.2f);
        draw_ui_text(221.0f, 56.0f, 0.38f, 0.38f, skin_button_text(st), C2D_AlignCenter, "About");
    }

    if (g_settings_tab == SETTINGS_TAB_DISPLAY) {
        bool cache_on = network_get_disk_cache_enabled();
        draw_value_row(12.0f, 86.0f, 142.0f, 42.0f, "Navi view", g_map3d ? "3D city" : "Tiles",
                       btn_state(g_map3d, false), is_recent_settings_hit(SETTINGS_HIT_NAVI_VIEW, now_ms));
        draw_value_row(166.0f, 86.0f, 142.0f, 42.0f, "Road alerts", g_alerts_on ? "On" : "Off",
                       btn_state(g_alerts_on, false), is_recent_settings_hit(SETTINGS_HIT_ALERTS, now_ms));
        draw_value_row(12.0f, 132.0f, 142.0f, 42.0f, "SD cache", cache_on ? "On" : "Off",
                       btn_state(cache_on, false), is_recent_settings_hit(SETTINGS_HIT_SD_CACHE, now_ms));
        draw_value_row(166.0f, 132.0f, 142.0f, 42.0f, "Clear cache", "Clear",
                       btn_state(false, is_recent_settings_hit(SETTINGS_HIT_CLEAR_CACHE, now_ms)),
                       is_recent_settings_hit(SETTINGS_HIT_CLEAR_CACHE, now_ms));
        draw_value_row(12.0f, 178.0f, 296.0f, 42.0f, "Download region", NULL, SKIN_BTN_NORMAL,
                       is_recent_settings_hit(SETTINGS_HIT_DOWNLOAD_REGION, now_ms));
    } else if (g_settings_tab == SETTINGS_TAB_VOICE) {
        bool cycle_pressed = is_recent_settings_hit(SETTINGS_HIT_VOICE_CYCLE, now_ms);
        bool test_pressed = is_recent_settings_hit(SETTINGS_HIT_VOICE_TEST, now_ms);
        static const char* const voice_names[] = { "Off", "English", "\xE6\x97\xA5\xE6\x9C\xAC\xE8\xAA\x9E" };
        VoiceLang lang = (VoiceLang)g_voice_lang;

        draw_card_state(12.0f, 86.0f, 296.0f, 56.0f, cycle_pressed);
        draw_ui_text(24.0f, 98.0f, 0.46f, 0.46f, white, 0, "Voice guidance");
        draw_ui_text(24.0f, 120.0f, 0.32f, 0.32f, soft, 0, "Tap to change. Prompts are spoken and shown");
        SkinButtonState voice_st = btn_state(lang != VOICE_LANG_OFF, false);
        skin_draw_button(214.0f, 99.0f, 82.0f, 28.0f, voice_st, 0.3f);
        draw_ui_text(255.0f, 105.0f, 0.42f, 0.42f, skin_button_text(voice_st), C2D_AlignCenter,
                     voice_names[g_voice_lang >= 0 && g_voice_lang <= 2 ? g_voice_lang : 0]);

        draw_card_state(12.0f, 150.0f, 296.0f, 56.0f, test_pressed);
        draw_ui_text(24.0f, 162.0f, 0.46f, 0.46f, white, 0, "Test the voice");
        draw_ui_text(24.0f, 184.0f, 0.32f, 0.32f, soft, 0,
                     lang == VOICE_LANG_OFF ? "Voice is off" :
                     (voice_available(lang) ? "Ready" : "Loading, or no sound service"));
    } else { /* SETTINGS_TAB_GPS */
        bool client_mode   = (gps_get_source_mode() == GPS_SOURCE_NMEA_CLIENT);
        bool server_mode   = (gps_get_source_mode() == GPS_SOURCE_AUTO);
        bool sim_mode      = (gps_get_source_mode() == GPS_SOURCE_SIMULATED);
        bool svr_running   = gps_is_connected(); /* in server mode = gps_server_is_running() */
        bool cli_pressed   = is_recent_settings_hit(SETTINGS_HIT_GPS_MODE_CLIENT, now_ms);
        bool svr_pressed   = is_recent_settings_hit(SETTINGS_HIT_GPS_MODE_SERVER, now_ms);
        bool sim_pressed   = is_recent_settings_hit(SETTINGS_HIT_GPS_MODE_SIM, now_ms);
        bool ss_pressed    = is_recent_settings_hit(SETTINGS_HIT_GPS_START_STOP, now_ms);

        /* Lazy QR generation: produce the QR code whenever the server is
           running but we don't have a valid QR yet (covers start from main
           panel GPS button, mode switch, etc.) */
        if (server_mode && svr_running && !g_qr_valid) {
            char svr_url[64];
            gps_get_server_url(svr_url, sizeof(svr_url));
            if (svr_url[0] && qr_encode(svr_url, strlen(svr_url),
                                         g_qr_modules, &g_qr_size)) {
                g_qr_valid = true;
            }
        }
        if (!svr_running) g_qr_valid = false;

        /* Card 1: Source mode toggle */
        skin_draw_card(12.0f, 86.0f, 296.0f, 56.0f, 0.2f);
        draw_ui_text(24.0f, 100.0f, 0.44f, 0.44f, white, 0, "GPS source");
        draw_ui_text(24.0f, 120.0f, 0.32f, 0.32f, soft, 0,
                     client_mode ? "NMEA over TCP" : (server_mode ? "Automatic" : "Simulated drive"));

        SkinButtonState cli_st = btn_state(client_mode, cli_pressed);
        SkinButtonState svr_st = btn_state(server_mode, svr_pressed);
        SkinButtonState sim_st = btn_state(sim_mode, sim_pressed);
        skin_draw_button(152.0f, 101.0f, 48.0f, 28.0f, cli_st, 0.3f);
        draw_ui_text(176.0f, 109.0f, 0.34f, 0.34f, skin_button_text(cli_st), C2D_AlignCenter, "Client");
        skin_draw_button(204.0f, 101.0f, 48.0f, 28.0f, svr_st, 0.3f);
        draw_ui_text(228.0f, 109.0f, 0.34f, 0.34f, skin_button_text(svr_st), C2D_AlignCenter, "Auto");
        skin_draw_button(256.0f, 101.0f, 44.0f, 28.0f, sim_st, 0.3f);
        draw_ui_text(278.0f, 109.0f, 0.34f, 0.34f, skin_button_text(sim_st), C2D_AlignCenter, "Sim");

        /* Card 2: status / start-stop. Green tint while the server runs. */
        skin_draw_card(12.0f, 150.0f, 296.0f, 70.0f, 0.2f);
        if (server_mode && svr_running)
            C2D_DrawRectSolid(12.0f, 150.0f, 0.22f, 296.0f, 70.0f, C2D_Color32f(0.10f, 0.45f, 0.28f, 0.30f));
        else if (ss_pressed && server_mode)
            C2D_DrawRectSolid(12.0f, 150.0f, 0.22f, 296.0f, 70.0f, C2D_Color32f(0.45f, 0.85f, 1.0f, 0.22f));

        if (client_mode) {
            draw_ui_text(24.0f, 164.0f, 0.44f, 0.44f, white, 0, "TCP NMEA client");
            snprintf(line, sizeof(line), "Host  %s  port %d", gps_get_nmea_host(), gps_get_nmea_port());
            draw_ui_text(24.0f, 184.0f, 0.32f, 0.32f, soft, 0, line);
            draw_ui_text(24.0f, 204.0f, 0.30f, 0.30f,
                         gps_is_connected() ? C2D_Color32f(0.55f, 0.96f, 0.72f, 1.0f) : dim,
                         0, gps_is_connected() ? "Connected"
                                               : (gps_is_started() ? "Searching..." : "Not started  \xe2\x80\x94 tap GPS button"));
        } else if (sim_mode) {
            draw_ui_text(24.0f, 164.0f, 0.44f, 0.44f, white, 0, "Simulated drive");
            draw_ui_text(24.0f, 184.0f, 0.32f, 0.32f, soft, 0, "Test data, not your real position");
        } else {
            if (svr_running) {
                draw_ui_text(24.0f, 162.0f, 0.42f, 0.42f, C2D_Color32f(0.55f, 0.96f, 0.72f, 1.0f), 0, "Server running  [tap to stop]");
                char svr_url[64];
                gps_get_server_url(svr_url, sizeof(svr_url));
                draw_ui_text(24.0f, 180.0f, 0.34f, 0.34f, cyan, 0, svr_url);
                snprintf(line, sizeof(line), "Fixes from phone: %u", gps_get_server_fix_count());
                draw_ui_text(24.0f, 200.0f, 0.32f, 0.32f, C2D_Color32f(0.80f, 0.88f, 0.92f, 1.0f), 0, line);
            } else {
                /* Show the actual IP address even before starting */
                u32 raw_ip = (u32)gethostid();
                unsigned char *ipb = (unsigned char *)&raw_ip;
                snprintf(line, sizeof(line), "HTTPS server  port 8443  (%u.%u.%u.%u)",
                         ipb[0], ipb[1], ipb[2], ipb[3]);
                draw_ui_text(24.0f, 164.0f, 0.42f, 0.42f, white, 0, line);
                draw_ui_text(24.0f, 184.0f, 0.32f, 0.32f, soft, 0, "Tap here or GPS button to start");
                snprintf(line, sizeof(line), "https://%u.%u.%u.%u:8443", ipb[0], ipb[1], ipb[2], ipb[3]);
                draw_ui_text(24.0f, 204.0f, 0.30f, 0.30f, cyan, 0, line);
            }
        }
    }

    draw_ui_text(160.0f, 222.0f, 0.32f, 0.32f, C2D_Color32f(0.66f, 0.76f, 0.86f, 1.0f), C2D_AlignCenter,
                 "Maps (c) OpenStreetMap contributors   Routes: OSRM   B: close");
}

/* The message bar: one line across the bottom of the top screen, for STATUS_MS after
 * set_status_message(). Drawn on every top-screen view. */
static void draw_status_top(void) {
    u64 now = osGetTime();
    bool active = g_status_message[0] && (now - g_status_message_ms) < STATUS_MS;
    g_status_bar_shown = active;
    if (!active) return;

    char text[72];
    snprintf(text, sizeof(text), "%.64s", g_status_message);
    utf8_clean(text);
    C2D_DrawRectSolid(0.0f, 216.0f, 0.85f, (float)SCREEN_WIDTH_TOP, 24.0f, C2D_Color32f(0.02f, 0.04f, 0.10f, 0.85f));
    C2D_DrawRectSolid(0.0f, 216.0f, 0.86f, (float)SCREEN_WIDTH_TOP, 1.0f, C2D_Color32f(0.30f, 0.85f, 1.0f, 0.90f));
    draw_ui_text(200.0f, 221.0f, 0.42f, 0.42f, C2D_Color32f(0.96f, 0.98f, 1.0f, 1.0f), C2D_AlignCenter, text);
}

/* ---- About ----------------------------------------------------------------------- */

/* The plain app style: solid navy on both screens, one teal rule under the header,
 * plain text at the app's body size. The statement (assets/ABOUT.txt) runs over as many
 * pages as it needs, each page the top screen and the bottom screen together; the
 * last page is the credits and the version. The header and the page number are on the
 * top screen; Prev, Back and Next are on the bottom. L/R, the D-pad and the touch
 * buttons flip the pages; B, or Back, returns to Settings. */
#define ABOUT_SCALE 0.36f
#define ABOUT_PAGES_MAX 4
#define ABOUT_LINES_MAX 24
#define ABOUT_LINE_MAX 72
#define ABOUT_PLAIN_MAX 2048
#define ABOUT_TOP_W 380.0f
#define ABOUT_BOT_W 300.0f
#define ABOUT_TOP_Y0 44.0f
#define ABOUT_TOP_END 230.0f
#define ABOUT_BOT_Y0 44.0f
#define ABOUT_BOT_END 196.0f
#define ABOUT_BTN_Y 204.0f

/* The credits, one per line. */
static const char* const k_about_credits[] = {
    "3DS Maps by Oldhimaster1 - MIT License",
    "Map data \xC2\xA9 OpenStreetMap contributors - ODbL",
    "MMDAgent Mei voice - CC BY 3.0",
    "libctru, citro2d, citro3d - zlib License",
    "curl - curl License",
    "mbedTLS - Apache-2.0 License",
    "stb - public domain or MIT",
};
#define ABOUT_CREDIT_COUNT ((int)(sizeof(k_about_credits) / sizeof(k_about_credits[0])))

static char g_about_plain[ABOUT_PLAIN_MAX];       /* assets/ABOUT.txt without the CRs */
static size_t g_about_plain_len = 0;
static char g_about_top_lines[ABOUT_PAGES_MAX][ABOUT_LINES_MAX][ABOUT_LINE_MAX];
static char g_about_bot_lines[ABOUT_PAGES_MAX][ABOUT_LINES_MAX][ABOUT_LINE_MAX];
static int g_about_top_n[ABOUT_PAGES_MAX];
static int g_about_bot_n[ABOUT_PAGES_MAX];
static int g_about_stmt_pages = 0;                /* statement pages; the credits follow them */
static char g_about_cred[ABOUT_LINES_MAX][ABOUT_LINE_MAX];
static int g_about_cred_n = 0;
static float g_about_lh = 0.0f;
static bool g_about_laid = false;
static C2D_TextBuf g_about_measure = NULL;

/* Width of the first n bytes of s at this scale. */
static float about_width(const char* s, size_t n, float scale) {
    char tmp[ABOUT_LINE_MAX];
    C2D_Text t;
    float w = 0.0f, h = 0.0f;
    if (n >= sizeof(tmp)) n = sizeof(tmp) - 1;
    memcpy(tmp, s, n);
    tmp[n] = '\0';
    if (!g_about_measure) g_about_measure = C2D_TextBufNew(128);
    if (!g_about_measure) return 0.0f;
    C2D_TextBufClear(g_about_measure);
    C2D_TextParse(&t, g_about_measure, tmp);
    C2D_TextGetDimensions(&t, scale, scale, &w, &h);
    return w;
}

/* One line of p: the words that fit in max_w, copied to out. Returns the bytes of p
 * used, the spaces after them included. A word too long for a line is cut. */
static size_t about_wrap(const char* p, size_t len, float max_w, float scale, char* out) {
    size_t start = 0;
    while (start < len && p[start] == ' ') start++;
    size_t fit = start;
    size_t i = start;
    while (i < len && p[i] != '\n') {
        size_t j = i;
        while (j < len && p[j] != ' ' && p[j] != '\n') j++;
        if (j - start >= ABOUT_LINE_MAX - 1 || about_width(p + start, j - start, scale) > max_w) break;
        fit = j;
        i = j;
        while (i < len && p[i] == ' ') i++;
    }
    if (fit == start) {
        size_t j = start;
        while (j < len && p[j] != ' ' && p[j] != '\n') j++;
        fit = start + (j - start < ABOUT_LINE_MAX - 1 ? j - start : ABOUT_LINE_MAX - 1);
    }
    size_t n = fit - start;
    memcpy(out, p + start, n);
    out[n] = '\0';
    size_t next = fit;
    while (next < len && p[next] == ' ') next++;
    return next;
}

/* Fills up to max_lines lines from p at pos, wrapped to max_w. A paragraph break ends
 * its line and leaves one blank line. Returns the new position. */
static size_t about_fill(const char* p, size_t len, size_t pos, int max_lines, float max_w,
                         float scale, char lines[][ABOUT_LINE_MAX], int* n) {
    *n = 0;
    while (pos < len && *n < max_lines) {
        while (pos < len && p[pos] == ' ') pos++;
        if (pos >= len) break;
        if (p[pos] == '\n') {
            while (pos < len && p[pos] == '\n') pos++;
            lines[*n][0] = '\0';
            (*n)++;
            continue;
        }
        pos += about_wrap(p + pos, len - pos, max_w, scale, lines[*n]);
        (*n)++;
        if (pos < len && p[pos] == '\n') pos++;
    }
    return pos;
}

/* Lays the statement out over as many pages as it needs, and the credits after them. */
static void about_layout(void) {
    const char* src = about_text_start;
    size_t total = (size_t)(about_text_end - about_text_start);
    g_about_plain_len = 0;
    for (size_t i = 0; i < total && g_about_plain_len < ABOUT_PLAIN_MAX - 1; i++) {
        if (src[i] != '\r') g_about_plain[g_about_plain_len++] = src[i];
    }
    g_about_plain[g_about_plain_len] = '\0';

    if (!g_about_measure) g_about_measure = C2D_TextBufNew(128);
    C2D_Text probe;
    float w = 0.0f, h = 0.0f;
    C2D_TextBufClear(g_about_measure);
    C2D_TextParse(&probe, g_about_measure, "Ag");
    C2D_TextGetDimensions(&probe, ABOUT_SCALE, ABOUT_SCALE, &w, &h);
    g_about_lh = h * 1.15f;

    int top_cap = (int)((ABOUT_TOP_END - ABOUT_TOP_Y0) / g_about_lh);
    int bot_cap = (int)((ABOUT_BOT_END - ABOUT_BOT_Y0) / g_about_lh);
    if (top_cap > ABOUT_LINES_MAX) top_cap = ABOUT_LINES_MAX;
    if (bot_cap > ABOUT_LINES_MAX) bot_cap = ABOUT_LINES_MAX;

    size_t pos = 0;
    g_about_stmt_pages = 0;
    while (pos < g_about_plain_len && g_about_stmt_pages < ABOUT_PAGES_MAX) {
        int k = g_about_stmt_pages;
        size_t before = pos;
        pos = about_fill(g_about_plain, g_about_plain_len, pos, top_cap, ABOUT_TOP_W, ABOUT_SCALE,
                         g_about_top_lines[k], &g_about_top_n[k]);
        pos = about_fill(g_about_plain, g_about_plain_len, pos, bot_cap, ABOUT_BOT_W, ABOUT_SCALE,
                         g_about_bot_lines[k], &g_about_bot_n[k]);
        g_about_stmt_pages++;
        if (pos == before) break;
    }

    /* Credits: each one wrapped to the bottom screen's width. */
    g_about_cred_n = 0;
    for (int c = 0; c < ABOUT_CREDIT_COUNT && g_about_cred_n < ABOUT_LINES_MAX; c++) {
        const char* t = k_about_credits[c];
        size_t tl = strlen(t);
        size_t cp = 0;
        while (cp < tl && g_about_cred_n < ABOUT_LINES_MAX) {
            cp += about_wrap(t + cp, tl - cp, ABOUT_BOT_W, ABOUT_SCALE, g_about_cred[g_about_cred_n]);
            g_about_cred_n++;
        }
    }
    g_about_laid = true;
}

static int about_total_pages(void) {
    return g_about_stmt_pages + 1;
}

/* Opens About on page 1. */
static void about_open(void) {
    g_about_page = 0;
    g_about_laid = false;
    about_layout();
    g_screen_mode = APP_SCREEN_ABOUT;
}

static void about_flip(int step) {
    if (!g_about_laid) about_layout();
    g_about_page += step;
    if (g_about_page < 0) g_about_page = 0;
    if (g_about_page > about_total_pages() - 1) g_about_page = about_total_pages() - 1;
}

/* Header on the top screen: the name, the page number, and one teal rule. */
static void render_about_top(void) {
    const u32 white = C2D_Color32f(0.96f, 0.98f, 1.0f, 1.0f);
    const u32 soft = C2D_Color32f(0.80f, 0.88f, 0.94f, 1.0f);
    const u32 teal = C2D_Color32f(0.30f, 0.85f, 1.0f, 1.0f);
    char pg[16];

    if (!g_about_laid) about_layout();
    draw_ui_text(10.0f, 6.0f, 0.52f, 0.52f, white, 0, "A B O U T");
    snprintf(pg, sizeof(pg), "%d/%d", g_about_page + 1, about_total_pages());
    draw_ui_text(390.0f, 14.0f, 0.36f, 0.36f, teal, C2D_AlignRight, pg);
    C2D_DrawRectSolid(0.0f, 34.0f, 0.2f, (float)SCREEN_WIDTH_TOP, 1.0f, teal);

    if (g_about_page < g_about_stmt_pages) {
        int k = g_about_page;
        for (int i = 0; i < g_about_top_n[k]; i++) {
            draw_ui_text(10.0f, ABOUT_TOP_Y0 + (float)i * g_about_lh, ABOUT_SCALE, ABOUT_SCALE,
                         soft, 0, g_about_top_lines[k][i]);
        }
    } else {
        draw_ui_text(200.0f, 84.0f, 0.80f, 0.80f, white, C2D_AlignCenter, "3DS Navi");
        char ver[32];
        snprintf(ver, sizeof(ver), "Version %s", APP_VERSION);
        draw_ui_text(200.0f, 124.0f, 0.40f, 0.40f, soft, C2D_AlignCenter, ver);
    }
}

/* Bottom screen: the page's text or the credits, and Prev, Back and Next. */
static void render_about_panel(void) {
    const u32 soft = C2D_Color32f(0.80f, 0.88f, 0.94f, 1.0f);

    if (!g_about_laid) about_layout();
    if (g_about_page < g_about_stmt_pages) {
        int k = g_about_page;
        for (int i = 0; i < g_about_bot_n[k]; i++) {
            draw_ui_text(10.0f, ABOUT_BOT_Y0 + (float)i * g_about_lh, ABOUT_SCALE, ABOUT_SCALE,
                         soft, 0, g_about_bot_lines[k][i]);
        }
    } else {
        for (int i = 0; i < g_about_cred_n; i++) {
            draw_ui_text(10.0f, ABOUT_BOT_Y0 + (float)i * g_about_lh, ABOUT_SCALE, ABOUT_SCALE,
                         soft, 0, g_about_cred[i]);
        }
    }

    skin_draw_button(6.0f, ABOUT_BTN_Y, 90.0f, 30.0f, SKIN_BTN_NORMAL, 0.2f);
    draw_ui_text(51.0f, ABOUT_BTN_Y + 9.0f, 0.42f, 0.42f, skin_button_text(SKIN_BTN_NORMAL), C2D_AlignCenter, "< Prev");
    skin_draw_button(112.0f, ABOUT_BTN_Y, 96.0f, 30.0f, SKIN_BTN_NORMAL, 0.2f);
    draw_ui_text(160.0f, ABOUT_BTN_Y + 9.0f, 0.42f, 0.42f, skin_button_text(SKIN_BTN_NORMAL), C2D_AlignCenter, "Back");
    skin_draw_button(224.0f, ABOUT_BTN_Y, 90.0f, 30.0f, SKIN_BTN_NORMAL, 0.2f);
    draw_ui_text(269.0f, ABOUT_BTN_Y + 9.0f, 0.42f, 0.42f, skin_button_text(SKIN_BTN_NORMAL), C2D_AlignCenter, "Next >");
}

/* L/R or the D-pad flip the pages. B, or Back, returns to Settings. The Prev and Next
 * buttons flip on a touch. */
static void update_about_input(u32 kDown, u32 kHeld, const touchPosition* touch) {
    (void)kHeld;
    if (!g_about_laid) about_layout();

    if (kDown & KEY_B) {
        g_screen_mode = APP_SCREEN_SETTINGS;
        return;
    }
    if ((kDown & KEY_TOUCH) && touch) {
        if (point_in_rect(touch->px, touch->py, 112, 204, 96, 30)) {
            g_screen_mode = APP_SCREEN_SETTINGS;
            return;
        }
        if (point_in_rect(touch->px, touch->py, 6, 204, 90, 30)) about_flip(-1);
        if (point_in_rect(touch->px, touch->py, 224, 204, 90, 30)) about_flip(1);
    }
    if (kDown & (KEY_L | KEY_DLEFT)) about_flip(-1);
    if (kDown & (KEY_R | KEY_DRIGHT)) about_flip(1);
}

/* Zoom strip: "+" in, "-" out, the level in the box under "+". */
static void draw_zoom_strip(float x, float y, float w, float h) {
    char num[8];
    skin_draw_zoom_strip(x, y, w, h, g_target_zoom, 1, 18);
    snprintf(num, sizeof(num), "%d", g_target_zoom);
    draw_ui_text(x + w * 0.5f, y + 24.0f, 0.30f, 0.30f, C2D_Color32f(0.96f, 0.98f, 1.0f, 1.0f),
                 C2D_AlignCenter, num);
}

/* Head unit with no route: a status header with the Mark tile, four big driving
 * tiles, the zoom strip, and a footer with the map state. Used with the plain
 * map too. With a route the Japanese panels take the bottom screen instead. */
/* A small toggle in the quick row: cyan when on, light for a moment after a touch. */
static void draw_quick_button(float x, bool on, bool pressed, const char* label) {
    SkinButtonState st = on ? SKIN_BTN_ACTIVE : (pressed ? SKIN_BTN_PRESSED : SKIN_BTN_NORMAL);
    skin_draw_button(x, (float)QUICK_Y, (float)QUICK_W, (float)QUICK_H, st, 0.2f);
    draw_ui_text(x + (float)QUICK_W * 0.5f, (float)QUICK_Y + 11.0f, 0.38f, 0.38f,
                 skin_button_text(st), C2D_AlignCenter, label);
}

static void render_bottom_panel(void) {
    const u32 white = C2D_Color32f(0.95f, 0.97f, 1.0f, 1.0f);
    char line[128];
    u64 now_ms = osGetTime();

    skin_bg_select(SKIN_BG_START);
    if (!skin_bg_draw_bottom()) skin_draw_backdrop((float)SCREEN_WIDTH_BOTTOM, (float)SCREEN_HEIGHT_BOTTOM);

    /* Header: what's happening, in plain words. */
    skin_draw_header((float)SCREEN_WIDTH_BOTTOM, 40.0f, 0.1f);
    GpsStatus gps_st;
    gps_get_status(&gps_st);
    if (gps_st.code != GPS_STATUS_OFF) {
        snprintf(line, sizeof(line), "%.34s", gps_st.text);
    } else {
        snprintf(line, sizeof(line), "No GPS yet");
    }
    draw_ui_text(10.0f, 12.0f, 0.50f, 0.50f, white, 0, line);

    if (gps_has_fix()) {
        bool just_saved = now_ms - g_marked_ms < 1500;
        skin_draw_button(MARK_BUTTON_X, MARK_BUTTON_Y, 60.0f, 36.0f,
                         just_saved ? SKIN_BTN_PRESSED : SKIN_BTN_NORMAL, 0.2f);
        skin_icon_warning(MARK_BUTTON_X + 18.0f, MARK_BUTTON_Y + 18.0f, 20.0f, 0.25f);
        draw_ui_text(MARK_BUTTON_X + 40.0f, MARK_BUTTON_Y + 10.0f, 0.36f, 0.36f,
                     skin_button_text(just_saved ? SKIN_BTN_PRESSED : SKIN_BTN_NORMAL), C2D_AlignCenter, "Mark");
    }

    /* The four driving tiles. */
    for (int i = 0; i < PANEL_BUTTON_COUNT; i++) {
        const PanelButton* b = &g_panel_buttons[i];
        const char* label = "";
        SkinIcon icon = SKIN_ICON_NONE;
        bool active = false;

        switch (b->action) {
            case TOUCH_ACTION_NAVIGATE: label = "Navigate"; icon = SKIN_ICON_ROUTE; break;
            case TOUCH_ACTION_SPEEDO:   label = "Speedo";   icon = SKIN_ICON_GAUGE; break;
            case TOUCH_ACTION_PHONE:
                label = gps_has_fix() ? "Follow me" : "Connect";
                icon = gps_has_fix() ? SKIN_ICON_TARGET : SKIN_ICON_PHONE;
                active = map_state.gps_tracking;
                break;
            case TOUCH_ACTION_MORE:     label = "More";     icon = SKIN_ICON_LIST; break;
            default: break;
        }

        bool pressed = (g_last_touch_action == b->action) && ((now_ms - g_last_touch_action_ms) < 180);
        SkinButtonState st = pressed ? SKIN_BTN_PRESSED : (active ? SKIN_BTN_ACTIVE : SKIN_BTN_NORMAL);
        skin_draw_tile((float)b->x, (float)b->y, (float)b->w, (float)b->h, st, 0.2f, icon);
        float cy = (float)b->y + (float)b->h * 0.5f;
        draw_ui_text((float)b->x + 50.0f, cy - 10.0f, 0.62f, 0.62f, skin_button_text(st), 0, label);
    }

    draw_zoom_strip((float)HEAD_ZOOM_X, (float)HEAD_ZOOM_Y, (float)HEAD_ZOOM_W, (float)HEAD_ZOOM_H);

    /* Quick row: heading up, night mode and road alerts. Each one is on (cyan) when
     * it is not the plain setting; a touch lights it for a moment. */
    {
        bool heading_pressed = g_last_touch_action == TOUCH_ACTION_HEADING && (now_ms - g_last_touch_action_ms) < 180;
        bool night_pressed = g_last_touch_action == TOUCH_ACTION_NIGHT && (now_ms - g_last_touch_action_ms) < 180;
        bool alerts_pressed = g_last_touch_action == TOUCH_ACTION_ALERTS && (now_ms - g_last_touch_action_ms) < 180;
        draw_quick_button((float)QUICK_HEADING_X, g_heading_up, heading_pressed,
                          g_heading_up ? "Heading up" : "North up");
        draw_quick_button((float)QUICK_NIGHT_X, g_night_mode, night_pressed,
                          g_night_mode ? "Night: on" : "Night: off");
        draw_quick_button((float)QUICK_ALERTS_X, g_alerts_on, alerts_pressed,
                          g_alerts_on ? "Alerts: on" : "Alerts: off");
    }
}

static void open_menu(void) {
    g_settings_tab = SETTINGS_TAB_DISPLAY;
    g_screen_mode = APP_SCREEN_SETTINGS;
    g_last_settings_hit = SETTINGS_HIT_NONE;
    g_last_settings_hit_ms = 0;
    set_status_message("Settings open");
}

static void open_favorites(void) {
    int selected = 0;
    begin_bottom_console_ui();
    while (aptMainLoop() && !g_should_exit) {
        consoleClear();
        printf("=== Favorites ===\n");
        printf("A = go  Y = add center\n");
        printf("X = delete  B or R = back\n");
        printf("START = exit\n\n");

        if (g_favorite_count <= 0) {
            printf("No favorites saved yet.\n");
            printf("Press Y to add the current center.\n");
        } else {
            for (int i = 0; i < g_favorite_count; i++) {
                printf("%c %d) %s\n", (i == selected) ? '>' : ' ', i + 1, g_favorites[i].name);
            }
        }

        hidScanInput();
        u32 kDown = hidKeysDown();
        if (kDown & KEY_START) {
            g_should_exit = true;
            end_bottom_console_ui(NULL);
            return;
        }
        if (kDown & (KEY_B | KEY_R)) {
            end_bottom_console_ui("Closed favorites");
            return;
        }
        if (kDown & KEY_DUP) {
            if (selected > 0) selected--;
        }
        if (kDown & KEY_DDOWN) {
            if (selected < g_favorite_count - 1) selected++;
        }
        if ((kDown & KEY_A) && g_favorite_count > 0) {
            jump_to_location(g_favorites[selected].lat, g_favorites[selected].lon);
            end_bottom_console_ui("Jumped to favorite");
            return;
        }
        if (kDown & KEY_Y) {
            char name[96] = {0};
            SwkbdState swkbd;
            swkbdInit(&swkbd, SWKBD_TYPE_NORMAL, 2, sizeof(name) - 1);
            swkbdSetHintText(&swkbd, "Favorite name");
            SwkbdButton btn = swkbdInputText(&swkbd, name, sizeof(name));
            if (btn == SWKBD_BUTTON_RIGHT) {
                if (name[0] == '\0') {
                    snprintf(name, sizeof(name), "%.4f, %.4f", map_state.lat, map_state.lon);
                }
                add_favorite(name, map_state.lat, map_state.lon);
                set_last_place_name(name);
            }
        }
        if ((kDown & KEY_X) && g_favorite_count > 0) {
            for (int i = selected; i + 1 < g_favorite_count; i++) {
                g_favorites[i] = g_favorites[i + 1];
            }
            if (g_favorite_count > 0) g_favorite_count--;
            if (selected >= g_favorite_count && selected > 0) selected--;
            favorites_save();
        }

        svcSleepThread(60000000LL);
    }
    end_bottom_console_ui(NULL);
}

// Asks Nominatim, preferring places around the map or the current position so a
// short name finds the local one. Returns how many results were found.
static int geocode_search(const char* query, double lat, double lon, GeocodeResult* results, int max_results) {
    // FIX: is_connected() caches Wi-Fi state without a lock, so it is not called here.
    // It runs on the main thread in the callers.
    if (!query || !query[0]) return 0;

    char encoded[256];
    if (!url_encode_component(query, encoded, sizeof(encoded))) return 0;

    char url[512];
#ifdef EMU_SEARCH_OFFLINE  // EMU-only switch: an unreachable host, so the request times out
    snprintf(url, sizeof(url), "http://10.255.255.1/search?q=%s", encoded);
#else
    if (network_get_proxy_enabled()) {
        snprintf(url, sizeof(url), PROXY_BASE_URL "/geocode?q=%s", encoded);
    } else {
        snprintf(url, sizeof(url),
                 "https://nominatim.openstreetmap.org/search?format=jsonv2&limit=%d&q=%s"
                 "&viewbox=%.4f,%.4f,%.4f,%.4f",
                 max_results, encoded,
                 lon - SEARCH_BIAS_DEGREES, lat + SEARCH_BIAS_DEGREES,
                 lon + SEARCH_BIAS_DEGREES, lat - SEARCH_BIAS_DEGREES);
    }
#endif

    u8* buf = NULL;
    u32 size = 0;
    if (!download_url(url, &buf, &size) || !buf || size == 0) {
        if (buf) free(buf);
        return -1;
    }

    u8* tmp = (u8*)realloc(buf, size + 1);
    if (!tmp) {  // FIX: the old code wrote buf[size] into a buffer of exactly size bytes
        free(buf);
        return -1;
    }
    buf = tmp;
    buf[size] = 0;

    memset(results, 0, sizeof(GeocodeResult) * (size_t)max_results);
    int count = parse_geocode_results_json((const char*)buf, size, results, max_results);
    free(buf);
    return count;
}

// FIX: the HTTPS request runs on a worker thread. While it runs, the main thread
// keeps calling aptMainLoop, so HOME and sleep still respond. Before, the request
// blocked the main thread for up to 15 s, and the UI looked hung.
typedef struct {
    char query[128];
    double lat;
    double lon;
    int count;
    volatile bool done;
    GeocodeResult results[PICK_MAX];
} GeocodeJob;

static GeocodeJob g_geocode_job;
static bool g_geocode_detached = false;  // FIX: set when the UI left before the worker finished

static void geocode_thread(void* arg) {
    GeocodeJob* job = (GeocodeJob*)arg;
    job->count = geocode_search(job->query, job->lat, job->lon, job->results, PICK_MAX);
    job->done = true;
}

static int geocode_search_ui(const char* query) {
    GeocodeJob* job = &g_geocode_job;
    if (g_geocode_detached) return -1;  // FIX: an earlier worker still owns the job
    memset(job, 0, sizeof(*job));
    snprintf(job->query, sizeof(job->query), "%s", query);
    job->lat = map_state.lat;
    job->lon = map_state.lon;
    if (gps_has_fix()) (void)gps_get_position(&job->lat, &job->lon);

    Thread t = threadCreate(geocode_thread, job, 128 * 1024, 0x38, -2, false);
    if (!t) return -1;

    begin_bottom_console_ui();
    printf("Searching...\n%.40s\n", query);
    while (!job->done && aptMainLoop() && !g_should_exit) {
        svcSleepThread(50000000LL);
    }
    // FIX: leaving early (HOME or exit) must not join. Nothing services APT during a
    // join, and the request can take 15 s, which froze HOME. The thread is detached
    // and frees itself. The job is static, so its late writes are harmless.
    if (!job->done) {
        threadDetach(t);
        g_geocode_detached = true;
        end_bottom_console_ui(NULL);
        return -1;
    }
    threadJoin(t, U64_MAX);
    threadFree(t);
    end_bottom_console_ui(NULL);

    if (job->count > 0) {
        memcpy(g_pick_results, job->results, sizeof(GeocodeResult) * (size_t)job->count);
    }
    return job->count;
}

static void start_route_to(const GeocodeResult* dest) {
    double from_lat = map_state.lat;
    double from_lon = map_state.lon;
    if (gps_has_fix()) (void)gps_get_position(&from_lat, &from_lon);
    // FIX: with no fix and no map position, a route would start at 0,0 (in the Gulf of Guinea).
    if (!gps_has_fix() && from_lat == 0.0 && from_lon == 0.0) {
        set_status_message("Waiting for GPS");
        return;
    }

    if (nav_request_route(from_lat, from_lon, dest->lat, dest->lon, dest->name)) {
        g_route_waiting = true;
        speak_route_search();
        add_recent(dest->name, dest->lat, dest->lon);
        set_status_message("Finding route...");
    } else {
        set_status_message("Route request failed");
    }
}

// One result needs no question. Several go to the touch list.
static void show_results(int count, bool for_route) {
    if (count < 0) {
        set_status_message("Search failed, check WiFi");
    } else if (count == 0) {
        set_status_message("Nothing found");
    } else if (count == 1) {
        if (for_route) {
            start_route_to(&g_pick_results[0]);
        } else {
            jump_to_location(g_pick_results[0].lat, g_pick_results[0].lon);
            add_recent(g_pick_results[0].name, g_pick_results[0].lat, g_pick_results[0].lon);
        }
    } else {
        g_pick_count = count;
        g_pick_for_route = for_route;
        g_pick_source = PICK_SEARCH;
        g_pick_scroll = 0;
        g_screen_mode = APP_SCREEN_PICK;
    }
}

/* Rows of the destination list: 0 types an address, then the favorites, the recents,
 * and last "Manage favorites" (the favorites console: add and delete). */
static int saved_row_count(void) {
    return 1 + g_favorite_count + g_recent_count + 1;
}

static int pick_row_count(void) {
    return g_pick_source == PICK_SAVED ? saved_row_count() : g_pick_count;
}

static void saved_row_label(int row, char* out, size_t n) {
    if (row == 0) {
        snprintf(out, n, "Type an address");
    } else if (row - 1 < g_favorite_count) {
        snprintf(out, n, "* %.60s", g_favorites[row - 1].name);
    } else if (row - 1 - g_favorite_count < g_recent_count) {
        snprintf(out, n, "%.60s", g_recents[row - 1 - g_favorite_count].name);
    } else {
        snprintf(out, n, "Manage favorites");
    }
    utf8_clean(out);  // FIX: %.60s can cut a multi-byte character
}

static void pick_choose(int row) {
    g_screen_mode = APP_SCREEN_MAIN;

    if (g_pick_source == PICK_SEARCH) {
        const GeocodeResult* choice = &g_pick_results[row];
        if (g_pick_for_route) {
            start_route_to(choice);
        } else {
            jump_to_location(choice->lat, choice->lon);
            add_recent(choice->name, choice->lat, choice->lon);
        }
        return;
    }

    if (row == 0) {
        route_keyboard();
        return;
    }
    int i = row - 1;
    GeocodeResult dest;
    memset(&dest, 0, sizeof(dest));
    if (i < g_favorite_count) {
        dest.lat = g_favorites[i].lat;
        dest.lon = g_favorites[i].lon;
        snprintf(dest.name, sizeof(dest.name), "%s", g_favorites[i].name);
    } else if (i - g_favorite_count < g_recent_count) {
        i -= g_favorite_count;
        dest.lat = g_recents[i].lat;
        dest.lon = g_recents[i].lon;
        snprintf(dest.name, sizeof(dest.name), "%s", g_recents[i].name);
    } else {
        open_favorites();
        return;
    }
    start_route_to(&dest);
}

static void update_pick_input(u32 kDown, const touchPosition* touch) {
    int rows = pick_row_count();
    int max_scroll = rows - PICK_VISIBLE;
    if (max_scroll < 0) max_scroll = 0;

    if (kDown & KEY_B) {
        g_screen_mode = APP_SCREEN_MAIN;
        return;
    }
    if ((kDown & KEY_DUP) && g_pick_scroll > 0) g_pick_scroll--;
    if ((kDown & KEY_DDOWN) && g_pick_scroll < max_scroll) g_pick_scroll++;
    if (!(kDown & KEY_TOUCH) || touch->py < PICK_ROW_TOP) return;

    int row = g_pick_scroll + (touch->py - PICK_ROW_TOP) / PICK_ROW_HEIGHT;
    if (row < 0 || row >= rows) return;
    pick_choose(row);
}

static void render_pick_panel(void) {
    char line[80];
    int rows = pick_row_count();

    C2D_DrawRectSolid(0.0f, 0.0f, 0.0f, (float)SCREEN_WIDTH_BOTTOM, (float)SCREEN_HEIGHT_BOTTOM,
                      C2D_Color32f(0.07f, 0.09f, 0.13f, 1.0f));
    draw_ui_text(12.0f, 8.0f, 0.60f, 0.60f, C2D_Color32f(0.95f, 0.97f, 1.0f, 1.0f), 0,
                 g_pick_for_route ? "Where to? Tap one" : "Tap a result");

    for (int i = 0; i < PICK_VISIBLE && g_pick_scroll + i < rows; i++) {
        int row = g_pick_scroll + i;
        float y = (float)(PICK_ROW_TOP + i * PICK_ROW_HEIGHT);
        C2D_DrawRectSolid(8.0f, y + 2.0f, 0.2f, 304.0f, (float)PICK_ROW_HEIGHT - 4.0f,
                          C2D_Color32f(0.17f, 0.22f, 0.29f, 1.0f));
        if (g_pick_source == PICK_SEARCH) {
            snprintf(line, sizeof(line), "%.46s", g_pick_results[row].name);
            utf8_clean(line);  // FIX: %.46s can cut a multi-byte character
        } else {
            saved_row_label(row, line, sizeof(line));
        }
        draw_ui_text(16.0f, y + 12.0f, 0.42f, 0.42f, C2D_Color32f(0.95f, 0.97f, 1.0f, 1.0f), 0, line);
    }
}

/* Navigate: the list of destinations. Its first row types an address. */
static void open_destination_list(void) {
    g_pick_source = PICK_SAVED;
    g_pick_for_route = true;
    g_pick_scroll = 0;
    g_screen_mode = APP_SCREEN_PICK;
}

static void open_route_to_address(void) {
    // Pressed again it ends the route.
    if (nav_is_active()) {
        nav_stop();
        set_status_message("Route ended");
        return;
    }

    if (!is_connected()) {
        set_status_message("No WiFi for routing");
        return;
    }

    open_destination_list();
}

static void route_keyboard(void) {
    char query[128] = {0};
    SwkbdState swkbd;
    swkbdInit(&swkbd, SWKBD_TYPE_NORMAL, 2, sizeof(query) - 1);
    swkbdSetHintText(&swkbd, "Where to?");
    swkbdSetFeatures(&swkbd, SWKBD_PREDICTIVE_INPUT);
    if (swkbdInputText(&swkbd, query, sizeof(query)) != SWKBD_BUTTON_RIGHT || query[0] == '\0') {
        return;
    }

    route_search_query(query);
}

// The part after the keyboard. The emulator script calls it directly, so the
// test does not depend on the system keyboard.
static void route_search_query(const char* query) {
    if (query[0] == '\0') {  // FIX: an empty query is not sent
        set_status_message("Type a place name");
        return;
    }
    if (!is_connected()) {
        set_status_message("No WiFi for routing");
        return;
    }
    show_results(geocode_search_ui(query), true);  // FIX: off the main thread
}

// Points are stored as world pixels, so this is integer arithmetic even for a
// long route. Calling lat_lon_to_pixel here would mean two tan/asinh per point,
// per frame. At low zoom most points share a pixel and are skipped outright.
static void render_route_overlay(double center_lat, double center_lon, int zoom, int screen_width, int screen_height) {
    if (!nav_is_active()) return;

    const Route* route = nav_route();
    const NavState* nav = nav_state();
    const int shift = ROUTE_PIXEL_ZOOM - zoom;
    const u32 ahead = C2D_Color32f(0.13f, 0.47f, 0.95f, 0.85f);
    const u32 behind = C2D_Color32f(0.55f, 0.57f, 0.60f, 0.70f);

    int center_px, center_py;
    lat_lon_to_pixel(center_lat, center_lon, zoom, &center_px, &center_py);

    // Half the rotated view size, which also covers the unrotated screen.
    const int margin = ROTATED_VIEW_SIZE / 2;
    const int half_w = screen_width / 2;
    const int half_h = screen_height / 2;

    int x0 = (route->pixel_x[0] >> shift) - center_px;
    int y0 = (route->pixel_y[0] >> shift) - center_py;

    for (int i = 1; i < route->point_count; i++) {
        int x1 = (route->pixel_x[i] >> shift) - center_px;
        int y1 = (route->pixel_y[i] >> shift) - center_py;
        if (x1 == x0 && y1 == y0) continue;

        bool off_screen = (x0 < -margin && x1 < -margin) || (x0 > margin && x1 > margin) ||
                          (y0 < -margin && y1 < -margin) || (y0 > margin && y1 > margin);
        if (!off_screen) {
            u32 color = (i <= nav->segment) ? behind : ahead;
            C2D_DrawLine((float)(x0 + half_w), (float)(y0 + half_h), color,
                         (float)(x1 + half_w), (float)(y1 + half_h), color, 4.0f, 0.6f);
        }
        x0 = x1;
        y0 = y1;
    }
}

static void open_cache_stats(void) {
    begin_bottom_console_ui();
    while (aptMainLoop() && !g_should_exit) {
        consoleClear();
        printf("=== Cache stats ===\n\n");
        printf("RAM tiles: %lu/%lu\n",
               (unsigned long)map_tiles_get_cache_used(),
               (unsigned long)map_tiles_get_cache_capacity());
        printf("SD cache: %s\n", network_get_disk_cache_enabled() ? "ON" : "OFF");
     printf("Prefetch: ring=%d throttle=%d\n", g_prefetch_ring, g_prefetch_every_n_frames);
        printf("Night mode: %s\n", g_night_mode ? "ON" : "OFF");
        printf("Last tile: %lu ms%s\n",
               (unsigned long)network_get_last_tile_download_ms(),
               network_get_last_tile_was_cache_hit() ? " (SD)" : "");
        printf("Last tile size: %lu KB\n", (unsigned long)((network_get_last_tile_size_bytes() + 1023) / 1024));
        printf("FPS: %lu\n", (unsigned long)g_fps);

        printf("\nX: Clear SD tile cache\n");
        printf("B or R: Back\n");
        printf("START: Exit\n");

        hidScanInput();
        u32 kDown = hidKeysDown();
        if (kDown & KEY_START) {
            g_should_exit = true;
            end_bottom_console_ui(NULL);
            return;
        }
        if (kDown & KEY_X) {
            consoleClear();
            printf("Clearing SD tile cache...\n");
            bool ok = network_clear_disk_tile_cache();
            printf("%s\n", ok ? "Done." : "Failed.");
            svcSleepThread(700000000LL);
            continue;
        }
        if (kDown & (KEY_B | KEY_R)) {
            end_bottom_console_ui("Closed cache stats");
            return;
        }
        svcSleepThread(60000000LL); // ~60ms
    }
    end_bottom_console_ui(NULL);
}

/* -------- Offline region download ---------------------------------------- */

static int count_region_tiles(int min_zoom, int max_zoom,
                              double lat_min, double lon_min,
                              double lat_max, double lon_max) {
    int total = 0;
    for (int z = min_zoom; z <= max_zoom; z++) {
        int tx_min, ty_min, tx_max, ty_max;
        lat_lon_to_tile(lat_max, lon_min, z, &tx_min, &ty_min);
        lat_lon_to_tile(lat_min, lon_max, z, &tx_max, &ty_max);
        int n = 1 << z;
        if (tx_min < 0) tx_min = 0;
        if (ty_min < 0) ty_min = 0;
        if (tx_max >= n) tx_max = n - 1;
        if (ty_max >= n) ty_max = n - 1;
        total += (tx_max - tx_min + 1) * (ty_max - ty_min + 1);
    }
    return total;
}

static void open_offline_download(void) {
    if (!network_prefetch_allowed()) {
        set_status_message("OSM tiles can't be bulk downloaded");
        return;
    }

    double lat = map_state.lat;
    double lon = map_state.lon;
    int zoom = map_state.zoom;

    /* Calculate viewport bounds in lat/lon with 2-tile padding */
    int cpx, cpy;
    lat_lon_to_pixel(lat, lon, zoom, &cpx, &cpy);

    int pad_px = 256 * 2;  /* 2 tiles of padding */
    int tl_px = cpx - SCREEN_WIDTH_TOP / 2 - pad_px;
    int tl_py = cpy - SCREEN_HEIGHT_TOP / 2 - pad_px;
    int br_px = cpx + SCREEN_WIDTH_TOP / 2 + pad_px;
    int br_py = cpy + SCREEN_HEIGHT_TOP / 2 + pad_px;

    double total_pixels = (double)(1 << zoom) * 256.0;

    /* pixel → lon */
    double lon_min = (double)tl_px / total_pixels * 360.0 - 180.0;
    double lon_max = (double)br_px / total_pixels * 360.0 - 180.0;

    /* pixel → lat (inverse Mercator) */
    double lat_max = atan(sinh(M_PI * (1.0 - 2.0 * (double)tl_py / total_pixels))) * 180.0 / M_PI;
    double lat_min = atan(sinh(M_PI * (1.0 - 2.0 * (double)br_py / total_pixels))) * 180.0 / M_PI;

    if (lat_min < -85.05) lat_min = -85.05;
    if (lat_max >  85.05) lat_max =  85.05;
    if (lon_min < -180.0) lon_min = -180.0;
    if (lon_max >  180.0) lon_max =  180.0;

    /* Default zoom range */
    int min_zoom = zoom - 2;
    int max_zoom = zoom + 2;
    if (min_zoom < 1)  min_zoom = 1;
    if (max_zoom > 16) max_zoom = 16;

    log_write("[OFFLINE] Region download: center %.4f,%.4f z%d  bounds lat[%.4f,%.4f] lon[%.4f,%.4f]\n",
              lat, lon, zoom, lat_min, lat_max, lon_min, lon_max);

    /* ---- Confirmation screen ---- */
    begin_bottom_console_ui();
    bool confirmed = false;

    while (aptMainLoop() && !g_should_exit) {
        int total_tiles = count_region_tiles(min_zoom, max_zoom,
                                             lat_min, lon_min, lat_max, lon_max);
        consoleClear();
        printf("\x1b[0;0H");
        printf("=== Download Region for Offline ===\n\n");
        printf("Center: %.4f, %.4f  Zoom: %d\n", lat, lon, zoom);
        printf("Area: viewport + 2 tiles padding\n\n");
        printf("Zoom range: %d  to  %d\n", min_zoom, max_zoom);
        printf("Total tiles: %d\n\n", total_tiles);
        if (total_tiles > 2000)
            printf("WARNING: large download!\n\n");
        printf("L/R = adjust min zoom\n");
        printf("UP/DOWN = adjust max zoom\n");
        printf("A = start download   B = cancel\n");

        hidScanInput();
        u32 kDown = hidKeysDown();

        if (kDown & KEY_B) break;
        if (kDown & KEY_START) { g_should_exit = true; break; }
        if (kDown & KEY_A)    { confirmed = true; break; }
        if (kDown & KEY_DLEFT)  { if (min_zoom > 1) min_zoom--; }
        if (kDown & KEY_DRIGHT) { if (min_zoom < max_zoom) min_zoom++; }
        if (kDown & KEY_DUP)    { if (max_zoom < 16) max_zoom++; }
        if (kDown & KEY_DDOWN)  { if (max_zoom > min_zoom) max_zoom--; }

        svcSleepThread(60000000LL);
    }

    if (!confirmed) {
        end_bottom_console_ui("Download cancelled");
        return;
    }

    /* ---- Download loop ---- */
    void *curl = network_alloc_tile_curl();
    if (!curl) {
        end_bottom_console_ui("Failed to init downloader");
        return;
    }

    int total_tiles = count_region_tiles(min_zoom, max_zoom,
                                         lat_min, lon_min, lat_max, lon_max);
    int done = 0, downloaded = 0, skipped = 0, failed = 0;
    bool cancelled = false;
    u64 start_ms = osGetTime();

    /* Saving to SD is the whole point here, whatever the normal setting is. */
    bool cache_was_enabled = network_get_disk_cache_enabled();
    network_set_disk_cache_enabled(true);

    log_write("[OFFLINE] Starting download: %d tiles, zoom %d-%d\n",
              total_tiles, min_zoom, max_zoom);

    for (int z = min_zoom; z <= max_zoom && !cancelled; z++) {
        int tx_min, ty_min, tx_max, ty_max;
        lat_lon_to_tile(lat_max, lon_min, z, &tx_min, &ty_min);
        lat_lon_to_tile(lat_min, lon_max, z, &tx_max, &ty_max);
        int n = 1 << z;
        if (tx_min < 0) tx_min = 0;
        if (ty_min < 0) ty_min = 0;
        if (tx_max >= n) tx_max = n - 1;
        if (ty_max >= n) ty_max = n - 1;

        for (int tx = tx_min; tx <= tx_max && !cancelled; tx++) {
            for (int ty = ty_min; ty <= ty_max && !cancelled; ty++) {
                /* Progress display */
                consoleClear();
                printf("\x1b[0;0H");
                printf("=== Downloading Offline Tiles ===\n\n");
                printf("Progress: %d / %d\n", done, total_tiles);
                printf("Zoom %d: tile (%d, %d)\n\n", z, tx, ty);
                printf("New: %d  Cached: %d  Failed: %d\n\n", downloaded, skipped, failed);

                u64 elapsed = osGetTime() - start_ms;
                if (done > 0 && elapsed > 0) {
                    u64 eta_s = ((elapsed / done) * (total_tiles - done)) / 1000ULL;
                    printf("Elapsed: %llus   ETA: ~%llus\n", elapsed / 1000ULL, eta_s);
                }

                /* Text progress bar */
                int bar_w = 36;
                int filled = total_tiles > 0 ? (done * bar_w / total_tiles) : 0;
                printf("[");
                for (int i = 0; i < bar_w; i++)
                    printf(i < filled ? "#" : "-");
                printf("]\n\n");
                printf("Press B to cancel\n");

                /* Check for cancel */
                hidScanInput();
                u32 kDown = hidKeysDown();
                if (kDown & KEY_B) { cancelled = true; break; }
                if (kDown & KEY_START) { g_should_exit = true; cancelled = true; break; }

                /* Download this tile (saves to disk cache automatically) */
                u8 *buf = NULL;
                u32 size = 0;
                bool ok = download_tile_with_curl(network_get_tile_source(), tx, ty, z, curl, &buf, &size);
                if (ok) {
                    if (network_get_last_tile_was_cache_hit())
                        skipped++;
                    else
                        downloaded++;
                    free(buf);
                } else {
                    failed++;
                }
                done++;
            }
        }
    }

    network_free_tile_curl(curl);
    network_set_disk_cache_enabled(cache_was_enabled);

    log_write("[OFFLINE] Done: %d downloaded, %d cached, %d failed, cancelled=%d\n",
              downloaded, skipped, failed, cancelled);

    /* ---- Summary screen ---- */
    consoleClear();
    printf("\x1b[0;0H");
    if (cancelled)
        printf("=== Download Cancelled ===\n\n");
    else
        printf("=== Download Complete ===\n\n");
    printf("New tiles downloaded: %d\n", downloaded);
    printf("Already cached: %d\n", skipped);
    printf("Failed: %d\n\n", failed);
    u64 total_sec = (osGetTime() - start_ms) / 1000ULL;
    printf("Time: %llus\n\n", total_sec);
    printf("Press A or B to continue\n");

    while (aptMainLoop() && !g_should_exit) {
        hidScanInput();
        u32 kDown = hidKeysDown();
        if (kDown & (KEY_A | KEY_B)) break;
        if (kDown & KEY_START) { g_should_exit = true; break; }
        svcSleepThread(60000000LL);
    }

    char msg[96];
    snprintf(msg, sizeof(msg), "Offline: %d new, %d cached", downloaded, skipped);
    end_bottom_console_ui(msg);
}

/* ------------------------------------------------------------------------- */

static bool url_encode_component(const char* input, char* output, size_t output_size) {
    if (!input || !output || output_size == 0) return false;

    size_t out = 0;
    for (size_t i = 0; input[i] != '\0'; i++) {
        unsigned char c = (unsigned char)input[i];
        bool unreserved = (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '-' || c == '_' || c == '.' || c == '~';

        if (unreserved) {
            if (out + 1 >= output_size) return false;
            output[out++] = (char)c;
        } else if (c == ' ') {
            if (out + 3 >= output_size) return false;
            output[out++] = '%';
            output[out++] = '2';
            output[out++] = '0';
        } else {
            static const char* hex = "0123456789ABCDEF";
            if (out + 3 >= output_size) return false;
            output[out++] = '%';
            output[out++] = hex[(c >> 4) & 0xF];
            output[out++] = hex[c & 0xF];
        }
    }

    if (out >= output_size) return false;
    output[out] = '\0';
    return true;
}

static const char* skip_ws(const char* p, const char* end) {
    while (p < end && (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n')) p++;
    return p;
}

static bool extract_json_string_field(const char* start, const char* end, const char* key, char* out, size_t out_size) {
    const char* field;
    const char* p;
    size_t len = 0;

    if (!start || !end || !key || !out || out_size == 0) return false;

    field = strstr(start, key);
    if (!field || field >= end) return false;
    p = strchr(field, ':');
    if (!p || p >= end) return false;
    p++;
    p = skip_ws(p, end);
    if (p >= end || *p != '"') return false;
    p++;

    while (p < end && *p != '"') {
        if (*p == '\\' && (p + 1) < end) {
            p++;
        }
        if (len + 1 < out_size) {
            out[len++] = *p;
        }
        p++;
    }

    out[len] = 0;
    return len > 0;
}

static int parse_geocode_results_json(const char* json, u32 json_size, GeocodeResult* out_results, int max_results) {
    if (!json || json_size == 0 || !out_results || max_results <= 0) return 0;

    const char* end = json + json_size;
    const char* p = json;

    const char* results_key = strstr(p, "\"results\"");
    if (results_key) {
        p = results_key;
    }

    // Move to start of array
    const char* array_start = strchr(p, '[');
    if (!array_start) return 0;
    p = array_start + 1;

    int count = 0;
    while (p < end && count < max_results) {
        const char* lat_key = strstr(p, "\"lat\"");
        if (!lat_key) break;

        const char* lon_key = strstr(lat_key, "\"lon\"");
        if (!lon_key) break;

        const char* name_key = strstr(lon_key, "\"name\"");
        if (!name_key) name_key = strstr(lon_key, "\"display_name\"");
        if (!name_key) break;

        // Parse lat
        const char* q = strchr(lat_key, ':');
        if (!q) break;
        q++;
        q = skip_ws(q, end);
        if (q >= end) break;
        if (*q == '"') q++;
        char* lat_end = NULL;
        double lat = strtod(q, &lat_end);
        if (!lat_end || lat_end == q) break;

        // Parse lon
        q = strchr(lon_key, ':');
        if (!q) break;
        q++;
        q = skip_ws(q, end);
        if (q >= end) break;
        if (*q == '"') q++;
        char* lon_end = NULL;
        double lon = strtod(q, &lon_end);
        if (!lon_end || lon_end == q) break;

        // FIX: written so NaN fails too (NaN > 90.0 is false, so the old test let it through).
        if (!(lat >= -90.0 && lat <= 90.0)) break;
        if (!(lon >= -180.0 && lon <= 180.0)) break;

        if (!extract_json_string_field(name_key, end,
                                       (strstr(name_key, "\"display_name\"") == name_key) ? "\"display_name\"" : "\"name\"",
                                       out_results[count].name,
                                       sizeof(out_results[count].name))) {
            break;
        }
        utf8_clean(out_results[count].name);  // FIX: name may be cut mid-character

        out_results[count].lat = lat;
        out_results[count].lon = lon;
        count++;

        p = q;
        if (p < end) p++;
    }

    return count;
}

static bool parse_reverse_geocode_json(const char* json, u32 json_size, GeocodeResult* out_result) {
    if (!json || json_size == 0 || !out_result) return false;

    const char* end = json + json_size;
    const char* name_key = strstr(json, "\"name\"");
    if (!name_key) name_key = strstr(json, "\"display_name\"");
    const char* lat_key = strstr(json, "\"lat\"");
    const char* lon_key = strstr(json, "\"lon\"");
    if (!name_key || !lat_key || !lon_key) return false;

    if (!extract_json_string_field(json, end,
                                   strstr(json, "\"display_name\"") ? "\"display_name\"" : "\"name\"",
                                   out_result->name,
                                   sizeof(out_result->name))) {
        return false;
    }

    const char* p = strchr(lat_key, ':');
    if (!p) return false;
    p++;
    p = skip_ws(p, end);
    out_result->lat = strtod(p, NULL);

    p = strchr(lon_key, ':');
    if (!p) return false;
    p++;
    p = skip_ws(p, end);
    out_result->lon = strtod(p, NULL);

    return out_result->name[0] != '\0';
}

static void open_reverse_geocode_center(void) {
    if (!is_connected()) {
        set_status_message("No WiFi for identify");
        return;
    }

    begin_bottom_console_ui();

    char url[512];
    if (network_get_proxy_enabled()) {
        snprintf(url, sizeof(url), PROXY_BASE_URL "/reverse?lat=%.6f&lon=%.6f", map_state.lat, map_state.lon);
    } else {
        snprintf(url, sizeof(url),
                 "https://nominatim.openstreetmap.org/reverse?format=jsonv2&zoom=18&lat=%.6f&lon=%.6f",
                 map_state.lat, map_state.lon);
    }

    consoleClear();
    printf("Identifying map center...\n");
    printf("%.6f, %.6f\n", map_state.lat, map_state.lon);

    u8* buf = NULL;
    u32 size = 0;
    if (!download_wait(url, &buf, &size) || !buf || size == 0) {  // FIX: off the main thread
        if (buf) free(buf);
        consoleClear();
        printf("Reverse geocode failed.\n");
        printf("Press B to return\n");
        while (aptMainLoop() && !g_should_exit) {
            hidScanInput();
            u32 kd = hidKeysDown();
            if (kd & KEY_START) {
                g_should_exit = true;
                end_bottom_console_ui(NULL);
                return;
            }
            if (kd & KEY_B) {
                end_bottom_console_ui("Identify failed");
                return;
            }
            svcSleepThread(60000000LL);
        }
        end_bottom_console_ui(NULL);
        return;
    }

    u8* tmp = (u8*)realloc(buf, size + 1);
    if (tmp) {  // FIX: a failed realloc used to fall through and write buf[size] out of bounds
        buf = tmp;
        buf[size] = 0;
    } else {
        free(buf);
        buf = NULL;
    }

    GeocodeResult result;
    memset(&result, 0, sizeof(result));
    bool ok = buf && parse_reverse_geocode_json((const char*)buf, size, &result);
    free(buf);

    consoleClear();
    if (!ok) {
        printf("No place found for center.\n\n");
        printf("Press B to return\n");
    } else {
        add_recent(result.name, result.lat, result.lon);
        set_last_place_name(result.name);
        printf("Center place:\n\n");
        printf("%s\n\n", result.name);
        printf("%.6f, %.6f\n\n", result.lat, result.lon);
        printf("Saved to recents.\n");
        printf("Press B to return\n");
    }

    while (aptMainLoop() && !g_should_exit) {
        hidScanInput();
        u32 kd = hidKeysDown();
        if (kd & KEY_START) {
            g_should_exit = true;
            end_bottom_console_ui(NULL);
            return;
        }
        if (kd & KEY_B) {
            end_bottom_console_ui(ok ? "Identify complete" : "Identify done");
            return;
        }
        svcSleepThread(60000000LL);
    }
    end_bottom_console_ui(NULL);
}

// The part after the keyboard. See route_search_query.
#ifdef EMU_SCRIPT_SEARCH
static void address_search_query(const char* query) {
    // Coordinate entry shortcut: "lat,lon" jumps instantly without geocoding.
    double in_lat = 0.0, in_lon = 0.0;
    if (parse_latlon(query, &in_lat, &in_lon)) {
        map_state.offset_x = 0;
        map_state.offset_y = 0;
        map_state.dragging = false;
        map_state.gps_tracking = false;
        set_camera_target(in_lat, in_lon, g_target_zoom, true);
        add_recent(query, map_state.lat, map_state.lon);
        set_status_message("Jumped to coordinates");
        return;
    }

    if (query[0] == '\0') {  // FIX: an empty query is not sent
        set_status_message("Type a place name");
        return;
    }
    if (!is_connected()) {
        set_status_message("No WiFi for search");
        return;
    }

    show_results(geocode_search_ui(query), false);  // FIX: off the main thread
}
#endif
