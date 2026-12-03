/*
 * navi_retro.c  --  Retro JP navigation screens.
 *
 * The look follows what those units did, not any one unit's artwork: bevelled
 * panels, white gothic text with a drop shadow, one large turn arrow, a distance
 * gauge that empties as the junction nears, and a tilted junction with the route
 * as a big arrow. Highway exits get a green guide-sign tag. Approaching a turn the
 * screens turn amber, so the change shows from across the car. There's no VICS
 * badge, because no traffic data exists here.
 */

#include "navi_retro.h"
#include "nav_guidance.h"
#include "speedo_render.h"
#include "ui_text.h"
#include "voice.h"

#include <citro2d.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define DEG_TO_RAD ((float)M_PI / 180.0f)

#define TOP_W    400.0f
#define TOP_H    240.0f
#define BOT_W    320.0f
#define BOT_H    240.0f

/* Depths. citro2d draws later over earlier at equal depth, and main.c draws text
 * at 0.92, so everything here stays underneath that. */
#define Z_TOP 0.86f
#define Z_BOT 0.50f

/* Junction view */
#define JUNCTION_RANGE_M         300.0f
#define JUNCTION_RANGE_HIGHWAY_M 600.0f
#define GAUGE_SEGMENTS 12

/* A banner stays on the top screen this long. */
#define PROMPT_SHOW_S 4.0f

/* Soft buttons along the bottom */
#define BUTTON_COUNT 4
#define BUTTON_Y     186
#define BUTTON_H     50
#define BUTTON_W     72
#define BUTTON_GAP   2
#define BUTTON_LEFT  3

/* Junction picture */
#define PIC_W      256.0f
#define PIC_TOP    46.0f
#define PIC_BOTTOM 206.0f

/* Road geometry on the junction picture's ground, in its own units. */
#define JX_FOCAL     236.0f
#define JX_CAM_H     74.0f
#define JX_CAM_D     196.0f
#define JX_HORIZON   (PIC_TOP + 14.0f)
#define JX_CENTER_X  (PIC_W * 0.5f)
#define JX_ARM_LEN   420.0f
#define JX_IN_LEN    150.0f     /* any nearer and it's under the camera */
#define JX_ROAD_HALF 27.0f
#define JX_SIDE_HALF 16.0f      /* a road the route can't use */
#define JX_EDGE      3.5f
#define JX_ROUTE_LEN 170.0f
#define JX_ROUTE_HALF 11.0f

static inline u32 rgba(int r, int g, int b, int a) {
    return (u32)r | ((u32)g << 8) | ((u32)b << 16) | ((u32)a << 24);
}

static inline u32 rgb(int r, int g, int b) { return rgba(r, g, b, 255); }

typedef struct {
    u32 panel_top, panel_bottom;
    u32 cell, cell_edge;
    u32 button_top, button_bottom, button_light, button_dark;
    u32 text, label, accent, shadow;
    u32 arrow, arrow_edge;
    u32 warn;                       /* approaching: amber header, box frame */
    u32 exit_green, exit_text;      /* highway guide-sign tag */
    u32 lane_good, lane_bad;

    /* Junction picture */
    u32 sky_top, sky_low;
    u32 ground_far, ground_near;
    u32 road, road_edge, road_mark;
    u32 route_near, route_far, route_edge;
    u32 wall_lit, wall_dark, roof, window_on, window_off;
    u32 gauge_on, gauge_end, gauge_off;
} Theme;

static Theme theme_day(void) {
    Theme t = {
        .panel_top = rgb(0x2C, 0x5C, 0xA8), .panel_bottom = rgb(0x12, 0x2C, 0x5E),
        .cell = rgb(0x0C, 0x20, 0x48), .cell_edge = rgb(0x5C, 0x8C, 0xD0),
        .button_top = rgb(0x4C, 0x7C, 0xC8), .button_bottom = rgb(0x1E, 0x46, 0x8C),
        .button_light = rgb(0xA8, 0xCC, 0xF4), .button_dark = rgb(0x0A, 0x1C, 0x40),
        .text = rgb(0xFF, 0xFF, 0xFF), .label = rgb(0xA8, 0xD0, 0xFF),
        .accent = rgb(0xFF, 0xD0, 0x30), .shadow = rgba(0, 0, 0, 200),
        .arrow = rgb(0xFF, 0xD8, 0x28), .arrow_edge = rgb(0x10, 0x20, 0x40),
        .warn = rgb(0xFF, 0x9A, 0x1A),
        .exit_green = rgb(0x0B, 0x6E, 0x3C), .exit_text = rgb(0xFF, 0xFF, 0xFF),
        .lane_good = rgb(0xFF, 0xD8, 0x28), .lane_bad = rgb(0x66, 0x78, 0x94),
        .sky_top = rgb(0x3C, 0x84, 0xE4), .sky_low = rgb(0xC8, 0xE4, 0xFA),
        .ground_far = rgb(0xB8, 0xC8, 0xB4), .ground_near = rgb(0x8C, 0xA4, 0x8C),
        .road = rgb(0x66, 0x6C, 0x78), .road_edge = rgb(0xF4, 0xF4, 0xF0),
        .road_mark = rgb(0xF4, 0xF4, 0xF0),
        .route_near = rgb(0xFF, 0xD8, 0x20), .route_far = rgb(0xFF, 0x70, 0x10),
        .route_edge = rgb(0xFF, 0xFF, 0xFF),
        .wall_lit = rgb(0xD4, 0xDC, 0xE8), .wall_dark = rgb(0x9C, 0xA8, 0xBC),
        .roof = rgb(0xEE, 0xF0, 0xF6), .window_on = rgb(0x88, 0xA0, 0xC0),
        .window_off = rgb(0x78, 0x90, 0xB0),
        .gauge_on = rgb(0xFF, 0xD0, 0x30), .gauge_end = rgb(0xFF, 0x50, 0x30),
        .gauge_off = rgb(0x10, 0x24, 0x50),
    };
    return t;
}

static Theme theme_night(void) {
    Theme t = {
        .panel_top = rgb(0x12, 0x1C, 0x3C), .panel_bottom = rgb(0x06, 0x0A, 0x1C),
        .cell = rgb(0x02, 0x06, 0x14), .cell_edge = rgb(0x2C, 0x44, 0x7C),
        .button_top = rgb(0x20, 0x34, 0x64), .button_bottom = rgb(0x0C, 0x18, 0x38),
        .button_light = rgb(0x48, 0x68, 0xA8), .button_dark = rgb(0x02, 0x06, 0x14),
        .text = rgb(0xE8, 0xEE, 0xFF), .label = rgb(0x70, 0x94, 0xCC),
        .accent = rgb(0xFF, 0xB8, 0x30), .shadow = rgba(0, 0, 0, 220),
        .arrow = rgb(0xFF, 0xC0, 0x30), .arrow_edge = rgb(0x04, 0x08, 0x18),
        .warn = rgb(0xFF, 0x8A, 0x10),
        .exit_green = rgb(0x0A, 0x4A, 0x2A), .exit_text = rgb(0xE8, 0xFF, 0xF0),
        .lane_good = rgb(0xFF, 0xD0, 0x30), .lane_bad = rgb(0x2C, 0x38, 0x5C),
        .sky_top = rgb(0x04, 0x08, 0x20), .sky_low = rgb(0x18, 0x24, 0x54),
        .ground_far = rgb(0x10, 0x18, 0x38), .ground_near = rgb(0x0A, 0x10, 0x28),
        .road = rgb(0x2C, 0x38, 0x5C), .road_edge = rgb(0xA0, 0xB4, 0xDC),
        .road_mark = rgb(0xA0, 0xB4, 0xDC),
        .route_near = rgb(0xFF, 0xD0, 0x30), .route_far = rgb(0xFF, 0x60, 0x18),
        .route_edge = rgb(0xFF, 0xF0, 0xD0),
        .wall_lit = rgb(0x20, 0x2C, 0x50), .wall_dark = rgb(0x12, 0x1A, 0x38),
        .roof = rgb(0x2C, 0x3C, 0x68), .window_on = rgb(0xFF, 0xD0, 0x60),
        .window_off = rgb(0x18, 0x22, 0x44),
        .gauge_on = rgb(0xFF, 0xB8, 0x30), .gauge_end = rgb(0xFF, 0x48, 0x28),
        .gauge_off = rgb(0x0C, 0x14, 0x30),
    };
    return t;
}

static Theme theme_for(bool night) { return night ? theme_night() : theme_day(); }

/* -------------------------------------------------------------------------
 * Pure logic
 * ------------------------------------------------------------------------- */

int navi_next_turn(const NaviInfo *info, float *distance_m) {
    *distance_m = 0.0f;
    if (!info->route || !info->nav) return -1;

    int step = route_next_manoeuvre(info->route, info->nav->next_step);
    if (step < 0) return -1;

    float d = info->route->along_m[info->route->steps[step].first_point] - info->nav->progress_m;
    *distance_m = (d > 0.0f) ? d : 0.0f;
    return step;
}

float navi_junction_range_m(const Route *route, const NavState *nav) {
    return route_on_highway(route, nav) ? JUNCTION_RANGE_HIGHWAY_M : JUNCTION_RANGE_M;
}

NaviPanel navi_panel_for(const NaviInfo *info, int closed_step) {
    if (!info->route || !info->nav) return NAVI_PANEL_IDLE;

    GuideInstruction g;
    nav_guidance_get(info->route, info->nav, &g);
    if (g.phase == GUIDE_PHASE_NONE) return NAVI_PANEL_IDLE;
    if (info->nav->off_route || g.phase == GUIDE_PHASE_ARRIVED) return NAVI_PANEL_CRUISE;

    if (g.phase == GUIDE_PHASE_APPROACH && g.turn != GUIDE_TURN_ARRIVE && g.step != closed_step) {
        return NAVI_PANEL_JUNCTION;
    }
    return g.on_highway ? NAVI_PANEL_HIGHWAY : NAVI_PANEL_CRUISE;
}

int navi_gauge_lit(float distance_m, float range_m, int segments) {
    if (distance_m <= 0.0f || range_m <= 0.0f) return 0;
    if (distance_m >= range_m) return segments;

    int lit = (int)ceilf(distance_m / range_m * (float)segments);
    return (lit < 1) ? 1 : lit;
}

void navi_format_distance(char *out, size_t size, float metres) {
    if (metres < 0.0f) metres = 0.0f;

    if (metres >= 10000.0f) snprintf(out, size, "%d km", (int)(metres / 1000.0f + 0.5f));
    else if (metres >= 999.5f) snprintf(out, size, "%.1f km", (double)(metres / 1000.0f));
    else if (metres >= 300.0f) snprintf(out, size, "%d m", (int)(metres / 50.0f + 0.5f) * 50);
    else snprintf(out, size, "%d m", (int)(metres / 10.0f + 0.5f) * 10);
}

void navi_format_speed(char *out, size_t size, float speed_mps, bool has_speed) {
    if (!has_speed) {
        snprintf(out, size, "--");
        return;
    }
    snprintf(out, size, "%d", (int)(speed_mps * 3.6f + 0.5f));
}

void navi_format_clock(char *out, size_t size, int minutes) {
    if (minutes < 0) {
        snprintf(out, size, "--:--");
        return;
    }
    minutes %= 24 * 60;
    snprintf(out, size, "%02d:%02d", minutes / 60, minutes % 60);
}

void navi_format_eta(char *out, size_t size, int clock_minutes, float remaining_s) {
    if (clock_minutes < 0) {
        navi_format_clock(out, size, -1);
        return;
    }
    navi_format_clock(out, size, clock_minutes + (int)(remaining_s / 60.0f + 0.5f));
}

const char *navi_turn_word(const RouteStep *step) {
    static char exit_word[24];

    if (step->flags & ROUTE_STEP_ROUNDABOUT) {
        if (step->roundabout_exit > 0) {
            snprintf(exit_word, sizeof(exit_word), "Take exit %u", (unsigned)step->roundabout_exit);
            return exit_word;
        }
        return "Roundabout";
    }

    bool keep = (step->flags & (ROUTE_STEP_FORK | ROUTE_STEP_RAMP)) != 0;

    switch (step->turn) {
        case ROUTE_TURN_SLIGHT_RIGHT: return "Keep right";
        case ROUTE_TURN_RIGHT:        return keep ? "Keep right" : "Turn right";
        case ROUTE_TURN_SHARP_RIGHT:  return "Sharp right";
        case ROUTE_TURN_UTURN:        return "U-turn";
        case ROUTE_TURN_SHARP_LEFT:   return "Sharp left";
        case ROUTE_TURN_LEFT:         return keep ? "Keep left" : "Turn left";
        case ROUTE_TURN_SLIGHT_LEFT:  return "Keep left";
        case ROUTE_TURN_ARRIVE:       return "Arrive";
        default:                      return "Continue";
    }
}

const char *navi_guide_word(const GuideInstruction *g) {
    static char exit_word[24];

    switch (g->turn) {
        case GUIDE_TURN_SLIGHT_RIGHT: return "Keep right";
        case GUIDE_TURN_RIGHT:        return "Turn right";
        case GUIDE_TURN_SHARP_RIGHT:  return "Sharp right";
        case GUIDE_TURN_UTURN:        return "U-turn";
        case GUIDE_TURN_SHARP_LEFT:   return "Sharp left";
        case GUIDE_TURN_LEFT:         return "Turn left";
        case GUIDE_TURN_SLIGHT_LEFT:  return "Keep left";
        case GUIDE_TURN_ARRIVE:       return "Arrive";
        case GUIDE_TURN_MERGE:        return "Merge";
        case GUIDE_TURN_FORK_LEFT:    return "Keep left";
        case GUIDE_TURN_FORK_RIGHT:   return "Keep right";
        case GUIDE_TURN_ROUNDABOUT:
            if (g->roundabout_exit > 0) {
                snprintf(exit_word, sizeof(exit_word), "Take exit %u", (unsigned)g->roundabout_exit);
                return exit_word;
            }
            return "Roundabout";
        case GUIDE_TURN_EXIT_LEFT:
        case GUIDE_TURN_EXIT_RIGHT:
            if (g->exit_ref[0]) {
                snprintf(exit_word, sizeof(exit_word), "Exit %s", g->exit_ref);
                return exit_word;
            }
            return "Take exit";
        default:                      return "Continue";
    }
}

void navi_step_tag(char *out, size_t size, const Route *route, int step) {
    const RouteStep *s = &route->steps[step];
    const char *exit_number = route_string(route, s->exit_string);

    if (s->turn == ROUTE_TURN_ARRIVE) snprintf(out, size, "GOAL");
    else if (exit_number[0]) snprintf(out, size, "EXIT %s", exit_number);
    else if (s->flags & ROUTE_STEP_FORK) snprintf(out, size, "JCT");
    else if (s->flags & ROUTE_STEP_RAMP) snprintf(out, size, "RAMP");
    else if (s->flags & ROUTE_STEP_ROUNDABOUT) snprintf(out, size, "RBT");
    else snprintf(out, size, "TURN");
}

const char *navi_step_label(const Route *route, int step) {
    const RouteStep *s = &route->steps[step];
    const char *text = route_step_name(s);

    if (text[0]) return text;
    text = route_string(route, s->dest_string);
    if (text[0]) return text;
    text = route_string(route, s->ref_string);
    if (text[0]) return text;
    return (s->turn == ROUTE_TURN_ARRIVE) ? "Destination" : "Unnamed road";
}

bool navi_step_has_name(const Route *route, int step) {
    const RouteStep *s = &route->steps[step];
    return route_step_name(s)[0] || route_string(route, s->dest_string)[0] ||
           route_string(route, s->ref_string)[0];
}

/* Bytes in the character starting here. */
static int utf8_length(unsigned char lead) {
    if (lead >= 0xF0) return 4;
    if (lead >= 0xE0) return 3;
    if (lead >= 0xC0) return 2;
    return 1;
}

void navi_fit_text(char *out, size_t size, const char *text, int columns) {
    size_t i = 0, kept = 0;
    int used = 0;
    size_t len = strlen(text);

    while (i < len) {
        int n = utf8_length((unsigned char)text[i]);
        int width = (n > 1) ? 2 : 1;
        if (i + (size_t)n > len) break;     /* cut short in the source already */
        if (used + width > columns || i + (size_t)n + 3 > size) {
            /* Doesn't fit. Goes back far enough to make room for the dots. */
            snprintf(out, size, "%.*s..", (int)kept, text);
            return;
        }
        i += (size_t)n;
        used += width;
        if (used <= columns - 2) kept = i;
    }
    snprintf(out, size, "%.*s", (int)i, text);
}

const char *navi_compass_point(float heading_deg) {
    static const char *const points[8] = { "N", "NE", "E", "SE", "S", "SW", "W", "NW" };
    float h = fmodf(heading_deg, 360.0f);
    if (h < 0.0f) h += 360.0f;
    return points[(int)((h + 22.5f) / 45.0f) % 8];
}

/* The guidance for a step, as if the car were at the prompt's distance from it. */
static void guide_for_prompt(const Route *route, int step, RoutePrompt prompt, GuideInstruction *g) {
    static const float metres[] = { 0.0f, 2000.0f, 1000.0f, 700.0f, 300.0f, 100.0f };

    NavState nav;
    memset(&nav, 0, sizeof(nav));
    nav.active = true;
    nav.next_step = step;
    float along = route->along_m[route->steps[step].first_point];
    float at = along - metres[prompt];
    nav.progress_m = at > 0.0f ? at : 0.0f;
    nav_guidance_get(route, &nav, g);
    g->distance_m = metres[prompt];
}

/* What the banner and voice say for one event. Empty when nothing is said. */
static void guide_text(char *out, size_t size, VoiceLang lang, const GuideInstruction *g, GuideEvent ev) {
    VoiceUtterance u;
    out[0] = '\0';
    if (voice_compose(lang, g, ev, &u)) voice_text(lang, &u, out, size);
}

void navi_prompt_text(char *out, size_t size, RoutePrompt prompt, const Route *route, int step,
                      VoiceLang lang) {
    out[0] = '\0';
    if (prompt == ROUTE_PROMPT_NONE || !route || step < 0 || step >= route->step_count) return;

    GuideEvent ev;
    switch (prompt) {
        case ROUTE_PROMPT_2KM:
        case ROUTE_PROMPT_1KM:  ev = GUIDE_EVENT_FAR; break;
        case ROUTE_PROMPT_700M:
        case ROUTE_PROMPT_300M: ev = GUIDE_EVENT_EARLY; break;
        default:                ev = GUIDE_EVENT_SOON; break;
    }
    GuideInstruction g;
    guide_for_prompt(route, step, prompt, &g);
    guide_text(out, size, lang, &g, ev);
}

static int button_at(int x) {
    int pos = x - BUTTON_LEFT;
    if (pos < 0) return -1;
    int i = pos / (BUTTON_W + BUTTON_GAP);
    if (i >= BUTTON_COUNT || pos % (BUTTON_W + BUTTON_GAP) >= BUTTON_W) return -1;
    return i;
}

NaviAction navi_retro_hit_test(int touch_x, int touch_y, NaviPanel panel, bool has_route) {
    /* Zoom is not in this row any more: the slim strip on the right edge does it. */
    static const NaviAction actions[BUTTON_COUNT] = {
        NAVI_ACTION_DAY_NIGHT, NAVI_ACTION_NAVIGATE, NAVI_ACTION_MENU, NAVI_ACTION_MARK,
    };

    if (panel == NAVI_PANEL_JUNCTION) return NAVI_ACTION_NONE;
    if (touch_y < BUTTON_Y || touch_y >= BUTTON_Y + BUTTON_H) return NAVI_ACTION_NONE;

    int i = button_at(touch_x);
    if (i < 0) return NAVI_ACTION_NONE;
    if (i == 1 && has_route) return NAVI_ACTION_END_ROUTE;
    return actions[i];
}

void navi_junction_point(float x, float y, float lift, float *screen_x, float *screen_y) {
    float z = y + JX_CAM_D;
    if (z < 8.0f) z = 8.0f;     /* under the camera: pinned, never flipped */
    *screen_x = JX_CENTER_X + JX_FOCAL * x / z;
    *screen_y = JX_HORIZON + JX_FOCAL * (JX_CAM_H - lift) / z;
}

/* -------------------------------------------------------------------------
 * State
 * ------------------------------------------------------------------------- */

static GuideState g_guide;
static int   g_closed_step = -1;
static char  g_prompt_text[96] = {0};
static float g_prompt_left_s = 0.0f;

void navi_retro_reset(void) {
    nav_guidance_reset(&g_guide);
    g_closed_step = -1;
    g_prompt_text[0] = '\0';
    g_prompt_left_s = 0.0f;
}

static RoutePrompt prompt_for_event(GuideEvent ev, const GuideInstruction *g) {
    switch (ev) {
        case GUIDE_EVENT_FAR:     return (g->distance_m > 1000.0f) ? ROUTE_PROMPT_2KM : ROUTE_PROMPT_1KM;
        case GUIDE_EVENT_EARLY:   return (g->distance_m > 300.0f) ? ROUTE_PROMPT_700M : ROUTE_PROMPT_300M;
        case GUIDE_EVENT_SOON:
        case GUIDE_EVENT_ARRIVED: return ROUTE_PROMPT_100M;
        default:                  return ROUTE_PROMPT_NONE;
    }
}

RoutePrompt navi_retro_tick(const NaviInfo *info, float dt_s) {
    if (g_prompt_left_s > 0.0f) g_prompt_left_s -= dt_s;
    if (!info->route || !info->nav || info->nav->off_route) return ROUTE_PROMPT_NONE;

    GuideInstruction g;
    nav_guidance_get(info->route, info->nav, &g);
    GuideEvent ev = nav_guidance_tick(&g_guide, &g);
    if (ev == GUIDE_EVENT_NONE || ev == GUIDE_EVENT_REROUTED) return ROUTE_PROMPT_NONE;

    VoiceLang lang = info->japanese_labels ? VOICE_LANG_JA : VOICE_LANG_EN;
    guide_text(g_prompt_text, sizeof(g_prompt_text), lang, &g, ev);
    g_prompt_left_s = PROMPT_SHOW_S;
    return prompt_for_event(ev, &g);
}

NaviAction navi_retro_touch(const NaviInfo *info, int touch_x, int touch_y) {
    NaviPanel panel = navi_panel_for(info, g_closed_step);

    if (panel == NAVI_PANEL_JUNCTION) {
        float distance;
        g_closed_step = navi_next_turn(info, &distance);
        return NAVI_ACTION_NONE;
    }
    return navi_retro_hit_test(touch_x, touch_y, panel, info->route != NULL);
}

int navi_retro_clock_minutes(void) {
    time_t now = time(NULL);
    struct tm *local = localtime(&now);
    if (!local) return -1;
    return local->tm_hour * 60 + local->tm_min;
}

/* -------------------------------------------------------------------------
 * Drawing helpers
 * ------------------------------------------------------------------------- */

/* White gothic with a hard drop shadow reads over a busy map. */
static void text_shadow(float x, float y, float scale, u32 color, u32 shadow, u32 flags, const char *text) {
    ui_text(x + 1.0f, y + 1.0f, scale, shadow, flags, text);
    ui_text(x, y, scale, color, flags, text);
}

static void bevel_box(float x, float y, float w, float h, float z, u32 top, u32 bottom, u32 light, u32 dark) {
    C2D_DrawRectangle(x, y, z, w, h, top, top, bottom, bottom);
    C2D_DrawRectSolid(x, y, z, w, 1.0f, light);
    C2D_DrawRectSolid(x, y, z, 1.0f, h, light);
    C2D_DrawRectSolid(x, y + h - 1.0f, z, w, 1.0f, dark);
    C2D_DrawRectSolid(x + w - 1.0f, y, z, 1.0f, h, dark);
}

static void inset_cell(float x, float y, float w, float h, float z, const Theme *t) {
    C2D_DrawRectSolid(x, y, z, w, h, t->cell_edge);
    C2D_DrawRectSolid(x + 1.0f, y + 1.0f, z, w - 2.0f, h - 2.0f, t->cell);
}

/* A frame of `width` pixels round a box, drawn over it. */
static void frame_box(float x, float y, float w, float h, float width, u32 color, float z) {
    C2D_DrawRectSolid(x, y, z, w, width, color);
    C2D_DrawRectSolid(x, y + h - width, z, w, width, color);
    C2D_DrawRectSolid(x, y, z, width, h, color);
    C2D_DrawRectSolid(x + w - width, y, z, width, h, color);
}

static void thick_line(float x0, float y0, float x1, float y1, float width, u32 color, float z) {
    C2D_DrawLine(x0, y0, color, x1, y1, color, width, z);
}

/* One stroke with round ends, so corners join cleanly. */
static void round_stroke(float x0, float y0, float x1, float y1, float width, u32 color, float z) {
    thick_line(x0, y0, x1, y1, width, color, z);
    C2D_DrawCircleSolid(x0, y0, z, width * 0.5f, color);
    C2D_DrawCircleSolid(x1, y1, z, width * 0.5f, color);
}

static void arrow_head(float tx, float ty, float dx, float dy, float size, u32 color, float z) {
    float bx = tx - dx * size, by = ty - dy * size;
    float nx = -dy * size * 0.72f, ny = dx * size * 0.72f;
    C2D_DrawTriangle(tx, ty, color, bx + nx, by + ny, color, bx - nx, by - ny, color, z);
}

/* A road-sign arrow: stem, bend, head. Edge first, fill second, one call each. */
static void turn_shape(float cx, float cy, float s, RouteTurn turn, float width, float head, u32 color, float z) {
    static const float angles[] = { 0.0f, 40.0f, 90.0f, 135.0f, 180.0f, -135.0f, -90.0f, -40.0f, 0.0f };
    float a = angles[turn] * DEG_TO_RAD;
    float dx = sinf(a), dy = -cosf(a);

    float foot_y = cy + s * 0.46f;
    float bend_y = cy + s * 0.08f;

    if (turn == ROUTE_TURN_UTURN) {
        /* Up the right of the box, over the top, down the left, arrow pointing
         * back the way it came. */
        float right = cx + s * 0.20f, left = cx - s * 0.20f;
        float top = cy - s * 0.14f;
        const int arc_steps = 8;

        round_stroke(right, foot_y, right, top, width, color, z);
        float px = right, py = top;
        for (int i = 1; i <= arc_steps; i++) {
            float t = (float)i / arc_steps * (float)M_PI;
            float qx = cx + cosf(t) * s * 0.20f;
            float qy = top - sinf(t) * s * 0.22f;
            round_stroke(px, py, qx, qy, width, color, z);
            px = qx;
            py = qy;
        }
        float tip = cy + s * 0.34f;
        thick_line(left, top, left, tip - head * 0.8f, width, color, z);
        arrow_head(left, tip, 0.0f, 1.0f, head, color, z);
        return;
    }

    float tip_x = cx + dx * s * 0.42f, tip_y = bend_y + dy * s * 0.44f;
    if (turn == ROUTE_TURN_STRAIGHT) tip_y = cy - s * 0.46f;

    float end_x = tip_x - dx * head * 0.8f, end_y = tip_y - dy * head * 0.8f;
    round_stroke(cx, foot_y, cx, bend_y, width, color, z);
    round_stroke(cx, bend_y, end_x, end_y, width, color, z);
    arrow_head(tip_x, tip_y, dx, dy, head, color, z);
}

static void roundabout_shape(float cx, float cy, float s, RouteTurn turn, u32 fill, u32 edge, float z) {
    float r = s * 0.26f;

    /* In the box the ring sits above the road coming in. */
    float ring_y = cy - s * 0.04f;
    C2D_DrawCircleSolid(cx, ring_y, z, r + s * 0.12f, edge);
    C2D_DrawCircleSolid(cx, ring_y, z, r + s * 0.08f, fill);
    C2D_DrawCircleSolid(cx, ring_y, z, r - s * 0.08f, edge);

    thick_line(cx, cy + s * 0.46f, cx, ring_y + r, s * 0.14f, fill, z);

    static const float angles[] = { 0.0f, 40.0f, 90.0f, 135.0f, 180.0f, -135.0f, -90.0f, -40.0f, 0.0f };
    float a = angles[turn] * DEG_TO_RAD;
    float dx = sinf(a), dy = -cosf(a);
    float out_x = cx + dx * (r + s * 0.02f), out_y = ring_y + dy * (r + s * 0.02f);
    float tip_x = cx + dx * (r + s * 0.26f), tip_y = ring_y + dy * (r + s * 0.26f);
    thick_line(out_x, out_y, tip_x - dx * s * 0.08f, tip_y - dy * s * 0.08f, s * 0.14f, fill, z);
    arrow_head(tip_x, tip_y, dx, dy, s * 0.2f, fill, z);
}

static void goal_flag(float cx, float cy, float s, u32 color, u32 edge, float z) {
    float pole_x = cx - s * 0.20f;
    float top = cy - s * 0.42f, foot = cy + s * 0.42f;
    C2D_DrawRectSolid(pole_x - 2.0f, top - 1.0f, z, 5.0f, foot - top + 2.0f, edge);
    C2D_DrawRectSolid(pole_x - 1.0f, top, z, 3.0f, foot - top, color);

    /* Chequered flag */
    float cell = s * 0.13f;
    for (int row = 0; row < 3; row++) {
        for (int col = 0; col < 4; col++) {
            u32 c = ((row + col) & 1) ? edge : color;
            C2D_DrawRectSolid(pole_x + 2.0f + (float)col * cell, top + (float)row * cell, z, cell, cell, c);
        }
    }
}

/* The shape for a guidance turn. Merges and forks are drawn as the bend they
 * resemble; a highway exit as its slight curve. */
static RouteTurn shape_turn(GuideTurn t) {
    switch (t) {
        case GUIDE_TURN_SLIGHT_RIGHT: return ROUTE_TURN_SLIGHT_RIGHT;
        case GUIDE_TURN_RIGHT:        return ROUTE_TURN_RIGHT;
        case GUIDE_TURN_SHARP_RIGHT:  return ROUTE_TURN_SHARP_RIGHT;
        case GUIDE_TURN_UTURN:        return ROUTE_TURN_UTURN;
        case GUIDE_TURN_SHARP_LEFT:   return ROUTE_TURN_SHARP_LEFT;
        case GUIDE_TURN_LEFT:         return ROUTE_TURN_LEFT;
        case GUIDE_TURN_SLIGHT_LEFT:
        case GUIDE_TURN_FORK_LEFT:
        case GUIDE_TURN_EXIT_LEFT:    return ROUTE_TURN_SLIGHT_LEFT;
        case GUIDE_TURN_FORK_RIGHT:
        case GUIDE_TURN_EXIT_RIGHT:   return ROUTE_TURN_SLIGHT_RIGHT;
        default:                      return ROUTE_TURN_STRAIGHT;
    }
}

/* The turn symbol for a guidance instruction. */
static void guide_icon(float cx, float cy, float s, const GuideInstruction *g, const Theme *t, float z) {
    if (g->turn == GUIDE_TURN_ARRIVE) {
        goal_flag(cx, cy, s, t->arrow, t->arrow_edge, z);
    } else if (g->turn == GUIDE_TURN_ROUNDABOUT) {
        roundabout_shape(cx, cy, s, ROUTE_TURN_STRAIGHT, t->arrow, t->arrow_edge, z);
    } else {
        RouteTurn rt = shape_turn(g->turn);
        float width = s * 0.16f, head = s * 0.34f;
        turn_shape(cx, cy, s, rt, width + 3.0f, head + 3.0f, t->arrow_edge, z);
        turn_shape(cx, cy, s, rt, width, head, t->arrow, z);
    }
}

static void compass_dial(float cx, float cy, float r, float heading_deg, const Theme *t, float z) {
    float north = -heading_deg * DEG_TO_RAD;    /* where north is on the dial */
    float nx = sinf(north), ny = -cosf(north);

    C2D_DrawCircleSolid(cx, cy, z, r, t->cell_edge);
    C2D_DrawCircleSolid(cx, cy, z, r - 1.5f, t->cell);

    for (int i = 0; i < 8; i++) {
        float a = north + (float)i * 45.0f * DEG_TO_RAD;
        float tx = sinf(a), ty = -cosf(a);
        float inner = r - ((i & 1) ? 4.0f : 6.0f);
        thick_line(cx + tx * inner, cy + ty * inner, cx + tx * (r - 2.0f), cy + ty * (r - 2.0f),
                   1.2f, t->label, z);
    }

    float head = r * 0.72f, tail = r * 0.62f, half = r * 0.20f;
    float sx = -ny * half, sy = nx * half;
    u32 red = rgb(0xF0, 0x30, 0x20), pale = rgb(0xE8, 0xEC, 0xF4);
    C2D_DrawTriangle(cx + nx * head, cy + ny * head, red, cx + sx, cy + sy, red, cx - sx, cy - sy, red, z);
    C2D_DrawTriangle(cx - nx * tail, cy - ny * tail, pale, cx + sx, cy + sy, pale, cx - sx, cy - sy, pale, z);
    C2D_DrawCircleSolid(cx, cy, z, 1.6f, t->cell_edge);
}

/* Speed as the compact speedometer draws it. It fills its own rectangle. */
static void draw_speed(const NaviInfo *info, float x, float y, float w, float h) {
    SpeedoView v;
    memset(&v, 0, sizeof(v));
    v.valid = info->has_speed;
    v.speed_kmh = info->has_speed ? (int)(info->speed_mps * 3.6f + 0.5f) : 0;
    v.signal = info->has_speed ? SPEEDO_SIGNAL_OK : SPEEDO_SIGNAL_NONE;
    v.accuracy_m = GPS_UNKNOWN;
    v.connected = info->has_speed;
    v.heading_deg = info->has_heading ? (int)info->heading_deg : -1;
    speedo_render_draw(&v, SPEEDO_LAYOUT_COMPACT, x, y, w, h, NULL);
}

/* -------------------------------------------------------------------------
 * Top screen, over the map
 * ------------------------------------------------------------------------- */

static void draw_scale_bar(const NaviInfo *info, const Theme *t, float x, float y) {
    /* Bird's-eye scale only holds at the car, which is where the eye is. */
    double circumference = 40075016.686 * cos(info->lat * M_PI / 180.0);
    float m_per_px = (float)(circumference / (double)(256 << info->zoom));

    static const int choices[] = { 25, 50, 100, 200, 500, 1000, 2000 };
    int metres = choices[0];
    for (int i = 0; i < 7; i++) {
        if ((float)choices[i] / m_per_px <= 72.0f) metres = choices[i];
    }

    float w = (float)metres / m_per_px;
    char label[12];
    navi_format_distance(label, sizeof(label), (float)metres);

    C2D_DrawRectSolid(x - 4.0f, y - 16.0f, Z_TOP, w + 8.0f, 22.0f, rgba(0x06, 0x12, 0x30, 170));
    C2D_DrawRectSolid(x, y, Z_TOP, w, 3.0f, t->text);
    ui_text(x, y - 16.0f, 0.42f, t->text, 0, label);
}

void navi_retro_draw_top(const NaviInfo *info) {
    Theme t = theme_for(info->night);
    char line[96];
    char fitted[64];

    /* Compass, top left, with how the map is turned. Tells the driver at once
     * that up is the way the car points. */
    float heading = info->has_heading ? info->heading_deg : 0.0f;
    compass_dial(28.0f, 28.0f, 23.0f, heading, &t, Z_TOP);
    C2D_DrawRectSolid(4.0f, 54.0f, Z_TOP, 48.0f, 13.0f, rgba(0x06, 0x12, 0x30, 190));
    ui_text(28.0f, 54.0f, 0.36f, t.text, C2D_AlignCenter, info->japanese_labels ? "進行方向" : "HEAD UP");

    /* Clock, top right. */
    navi_format_clock(line, sizeof(line), info->clock_minutes);
    bevel_box(TOP_W - 60.0f, 4.0f, 56.0f, 20.0f, Z_TOP, t.button_top, t.button_bottom, t.button_light, t.button_dark);
    text_shadow(TOP_W - 32.0f, 5.0f, 0.5f, t.text, t.shadow, C2D_AlignCenter, line);

    draw_scale_bar(info, &t, 8.0f, 196.0f);

    bool off = info->nav && info->nav->off_route;
    GuideInstruction g;
    nav_guidance_get(info->route, info->nav, &g);

    /* Turn box on the right. Amber frame while approaching; a green tag above
     * the distance when the turn is a motorway exit. */
    if (!off && (g.phase == GUIDE_PHASE_CRUISE || g.phase == GUIDE_PHASE_APPROACH)) {
        float x = TOP_W - 82.0f, y = 28.0f;
        bool approaching = (g.phase == GUIDE_PHASE_APPROACH);
        bevel_box(x, y, 78.0f, 88.0f, Z_TOP, t.panel_top, t.panel_bottom, t.button_light, t.button_dark);
        if (approaching) frame_box(x, y, 78.0f, 88.0f, 3.0f, t.warn, Z_TOP);

        if (g.highway_exit && g.exit_ref[0]) {
            /* Guide-sign green, with the number in it. */
            C2D_DrawRectSolid(x + 4.0f, y + 4.0f, Z_TOP, 70.0f, 16.0f, t.exit_green);
            snprintf(fitted, sizeof(fitted), "EXIT %s", g.exit_ref);
            navi_fit_text(line, sizeof(line), fitted, 11);
            ui_text(x + 39.0f, y + 6.0f, 0.42f, t.exit_text, C2D_AlignCenter, line);
            turn_shape(x + 39.0f, y + 40.0f, 40.0f, ROUTE_TURN_SLIGHT_RIGHT, 6.0f, 12.0f, t.arrow, Z_TOP);
        } else {
            guide_icon(x + 39.0f, y + 33.0f, 52.0f, &g, &t, Z_TOP);
        }
        navi_format_distance(line, sizeof(line), g.distance_m);
        text_shadow(x + 39.0f, y + 65.0f, 0.56f, approaching ? t.warn : t.text, t.shadow, C2D_AlignCenter, line);
    }

    /* A banner runs across the top with what the voice says. */
    if (off) {
        C2D_DrawRectSolid(70.0f, 8.0f, Z_TOP, 240.0f, 22.0f, rgba(0xB0, 0x30, 0x10, 230));
        text_shadow(190.0f, 10.0f, 0.5f, t.text, t.shadow, C2D_AlignCenter, "Recalculating route");
    } else if (g_prompt_left_s > 0.0f && g_prompt_text[0]) {
        navi_fit_text(fitted, sizeof(fitted), g_prompt_text, 46);
        C2D_DrawRectSolid(70.0f, 8.0f, Z_TOP, 240.0f, 22.0f, rgba(0x06, 0x12, 0x30, 220));
        C2D_DrawRectSolid(70.0f, 8.0f, Z_TOP, 3.0f, 22.0f, t.warn);
        text_shadow(190.0f, 10.0f, 0.46f, t.accent, t.shadow, C2D_AlignCenter, fitted);
    }

    /* The road being driven, along the bottom. The map credit takes the corner
     * to its right. */
    if (info->route && info->nav && info->nav->next_step > 0 &&
        navi_step_has_name(info->route, info->nav->next_step - 1)) {
        const char *road = navi_step_label(info->route, info->nav->next_step - 1);
        navi_fit_text(fitted, sizeof(fitted), road, 40);
        C2D_DrawRectSolid(4.0f, TOP_H - 22.0f, Z_TOP, 254.0f, 19.0f, rgba(0x06, 0x12, 0x30, 200));
        ui_text(131.0f, TOP_H - 21.0f, 0.46f, t.text, C2D_AlignCenter, fitted);
    }
}

/* -------------------------------------------------------------------------
 * Bottom screen
 * ------------------------------------------------------------------------- */

static void draw_buttons(const NaviInfo *info, const Theme *t) {
    const char *labels[BUTTON_COUNT] = {
        info->night ? "Day" : "Night", info->route ? "End" : "Go", "Menu", "Mark",
    };

    for (int i = 0; i < BUTTON_COUNT; i++) {
        float x = BUTTON_LEFT + (float)i * (BUTTON_W + BUTTON_GAP);
        bevel_box(x, BUTTON_Y, BUTTON_W, BUTTON_H, Z_BOT, t->button_top, t->button_bottom,
                  t->button_light, t->button_dark);
        text_shadow(x + BUTTON_W * 0.5f, BUTTON_Y + 13.0f, 0.5f, t->text, t->shadow, C2D_AlignCenter, labels[i]);
    }
}

/* A label over a value, in a recessed cell. */
static void info_cell(float x, float y, float w, float h, const Theme *t, const char *label,
                      const char *kana, bool japanese, const char *value, u32 color) {
    inset_cell(x, y, w, h, Z_BOT, t);
    ui_text(x + 4.0f, y + 3.0f, 0.4f, t->label, 0, japanese ? kana : label);
    text_shadow(x + w * 0.5f, y + 23.0f, 0.8f, color, t->shadow, C2D_AlignCenter, value);
}

/* Arrival time, distance left and speed, along the bottom of every panel. */
static void draw_trip_row(const NaviInfo *info, const Theme *t) {
    const float y = 107.0f, h = 75.0f;
    char eta[12], left[20];

    navi_format_eta(eta, sizeof(eta), info->clock_minutes, info->nav ? info->nav->remaining_s : 0.0f);
    navi_format_distance(left, sizeof(left), info->nav ? info->nav->remaining_m : 0.0f);

    info_cell(4.0f, y, 100.0f, h, t, "ETA", "到着予定", info->japanese_labels, eta, t->text);
    info_cell(108.0f, y, 100.0f, h, t, "REMAIN", "残り距離", info->japanese_labels, left, t->text);

    inset_cell(212.0f, y, 104.0f, h, Z_BOT, t);
    draw_speed(info, 214.0f, y + 2.0f, 100.0f, h - 4.0f);
}

static void draw_base(const Theme *t) {
    C2D_DrawRectangle(0.0f, 0.0f, Z_BOT, BOT_W, BOT_H, t->panel_top, t->panel_top, t->panel_bottom, t->panel_bottom);
}

static void lane_arrow_shape(float cx, float cy, float s, u8 lane, u32 color, float z);

/* A lane strip: one cell per lane, arrows on each, recommended lanes lit. Only
 * called when the route carried lane data. */
static void draw_lane_bar(const RouteJunction *j, float x, float y, float cell_w, float h,
                          const Theme *t, float z) {
    float total = (float)j->lane_count * cell_w;
    C2D_DrawRectSolid(x - 2.0f, y - 2.0f, z, total + 4.0f, h + 4.0f, rgba(0x06, 0x12, 0x30, 230));

    for (int i = 0; i < j->lane_count; i++) {
        bool good = (j->lanes[i] & ROUTE_LANE_RECOMMENDED) != 0;
        float lane_x = x + (float)i * cell_w;

        if (good) C2D_DrawRectSolid(lane_x + 1.0f, y, z, cell_w - 2.0f, h, t->lane_good);
        lane_arrow_shape(lane_x + cell_w * 0.5f, y + h * 0.5f, h - 6.0f, j->lanes[i],
                         good ? t->arrow_edge : t->lane_bad, z);
        if (i > 0) C2D_DrawRectSolid(lane_x, y, z, 1.0f, h, t->lane_bad);
    }
}

static void lane_arrow_shape(float cx, float cy, float s, u8 lane, u32 color, float z) {
    static const struct { u8 bit; float angle; } arrows[] = {
        { ROUTE_LANE_LEFT, -90.0f }, { ROUTE_LANE_SLIGHT_LEFT, -40.0f }, { ROUTE_LANE_STRAIGHT, 0.0f },
        { ROUTE_LANE_SLIGHT_RIGHT, 40.0f }, { ROUTE_LANE_RIGHT, 90.0f }, { ROUTE_LANE_UTURN, -180.0f },
    };

    float foot = cy + s * 0.5f, mid = cy + s * 0.12f;
    thick_line(cx, foot, cx, mid, 3.0f, color, z);

    for (size_t i = 0; i < sizeof(arrows) / sizeof(arrows[0]); i++) {
        if (!(lane & arrows[i].bit)) continue;
        float a = arrows[i].angle * DEG_TO_RAD;
        float dx = sinf(a), dy = -cosf(a);
        float tip_x = cx + dx * s * 0.34f, tip_y = mid + dy * s * 0.34f;
        thick_line(cx, mid, tip_x, tip_y, 3.0f, color, z);
        arrow_head(tip_x + dx * 6.0f, tip_y + dy * 6.0f, dx, dy, 8.0f, color, z);
    }
}

/* ---- junction picture ---- */

typedef struct { float x, y; } Pt;

static Pt jx(float x, float y, float lift) {
    Pt p;
    navi_junction_point(x, y, lift, &p.x, &p.y);
    return p;
}

static void quad(Pt a, Pt b, Pt c, Pt d, u32 near_color, u32 far_color, float z) {
    C2D_DrawTriangle(a.x, a.y, near_color, b.x, b.y, near_color, c.x, c.y, far_color, z);
    C2D_DrawTriangle(b.x, b.y, near_color, c.x, c.y, far_color, d.x, d.y, far_color, z);
}

/* A strip of ground from a to b. */
static void ground_strip(float ax, float ay, float bx, float by, float half, u32 near_color, u32 far_color, float z) {
    float dx = bx - ax, dy = by - ay;
    float len = sqrtf(dx * dx + dy * dy);
    if (len <= 0.0f) return;
    float nx = -dy / len * half, ny = dx / len * half;
    quad(jx(ax + nx, ay + ny, 0.0f), jx(ax - nx, ay - ny, 0.0f),
         jx(bx + nx, by + ny, 0.0f), jx(bx - nx, by - ny, 0.0f), near_color, far_color, z);
}

static void ground_disc(float x, float y, float r, u32 color, float z) {
    const int sides = 16;
    Pt center = jx(x, y, 0.0f);
    Pt prev = jx(x + r, y, 0.0f);
    for (int i = 1; i <= sides; i++) {
        float a = (float)i / sides * 2.0f * (float)M_PI;
        Pt next = jx(x + cosf(a) * r, y + sinf(a) * r, 0.0f);
        C2D_DrawTriangle(center.x, center.y, color, prev.x, prev.y, color, next.x, next.y, color, z);
        prev = next;
    }
}

/* How far an arm can run before it goes under the camera. */
static float arm_length(float angle_deg, float wanted) {
    float c = cosf(angle_deg * DEG_TO_RAD);
    if (c >= -0.05f) return wanted;
    float reach = JX_IN_LEN / -c;
    return (reach < wanted) ? reach : wanted;
}

/* A plain block standing in a gap between roads. Two faces show, whichever two
 * face the camera. */
static void building(float x, float y, float half_w, float half_d, float height, const Theme *t, float z) {
    float x0 = x - half_w, x1 = x + half_w;
    float y0 = y - half_d, y1 = y + half_d;

    quad(jx(x0, y0, 0.0f), jx(x1, y0, 0.0f), jx(x0, y0, height), jx(x1, y0, height),
         t->wall_dark, t->wall_lit, z);

    if (x > 0.0f) {
        quad(jx(x0, y0, 0.0f), jx(x0, y1, 0.0f), jx(x0, y0, height), jx(x0, y1, height),
             t->wall_dark, t->wall_dark, z);
    } else {
        quad(jx(x1, y0, 0.0f), jx(x1, y1, 0.0f), jx(x1, y0, height), jx(x1, y1, height),
             t->wall_dark, t->wall_dark, z);
    }

    quad(jx(x0, y0, height), jx(x1, y0, height), jx(x0, y1, height), jx(x1, y1, height),
         t->roof, t->roof, z);

    /* Windows on the front. By day a grid of darker panes, by night some are lit,
     * chosen from the position so they stay put from frame to frame. */
    const int cols = 4;
    int rows = (int)(height / 13.0f);
    float pane_w = (x1 - x0) / (float)(cols * 2 + 1);
    for (int r = 0; r < rows; r++) {
        float base = 7.0f + (float)r * 13.0f;
        for (int c = 0; c < cols; c++) {
            bool on = ((c * 7 + r * 13 + (int)fabsf(x) + (int)fabsf(y)) % 3) != 0;
            u32 pane = on ? t->window_on : t->window_off;
            float wx = x0 + pane_w * (float)(c * 2 + 1);
            quad(jx(wx, y0, base), jx(wx + pane_w, y0, base),
                 jx(wx, y0, base + 6.0f), jx(wx + pane_w, y0, base + 6.0f), pane, pane, z);
        }
    }
}

static void draw_buildings(const RouteArm *arms, int count, const Theme *t, float z) {
    float angles[ROUTE_MAX_ARMS + 2];
    int n = 0;

    for (int i = 0; i < count; i++) {
        float a = arms[i].angle_deg;
        if (a < 0.0f) a += 360.0f;
        angles[n++] = a;
    }
    for (int i = 1; i < n; i++) {
        float key = angles[i];
        int j = i - 1;
        while (j >= 0 && angles[j] > key) { angles[j + 1] = angles[j]; j--; }
        angles[j + 1] = key;
    }

    typedef struct { float x, y, w, d, h; } Block;
    Block blocks[ROUTE_MAX_ARMS * 3];
    int block_count = 0;

    for (int i = 0; i < n; i++) {
        float from = angles[i];
        float to = (i + 1 < n) ? angles[i + 1] : angles[0] + 360.0f;
        float gap = to - from;
        if (gap < 40.0f) continue;

        float mid = (from + to) * 0.5f * DEG_TO_RAD;
        float half_gap = gap * 0.5f * DEG_TO_RAD;
        float dx = sinf(mid), dy = cosf(mid);

        const float half = 25.0f;
        float clear = (JX_ROAD_HALF + JX_EDGE + half * 1.35f) / sinf(half_gap);

        for (int row = 0; row < 3; row++) {
            float r = clear + (float)row * 72.0f;
            float x = dx * r, y = dy * r;
            if (y < -36.0f) continue;   /* would stand in front of the approach */
            if (block_count == (int)(sizeof(blocks) / sizeof(blocks[0]))) break;

            float h = 34.0f + (float)((int)(fabsf(x) * 7.0f + fabsf(y) * 3.0f) % 44);
            Block b = { x, y, half, half, h };
            blocks[block_count++] = b;
        }
    }

    for (int i = 1; i < block_count; i++) {
        Block key = blocks[i];
        int j = i - 1;
        while (j >= 0 && blocks[j].y < key.y) { blocks[j + 1] = blocks[j]; j--; }
        blocks[j + 1] = key;
    }
    for (int i = 0; i < block_count; i++) {
        building(blocks[i].x, blocks[i].y, blocks[i].w, blocks[i].d, blocks[i].h, t, z);
    }
}

static void draw_crossing(const Theme *t, float z) {
    /* Zebra stripes across the road just before the junction. */
    const float y0 = -(JX_ROAD_HALF + 22.0f), depth = 15.0f;
    for (float x = -JX_ROAD_HALF + 3.0f; x < JX_ROAD_HALF - 3.0f; x += 8.0f) {
        ground_strip(x + 2.0f, y0, x + 2.0f, y0 + depth, 2.0f, t->road_mark, t->road_mark, z);
    }
}

static void draw_center_marks(const RouteArm *arms, int count, const Theme *t, float z) {
    for (int i = 0; i < count; i++) {
        float a = arms[i].angle_deg * DEG_TO_RAD;
        float dx = sinf(a), dy = cosf(a);
        float len = arm_length(arms[i].angle_deg, JX_ARM_LEN);

        for (float r = JX_ROAD_HALF * 2.4f; r + 18.0f < len; r += 44.0f) {
            ground_strip(dx * r, dy * r, dx * (r + 18.0f), dy * (r + 18.0f), 1.2f, t->road_mark, t->road_mark, z);
        }
    }
}

/* The route, as one fat arrow: up the road in, round the corner, out along the
 * road to take. */
static void draw_route_arrow(float out_deg, const Theme *t, float z) {
    float a = out_deg * DEG_TO_RAD;
    float dx = sinf(a), dy = cosf(a);
    float len = arm_length(out_deg, JX_ROUTE_LEN);
    float shaft_end = len - 30.0f;
    float start_y = -JX_IN_LEN;

    const float edge = 3.5f;
    float ex = dx * shaft_end, ey = dy * shaft_end;
    float tip_x = dx * (len + 16.0f), tip_y = dy * (len + 16.0f);
    float side = JX_ROUTE_HALF * 2.1f;
    float nx = dy, ny = -dx;

    Pt tip = jx(tip_x, tip_y, 0.0f);
    Pt h0 = jx(ex + nx * side, ey + ny * side, 0.0f);
    Pt h1 = jx(ex - nx * side, ey - ny * side, 0.0f);

    /* Edge first */
    ground_strip(0.0f, start_y, 0.0f, 0.0f, JX_ROUTE_HALF + edge, t->route_edge, t->route_edge, z);
    ground_disc(0.0f, 0.0f, JX_ROUTE_HALF + edge, t->route_edge, z);
    ground_strip(0.0f, 0.0f, ex, ey, JX_ROUTE_HALF + edge, t->route_edge, t->route_edge, z);
    {
        Pt t0 = jx(tip_x + dx * edge * 2.0f, tip_y + dy * edge * 2.0f, 0.0f);
        Pt h2 = jx(ex + nx * (side + edge * 2.0f) - dx * edge, ey + ny * (side + edge * 2.0f) - dy * edge, 0.0f);
        Pt h3 = jx(ex - nx * (side + edge * 2.0f) - dx * edge, ey - ny * (side + edge * 2.0f) - dy * edge, 0.0f);
        C2D_DrawTriangle(t0.x, t0.y, t->route_edge, h2.x, h2.y, t->route_edge, h3.x, h3.y, t->route_edge, z);
    }

    ground_strip(0.0f, start_y, 0.0f, 0.0f, JX_ROUTE_HALF, t->route_near, t->route_far, z);
    ground_disc(0.0f, 0.0f, JX_ROUTE_HALF, t->route_far, z);
    ground_strip(0.0f, 0.0f, ex, ey, JX_ROUTE_HALF, t->route_far, t->route_far, z);
    C2D_DrawTriangle(tip.x, tip.y, t->route_far, h0.x, h0.y, t->route_far, h1.x, h1.y, t->route_far, z);
}

static float arm_half_width(RouteArmKind kind) {
    return (kind == ROUTE_ARM_NO_ENTRY) ? JX_SIDE_HALF : JX_ROAD_HALF;
}

/* The junction picture. lanes is NULL unless the route carried lane data. */
static void draw_junction_picture(const RouteStep *step, const RouteJunction *lanes, const Theme *t) {
    const float z = Z_BOT;
    RouteArm arms[ROUTE_MAX_ARMS + 1];
    int count = route_junction_arms(step, arms);
    float out_deg = 0.0f;

    for (int i = 0; i < count; i++) {
        if (arms[i].kind == ROUTE_ARM_OUT) out_deg = arms[i].angle_deg;
    }

    /* Sky, then ground from the horizon down. */
    C2D_DrawRectangle(0.0f, PIC_TOP, z, PIC_W, JX_HORIZON - PIC_TOP, t->sky_top, t->sky_top, t->sky_low, t->sky_low);
    C2D_DrawRectangle(0.0f, JX_HORIZON, z, PIC_W, PIC_BOTTOM - JX_HORIZON, t->ground_far, t->ground_far,
                      t->ground_near, t->ground_near);

    for (int i = 0; i < count; i++) {
        float a = arms[i].angle_deg * DEG_TO_RAD;
        float len = arm_length(arms[i].angle_deg, arms[i].kind == ROUTE_ARM_IN ? JX_IN_LEN : JX_ARM_LEN);
        ground_strip(0.0f, 0.0f, sinf(a) * len, cosf(a) * len, arm_half_width(arms[i].kind) + JX_EDGE,
                     t->road_edge, t->road_edge, z);
    }
    ground_disc(0.0f, 0.0f, (JX_ROAD_HALF + JX_EDGE) * 1.32f, t->road_edge, z);

    for (int i = 0; i < count; i++) {
        float a = arms[i].angle_deg * DEG_TO_RAD;
        float len = arm_length(arms[i].angle_deg, arms[i].kind == ROUTE_ARM_IN ? JX_IN_LEN : JX_ARM_LEN);
        ground_strip(0.0f, 0.0f, sinf(a) * len, cosf(a) * len, arm_half_width(arms[i].kind), t->road, t->road, z);
    }
    ground_disc(0.0f, 0.0f, JX_ROAD_HALF * 1.32f, t->road, z);

    draw_center_marks(arms, count, t, z);
    draw_crossing(t, z);
    draw_buildings(arms, count, t, z);

    draw_route_arrow(out_deg, t, z);
    if (lanes && lanes->lane_count > 0) {
        const float w = 24.0f, h = 30.0f;
        float total = (float)lanes->lane_count * w;
        draw_lane_bar(lanes, (PIC_W - total) * 0.5f, PIC_BOTTOM - h - 3.0f, w, h, t, z);
    }
}

/* Vertical gauge at the side of the junction: lit from the bottom, emptying up. */
static void draw_gauge_vertical(float distance, float range, const Theme *t) {
    const float x = 268.0f, top = 76.0f, w = 44.0f, seg_h = 8.0f, gap = 2.0f;
    int lit = navi_gauge_lit(distance, range, GAUGE_SEGMENTS);

    for (int i = 0; i < GAUGE_SEGMENTS; i++) {
        float y = top + (float)i * (seg_h + gap);
        int from_bottom = GAUGE_SEGMENTS - 1 - i;
        bool on = from_bottom < lit;
        u32 color = !on ? t->gauge_off : (from_bottom < 2 ? t->gauge_end : t->gauge_on);
        C2D_DrawRectSolid(x, y, Z_BOT, w, seg_h, color);
    }
}

/* Normal driving: the next turn, large, with the road after it and the countdown
 * gauge running along the bottom edge of the box. */
static void draw_cruise(const NaviInfo *info, const GuideInstruction *g, const Theme *t) {
    char line[96];
    char fitted[64];

    inset_cell(4.0f, 4.0f, 312.0f, 100.0f, Z_BOT, t);

    if (g->phase == GUIDE_PHASE_ARRIVED) {
        goal_flag(56.0f, 54.0f, 80.0f, t->arrow, t->arrow_edge, Z_BOT);
        text_shadow(110.0f, 22.0f, 0.86f, t->text, t->shadow, 0, "Arrived");
        text_shadow(110.0f, 58.0f, 0.56f, t->label, t->shadow, 0, "You are at the destination");
    } else if (info->nav->off_route) {
        text_shadow(160.0f, 22.0f, 0.82f, t->warn, t->shadow, C2D_AlignCenter, "Off route");
        text_shadow(160.0f, 60.0f, 0.56f, t->text, t->shadow, C2D_AlignCenter, "Recalculating...");
    } else if (g->step >= 0) {
        /* The arrow box, on the left. */
        bevel_box(8.0f, 10.0f, 92.0f, 80.0f, Z_BOT, t->panel_top, t->panel_bottom, t->button_light, t->button_dark);
        guide_icon(54.0f, 50.0f, 68.0f, g, t, Z_BOT);

        ui_text(110.0f, 7.0f, 0.38f, t->label, 0, info->japanese_labels ? "次の案内" : "NEXT TURN");
        navi_format_distance(line, sizeof(line), g->distance_m);
        text_shadow(110.0f, 16.0f, 1.0f, t->text, t->shadow, 0, line);
        text_shadow(110.0f, 44.0f, 0.6f, t->accent, t->shadow, 0, navi_guide_word(g));

        if (g->lanes_known) {
            /* Lanes only exist when the route carried them for this turn. */
            const RouteJunction *j = &info->route->steps[g->step].junction;
            float cell_w = 20.0f;
            if ((float)j->lane_count * cell_w > 186.0f) cell_w = 186.0f / (float)j->lane_count;
            draw_lane_bar(j, 110.0f, 60.0f, cell_w, 14.0f, t, Z_BOT);
        }

        navi_fit_text(fitted, sizeof(fitted), navi_step_label(info->route, g->step), 34);
        ui_text(110.0f, 80.0f, 0.5f, t->text, 0, fitted);
    }

    /* Countdown along the bottom edge: full far off, emptying to the turn. */
    float range = navi_junction_range_m(info->route, info->nav);
    int lit = navi_gauge_lit(g->distance_m, range, GAUGE_SEGMENTS);
    for (int i = 0; i < GAUGE_SEGMENTS; i++) {
        bool on = i < lit;
        C2D_DrawRectSolid(8.0f + (float)i * 25.5f, 95.0f, Z_BOT, 23.0f, 4.0f,
                          on ? t->gauge_on : t->gauge_off);
    }

    draw_trip_row(info, t);
    draw_buttons(info, t);
}

/* Nearest at the bottom, like the road ahead: the list reads upward as the car
 * goes. Highway exits get the guide-sign green. */
static void draw_highway(const NaviInfo *info, const Theme *t) {
    RouteAhead ahead[4];
    int count = route_upcoming(info->route, info->nav, ahead, 4);
    const float row_h = 25.0f;
    const float x = 4.0f, top = 4.0f;
    char tag[16], line[20], fitted[48];

    inset_cell(x, top, 312.0f, 100.0f, Z_BOT, t);

    C2D_DrawRectSolid(x + 15.0f, top + 4.0f, Z_BOT, 4.0f, 92.0f, t->label);

    for (int i = 0; i < count; i++) {
        float y = top + 100.0f - row_h * (float)(i + 1);
        const RouteAhead *a = &ahead[i];
        const RouteStep *s = &info->route->steps[a->step];
        bool exit_sign = (s->flags & ROUTE_STEP_RAMP) && route_string(info->route, s->exit_string)[0];

        if (i > 0) C2D_DrawRectSolid(x + 28.0f, y + row_h, Z_BOT, 280.0f, 1.0f, t->cell_edge);

        C2D_DrawCircleSolid(x + 17.0f, y + 12.5f, Z_BOT, 6.0f, (i == 0) ? t->accent : t->text);

        navi_step_tag(tag, sizeof(tag), info->route, a->step);
        C2D_DrawRectSolid(x + 30.0f, y + 4.0f, Z_BOT, 58.0f, 17.0f, exit_sign ? t->exit_green : t->button_bottom);
        ui_text(x + 59.0f, y + 4.0f, 0.42f, exit_sign ? t->exit_text : t->text, C2D_AlignCenter, tag);

        navi_fit_text(fitted, sizeof(fitted), navi_step_label(info->route, a->step), 21);
        ui_text(x + 92.0f, y + 4.0f, 0.5f, t->text, 0, fitted);

        navi_format_distance(line, sizeof(line), a->distance_m);
        text_shadow(x + 306.0f, y + 3.0f, 0.52f, (i == 0) ? t->accent : t->text, t->shadow, C2D_AlignRight, line);
    }

    draw_trip_row(info, t);
    draw_buttons(info, t);
}

static void draw_idle(const NaviInfo *info, const Theme *t) {
    char line[32];

    inset_cell(4.0f, 4.0f, 312.0f, 100.0f, Z_BOT, t);
    ui_text(14.0f, 7.0f, 0.38f, t->label, 0, info->japanese_labels ? "現在速度" : "SPEED");
    draw_speed(info, 12.0f, 18.0f, 180.0f, 80.0f);
    compass_dial(262.0f, 54.0f, 40.0f, info->has_heading ? info->heading_deg : 0.0f, t, Z_BOT);

    inset_cell(4.0f, 107.0f, 312.0f, 75.0f, Z_BOT, t);
    navi_format_clock(line, sizeof(line), info->clock_minutes);
    text_shadow(160.0f, 117.0f, 1.2f, t->text, t->shadow, C2D_AlignCenter, line);

    draw_buttons(info, t);
}

/* The enlarged junction: approaching a turn, the header gets an amber rule, the
 * picture takes the top, and the countdown gauge runs down the side. */
static void draw_junction(const NaviInfo *info, const GuideInstruction *g, const Theme *t) {
    const RouteStep *s = &info->route->steps[g->step];
    char line[32], fitted[64];

    bevel_box(0.0f, 0.0f, BOT_W, 45.0f, Z_BOT, t->panel_top, t->panel_bottom, t->button_light, t->button_dark);
    C2D_DrawRectSolid(0.0f, 0.0f, Z_BOT, BOT_W, 3.0f, t->warn);
    guide_icon(23.0f, 24.0f, 36.0f, g, t, Z_BOT);
    if (navi_step_has_name(info->route, g->step)) {
        text_shadow(46.0f, 4.0f, 0.46f, t->warn, t->shadow, 0, navi_guide_word(g));
        navi_fit_text(fitted, sizeof(fitted), navi_step_label(info->route, g->step), 26);
        text_shadow(46.0f, 18.0f, 0.7f, t->text, t->shadow, 0, fitted);
    } else {
        text_shadow(46.0f, 10.0f, 0.82f, t->warn, t->shadow, 0, navi_guide_word(g));
    }

    const RouteJunction *lanes = g->lanes_known ? &s->junction : NULL;
    draw_junction_picture(s, lanes, t);

    /* Distance and gauge, at the side. */
    C2D_DrawRectangle(PIC_W, PIC_TOP, Z_BOT, BOT_W - PIC_W, PIC_BOTTOM - PIC_TOP,
                      t->panel_top, t->panel_top, t->panel_bottom, t->panel_bottom);
    float range = navi_junction_range_m(info->route, info->nav);
    navi_format_distance(line, sizeof(line), g->distance_m);
    text_shadow(288.0f, 50.0f, 0.62f, t->warn, t->shadow, C2D_AlignCenter, line);
    draw_gauge_vertical(g->distance_m, range, t);

    /* What a glance still needs, under the picture. */
    C2D_DrawRectangle(0.0f, PIC_BOTTOM, Z_BOT, BOT_W, BOT_H - PIC_BOTTOM,
                      t->panel_top, t->panel_top, t->panel_bottom, t->panel_bottom);
    C2D_DrawRectSolid(0.0f, PIC_BOTTOM, Z_BOT, BOT_W, 1.0f, t->button_light);

    char eta[12], left[20];
    navi_format_eta(eta, sizeof(eta), info->clock_minutes, info->nav->remaining_s);
    navi_format_distance(left, sizeof(left), info->nav->remaining_m);

    snprintf(line, sizeof(line), "ETA %s", eta);
    text_shadow(8.0f, 214.0f, 0.5f, t->text, t->shadow, 0, line);
    text_shadow(160.0f, 214.0f, 0.5f, t->text, t->shadow, C2D_AlignCenter, left);
    draw_speed(info, 232.0f, 208.0f, 84.0f, 28.0f);
}

void navi_retro_draw_bottom(const NaviInfo *info) {
    Theme t = theme_for(info->night);

    draw_base(&t);

    NaviPanel panel = navi_panel_for(info, g_closed_step);
    if (panel == NAVI_PANEL_IDLE) {
        draw_idle(info, &t);
        return;
    }

    GuideInstruction g;
    nav_guidance_get(info->route, info->nav, &g);
    switch (panel) {
        case NAVI_PANEL_JUNCTION: draw_junction(info, &g, &t); break;
        case NAVI_PANEL_HIGHWAY:  draw_highway(info, &t);      break;
        default:                  draw_cruise(info, &g, &t);   break;
    }
}
