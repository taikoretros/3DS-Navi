#ifndef NAVI_RETRO_H
#define NAVI_RETRO_H

/*
 * navi_retro.h  --  Screens for the "Retro JP" navigation style. One glance gives
 * the next turn, how far off it is, and when you'll arrive. Within about 300 m of
 * a turn (600 m on a fast road) the bottom screen becomes an enlarged junction view
 * with a countdown gauge.
 *
 * Everything the screens decide comes from nav_guidance.h (GuideInstruction and
 * events), so the banner, the panels and the voice agree. Speeds are km/h only.
 * NaviInfo.use_mph is still filled in by main.c but nothing here reads it.
 *
 * Drawing goes through citro2d, on the current scene, after map_birdseye_render +
 * C2D_Prepare.
 */

#include <stdbool.h>
#include <stddef.h>
#include "nav_guidance.h"
#include "route.h"
#include "voice.h"

/* What the bottom screen is showing */
typedef enum {
    NAVI_PANEL_IDLE = 0,    /* no route: speed, heading, clock */
    NAVI_PANEL_CRUISE,      /* next turn, large */
    NAVI_PANEL_HIGHWAY,     /* list of what's coming, nearest at the bottom */
    NAVI_PANEL_JUNCTION     /* enlarged junction, approaching */
} NaviPanel;

typedef enum {
    NAVI_ACTION_NONE = 0,
    NAVI_ACTION_FLAT_VIEW,  /* back to the plain map */
    NAVI_ACTION_ZOOM_OUT,
    NAVI_ACTION_ZOOM_IN,
    NAVI_ACTION_DAY_NIGHT,
    NAVI_ACTION_NAVIGATE,   /* no route yet: ask where to */
    NAVI_ACTION_END_ROUTE,
    NAVI_ACTION_MENU,       /* settings */
    NAVI_ACTION_MARK,       /* hazard here */
} NaviAction;

/* Everything the screens need. route and nav are NULL with no active route. */
typedef struct {
    const Route    *route;
    const NavState *nav;
    double lat;
    float  speed_mps;
    bool   has_speed;
    float  heading_deg;
    bool   has_heading;
    int    zoom;
    bool   use_mph;         /* ignored: km/h only. Kept so main.c still compiles. */
    bool   night;
    bool   japanese_labels; /* Japanese labels, and Japanese spoken-style banner text */
    int    clock_minutes;   /* minutes since midnight, or -1 if unknown */
} NaviInfo;

/* Pure --------------------------------------------------------------------- */

/* Which panel to show. closed_step is a step whose junction view the driver has
 * tapped away, or -1. */
NaviPanel navi_panel_for(const NaviInfo *info, int closed_step);

/* The next step the driver has to act on and how far off it is. Returns -1 if
 * none, and then *distance_m is 0. */
int navi_next_turn(const NaviInfo *info, float *distance_m);

/* How far before a turn its enlarged view appears. Longer on a fast road. Same
 * values as the APPROACH phase in nav_guidance.c. */
float navi_junction_range_m(const Route *route, const NavState *nav);

/* Countdown gauge: how many of `segments` are still lit. All of them at full
 * range, none at the junction, and at least one until the car is there. */
int navi_gauge_lit(float distance_m, float range_m, int segments);

/* "300 m", "1.2 km". Distances are rounded the way the units did: to 50 m further
 * out, 10 m close in, so the number doesn't flicker. */
void navi_format_distance(char *out, size_t size, float metres);

/* "--" until a speed is known. km/h. */
void navi_format_speed(char *out, size_t size, float speed_mps, bool has_speed);

/* "14:05", or "--:--" with minutes < 0. */
void navi_format_clock(char *out, size_t size, int minutes);

/* Arrival time, clock_minutes + remaining_s, wrapping past midnight. */
void navi_format_eta(char *out, size_t size, int clock_minutes, float remaining_s);

/* One or two words for what to do: "Turn left", "Keep right", "Take exit 2". */
const char *navi_turn_word(const RouteStep *step);

/* Words for what to do, from the guidance instruction. */
const char *navi_guide_word(const GuideInstruction *g);

/* Short tag for the highway list: "EXIT 14", "JCT", "RAMP", "TURN", "GOAL". */
void navi_step_tag(char *out, size_t size, const Route *route, int step);

/* The best short label for a step: street, signposted place, or road number. */
const char *navi_step_label(const Route *route, int step);

/* False when navi_step_label could only say "Unnamed road". */
bool navi_step_has_name(const Route *route, int step);

/* Copies text, cutting it with ".." to fit. Columns are half-width: a Japanese
 * character counts as two. Never splits a multi-byte character. */
void navi_fit_text(char *out, size_t size, const char *text, int columns);

/* Compass point for a heading, "N" to "NW". */
const char *navi_compass_point(float heading_deg);

/* The banner text for a milestone, from the same phrases the voice speaks. The
 * step is the manoeuvre the prompt is about. */
void navi_prompt_text(char *out, size_t size, RoutePrompt prompt, const Route *route, int step,
                      VoiceLang lang);

/* Button under a touch. The junction panel has no buttons: see navi_retro_touch. */
NaviAction navi_retro_hit_test(int touch_x, int touch_y, NaviPanel panel, bool has_route);

/* Perspective used by the junction picture. Ground x is right, y forward, with the
 * junction at the origin. Lift raises a point off the ground. */
void navi_junction_point(float x, float y, float lift, float *screen_x, float *screen_y);

/* Stateful, main thread ------------------------------------------------------ */

/* Forgets prompts and any closed junction view. Call when a route starts. */
void navi_retro_reset(void);

/* Call once per frame before drawing, with seconds since the last frame. Returns a
 * prompt the moment one fires, so the caller can sound a chime. ARRIVED and SOON
 * both return ROUTE_PROMPT_100M; REROUTED returns ROUTE_PROMPT_NONE. */
RoutePrompt navi_retro_tick(const NaviInfo *info, float dt_s);

/* Handles a touch on the bottom screen. A tap on the junction view closes it and
 * returns NAVI_ACTION_NONE. */
NaviAction navi_retro_touch(const NaviInfo *info, int touch_x, int touch_y);

/* Minutes since midnight from the console clock. */
int navi_retro_clock_minutes(void);

/* Compass, clock, next turn and street name over the bird's-eye map. Leaves the
 * bottom right corner free for the map credit. */
void navi_retro_draw_top(const NaviInfo *info);

/* The whole bottom screen. */
void navi_retro_draw_bottom(const NaviInfo *info);

#endif /* NAVI_RETRO_H */
