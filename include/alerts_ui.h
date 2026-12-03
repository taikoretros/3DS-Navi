#ifndef ALERTS_UI_H
#define ALERTS_UI_H

/*
 * alerts_ui.h  --  The 3DS side of road alerts.
 *
 * Drawing, which takes a result from alerts.c and touches nothing else, and the
 * running of the feature: packs, marks, beeps and the background download.
 */

#include <stdbool.h>
#include <stdint.h>
#include "alerts.h"

/* Icons for what's coming up, in screen coordinates, so they stay upright when
 * the map turns. Call with the view reset, and pass the angle the map was turned
 * by: the heading in heading-up mode, otherwise 0. Hidden below zoom 12. */
void alerts_ui_draw_icons(const AlertsResult *r, double center_lat, double center_lon, int zoom,
                          float rotation_deg, int screen_w, int screen_h);

/* The warning banner, 236 x 42, with its top left corner at (x, y). Nothing is
 * drawn unless an alert is active. */
void alerts_ui_draw_banner(const AlertsResult *r, bool use_mph, float x, float y);

/* Current speed limit as a road sign, flashing when over it. Nothing is drawn
 * while the limit is unknown. */
void alerts_ui_draw_limit_sign(const AlertsResult *r, bool use_mph, float cx, float cy, float radius);

/* Limit and next alert in one small box, for a bottom panel. At least 120 x 36. */
void alerts_ui_draw_compact(const AlertsResult *r, bool use_mph, float x, float y, float w, float h);

/* A button to mark a hazard here. 60 x 36. */
void alerts_ui_draw_mark_button(float x, float y, bool just_saved);
bool alerts_ui_mark_button_hit(float x, float y, int touch_x, int touch_y);

#ifdef __3DS__

typedef enum {
    ALERTS_FETCH_IDLE = 0,
    ALERTS_FETCH_BUSY,
    ALERTS_FETCH_DONE,
    ALERTS_FETCH_FAILED
} AlertsFetchState;

/* Opens alerts.bin and the on-device area if present, loads marks and starts
 * sound. A missing or damaged pack just means no alerts from it. */
void alerts_app_init(void);
void alerts_app_exit(void);

/* Call for each new fix, after speedo_feed and nav_on_fix. route and nav may be
 * NULL. Beeps by itself. Also starts a background fetch when this area needs one
 * and automatic updates are on. */
void alerts_app_on_fix(const AlertsInput *in, const Route *route, const NavState *nav);

/* Call once a frame on the main thread. Swaps in a finished download. Returns the
 * state, reporting DONE or FAILED once. */
AlertsFetchState alerts_app_tick(uint64_t now_ms);

const AlertsResult *alerts_app_result(void);
AlertsEngine *alerts_app_engine(void);

/* Saves a hazard mark at a position. */
bool alerts_app_mark(double lat, double lon, float heading_deg, bool has_heading);

/* Removes marks near a position, for one made by mistake. Returns how many. */
int alerts_app_unmark(double lat, double lon);

/* Fetches now, around a place or along a route. False if one is already running,
 * or there's no network. */
bool alerts_app_fetch_area(double lat, double lon, float radius_km);
bool alerts_app_fetch_route(const Route *route, float progress_m);

/* Automatic background updates. Off means only explicit fetches go out. */
void alerts_app_set_auto_update(bool enabled);

/* Short line for settings, such as "Alerts: 214 points" or "No alert data yet". */
const char *alerts_app_status(void);

#endif /* __3DS__ */

#endif /* ALERTS_UI_H */
