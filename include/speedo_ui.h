#ifndef SPEEDO_UI_H
#define SPEEDO_UI_H

/*
 * speedo_ui.h  --  Standalone speedometer screens.
 *
 * Nothing here touches the map, so tile loading and map rendering stay idle
 * while this screen is open.
 */

#include <stdbool.h>
#include <3ds.h>
#include "speedo.h"

typedef enum {
    SPEEDO_ACTION_NONE = 0,
    SPEEDO_ACTION_BACK,
    SPEEDO_ACTION_UNITS,       /* obsolete: km/h only, never returned any more */
    SPEEDO_ACTION_RESET,
    SPEEDO_ACTION_SMOOTHING    /* cycles speedo_set_smoothing levels */
} SpeedoAction;

/* Top screen: speed, signal and trip figures. use_mph is ignored: km/h only.
 * Text goes through text_buf, which the caller clears each frame. */
void speedo_ui_draw_top(const Speedo *s, bool use_mph);

/* Bottom screen: speed, trip figures and buttons. use_mph is ignored. gps_live
 * is whether the phone link is up. Text goes through text_buf, which the caller
 * clears each frame. */
void speedo_ui_draw_bottom(const Speedo *s, bool use_mph, bool gps_live, const char *source_name);

SpeedoAction speedo_ui_hit_test(int touch_x, int touch_y);

#endif /* SPEEDO_UI_H */
