#ifndef SKIN_H
#define SKIN_H

/*
 * The app's look for the bottom screen and the pairing screen.
 *
 * The chrome (gradients, bevelled buttons, header bar) is drawn in code. No
 * background pictures are built in, so the backgrounds are plain colour.
 */

#include <stdbool.h>
#include <3ds.h>
#include <citro2d.h>
#include <citro3d.h>

typedef enum {
    SKIN_BG_NONE = 0,
    SKIN_BG_START,   /* main panel */
    SKIN_BG_DEST,    /* settings */
    SKIN_BG_INFO,    /* phone pairing */
} SkinBg;

typedef enum {
    SKIN_BTN_NORMAL,
    SKIN_BTN_ACTIVE,   /* on, or the selected tab */
    SKIN_BTN_PRESSED,  /* touched just now */
} SkinButtonState;

/* Makes bg the bottom background, loading it on first use and freeing the one it
 * replaces. SKIN_BG_NONE frees the picture. At most one is resident at a time. */
void skin_bg_select(SkinBg bg);

/* Draws the selected picture across the bottom screen, dimmed for text.
 * Returns false when no picture is loaded, so the caller draws its own backdrop. */
bool skin_bg_draw_bottom(void);

/* Navy gradient backdrop for a w x h area, at depth 0. */
void skin_draw_backdrop(float w, float h);

/* Translucent panel behind text. */
void skin_draw_card(float x, float y, float w, float h, float z);

/* Thin bar across the top of a w-wide screen, with a cyan rule underneath. */
void skin_draw_header(float w, float h, float z);

/* Bevelled navy button. The label colour comes from skin_button_text(). */
void skin_draw_button(float x, float y, float w, float h, SkinButtonState state, float z);
u32  skin_button_text(SkinButtonState state);


/* Icons drawn in code. (cx, cy) is the centre, s the size in pixels. */
typedef enum {
    SKIN_ICON_NONE = 0,
    SKIN_ICON_ROUTE,
    SKIN_ICON_GAUGE,
    SKIN_ICON_TARGET,
    SKIN_ICON_PHONE,
    SKIN_ICON_LIST,
} SkinIcon;

void skin_icon_route(float cx, float cy, float s, u32 col, float z);
void skin_icon_gauge(float cx, float cy, float r, u32 col, float z);
void skin_icon_target(float cx, float cy, float r, u32 col, float z);
void skin_icon_phone(float cx, float cy, float s, u32 col, float z);
void skin_icon_list(float cx, float cy, float w, u32 col, float z);
void skin_icon_warning(float cx, float cy, float s, float z);

/* Head-unit tile: bevelled button with its icon at the left. */
void skin_draw_tile(float x, float y, float w, float h, SkinButtonState st, float z, SkinIcon icon);

/* Slim vertical zoom control: "+" top, "-" bottom, level box under "+" (the caller
 * prints the number at (x + w/2, y + 24)), and a tick slider. */
void skin_draw_zoom_strip(float x, float y, float w, float h, int zoom, int zmin, int zmax);
/* +1 for a touch on "+", -1 on "-", 0 elsewhere in the strip. */
int skin_zoom_strip_hit(float x, float y, float w, float h, int px, int py);

#endif /* SKIN_H */
