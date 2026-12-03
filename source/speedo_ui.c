#include "speedo_ui.h"
#include "speedo_render.h"
#include "ui_text.h"

#include <citro2d.h>
#include <stdio.h>

#define TOP_W 400.0f
#define TOP_H 240.0f
#define TOP_SPEED_H 222.0f    /* the renderer's area; the disclaimer sits below */
#define BOTTOM_W 320.0f
#define BOTTOM_SPEED_H 168.0f /* the renderer's area; the source line and buttons sit below */

/* Button row on the bottom screen */
#define BTN_Y 184
#define BTN_H 46
#define BTN_W 96
#define BTN_GAP 6
#define BTN_X(i) (10 + (i) * (BTN_W + BTN_GAP))

#define BTN_COUNT 3
static const char *const g_btn_labels[BTN_COUNT] = { "Back", "Smooth", "Reset" };

static u32 col_secondary(void) { return C2D_Color32f(0.4118f, 0.7216f, 0.5412f, 1.0f); }  /* #69B88A */

/* The phone link counts as up while fixes are still arriving. */
static bool link_up(const Speedo *s) {
    return s->signal == SPEEDO_SIGNAL_OK || s->signal == SPEEDO_SIGNAL_STALE;
}

static const char *smoothing_name(int level) {
    switch (level) {
        case SPEEDO_SMOOTHING_OFF:    return "off";
        case SPEEDO_SMOOTHING_STRONG: return "strong";
        default:                      return "light";
    }
}

void speedo_ui_draw_top(const Speedo *s, bool use_mph) {
    (void)use_mph;
    SpeedoView view;
    SpeedoRenderOptions opt = { true, true, true };

    C2D_DrawRectSolid(0.0f, 0.0f, 0.0f, TOP_W, TOP_H, C2D_Color32f(0.0f, 0.0f, 0.0f, 1.0f));
    speedo_view_from(s, link_up(s), &view);
    speedo_render_draw(&view, SPEEDO_LAYOUT_TOP, 0.0f, 0.0f, TOP_W, TOP_SPEED_H, &opt);

    ui_text(TOP_W * 0.5f, 226.0f, 0.38f, col_secondary(), C2D_AlignCenter,
            "GPS estimate. Not a certified speed measurement.");
}

void speedo_ui_draw_bottom(const Speedo *s, bool use_mph, bool gps_live, const char *source_name) {
    (void)use_mph;
    SpeedoView view;
    SpeedoRenderOptions opt = { true, true, true };
    char line[96];

    C2D_DrawRectSolid(0.0f, 0.0f, 0.0f, BOTTOM_W, 240.0f, C2D_Color32f(0.0f, 0.0f, 0.0f, 1.0f));
    speedo_view_from(s, gps_live, &view);
    speedo_render_draw(&view, SPEEDO_LAYOUT_BOTTOM, 0.0f, 0.0f, BOTTOM_W, BOTTOM_SPEED_H, &opt);

    snprintf(line, sizeof(line), "%s  |  Smoothing %s", source_name, smoothing_name(s->smoothing));
    ui_text(BOTTOM_W * 0.5f, 172.0f, 0.36f, col_secondary(), C2D_AlignCenter, line);

    for (int i = 0; i < BTN_COUNT; i++) {
        C2D_DrawRectSolid((float)BTN_X(i), (float)BTN_Y, 0.2f, (float)BTN_W, (float)BTN_H,
                          C2D_Color32f(0.17f, 0.22f, 0.29f, 1.0f));
        C2D_DrawRectSolid((float)BTN_X(i), (float)BTN_Y, 0.3f, (float)BTN_W, 5.0f,
                          C2D_Color32f(0.56f, 0.72f, 0.86f, 1.0f));
        ui_text((float)BTN_X(i) + (float)BTN_W * 0.5f, (float)BTN_Y + 16.0f, 0.5f,
                C2D_Color32f(0.93f, 0.96f, 0.99f, 1.0f), C2D_AlignCenter, g_btn_labels[i]);
    }
}

SpeedoAction speedo_ui_hit_test(int touch_x, int touch_y) {
    static const SpeedoAction actions[BTN_COUNT] = {
        SPEEDO_ACTION_BACK, SPEEDO_ACTION_SMOOTHING, SPEEDO_ACTION_RESET
    };

    if (touch_y < BTN_Y || touch_y >= BTN_Y + BTN_H) return SPEEDO_ACTION_NONE;
    for (int i = 0; i < BTN_COUNT; i++) {
        if (touch_x >= BTN_X(i) && touch_x < BTN_X(i) + BTN_W) return actions[i];
    }
    return SPEEDO_ACTION_NONE;
}
