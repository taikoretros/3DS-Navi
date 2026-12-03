/*
 * speedo_render.c  --  The one speedometer renderer.
 *
 * Digits are seven-segment shapes drawn from rectangles, like the rest of the
 * app's digit drawing. Only lit segments are drawn, so there are no ghost
 * segments or outlines. Layout is worked out from the rectangle it's given, so
 * the same code serves the 400x240 top screen, the 320x240 bottom screen and
 * small embedded readouts.
 *
 * speedo_view_from is pure and builds without citro2d, so the view rules are
 * tested on a PC with SPEEDO_RENDER_HOST_ONLY defined.
 */

#include "speedo_render.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define SPEED_MAX_DISPLAY 999

void speedo_view_from(const Speedo *s, bool connected, SpeedoView *out) {
    memset(out, 0, sizeof(*out));

    /* Only a fix that is still fresh counts as a reading. A stale or lost
     * signal keeps its last speed in the Speedo, but must never be shown. */
    out->valid = (s->signal == SPEEDO_SIGNAL_OK);
    out->signal = s->signal;
    out->accuracy_m = s->accuracy_m;
    out->connected = connected;
    out->heading_deg = s->has_heading ? ((int)lroundf(s->heading_deg) % 360) : -1;
    out->distance_km = s->distance_m / 1000.0;
    out->elapsed_s = (unsigned)(s->elapsed_ms / 1000ULL);

    long kmh = lroundf(speedo_mps_to_kmh(s->speed_mps));
    if (kmh < 0) kmh = 0;
    if (kmh > SPEED_MAX_DISPLAY) kmh = SPEED_MAX_DISPLAY;
    if (out->valid) out->speed_kmh = (int)kmh;

    long max = lroundf(speedo_mps_to_kmh(s->max_speed_mps));
    if (max < 0) max = 0;
    if (max > SPEED_MAX_DISPLAY) max = SPEED_MAX_DISPLAY;
    out->max_kmh = (int)max;

    double avg = (double)speedo_average_moving_mps(s) * 3.6;
    if (avg < 0.0) avg = 0.0;
    if (avg > SPEED_MAX_DISPLAY) avg = SPEED_MAX_DISPLAY;
    out->avg_kmh = (int)lround(avg);
}

#ifndef SPEEDO_RENDER_HOST_ONLY

#include <citro2d.h>
#include "ui_text.h"

/* Seven-segment layout, bit n lit: 0 top, 1 top-right, 2 bottom-right,
 * 3 bottom, 4 bottom-left, 5 top-left, 6 middle. */
static const u8 g_seven_seg[10] = {
    0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F
};
#define SEG_MIDDLE_ONLY 0x40   /* the dash shown in place of digits */

/* Depth for every rectangle this renderer draws (the black fill, bars, digit
 * segments, dashes and unit-label backing). Callers draw their own panel
 * backgrounds lower, at 0.1 to 0.5 (navi_retro's cells are at 0.50), so the readout must sit above those or they hide it. Text
 * from ui_text is drawn at 0.92, above this, so labels still show on top.
 * Callers that overlay the readout with something at 0.7 or higher must move
 * that overlay, not this constant. */
#define SPEEDO_RECT_Z  0.7f

#define DIGIT_ASPECT    0.56f  /* width / height of one digit */
#define DIGIT_SPACING   0.16f  /* gap between digits, as a fraction of width */
#define DIGIT_COUNT     3

/* Bars on the status line, from the horizontal accuracy. Same thresholds as
 * speedo.c's quality rating. */
static int bars_for_accuracy(float accuracy_m) {
    if (accuracy_m < 0.0f) return 2;
    if (accuracy_m <= 10.0f) return 4;
    if (accuracy_m <= 25.0f) return 3;
    return 1;
}

static float clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

/* Geometry for one draw. Coordinates inside are relative to the rectangle's
 * top-left corner; rect()/text() add the origin. */
typedef struct {
    float ox, oy, w, h;
    bool  trip;
    float pad, padv;          /* side and vertical margins           */
    float sb, st_scale;       /* status band height and text scale   */
    float tb;                 /* trip band height, 0 when absent     */
    float dy, dw, dh, dg, dt; /* digit row: top, size, gap, stroke   */
    float lw, l_scale;        /* unit label area and scale           */
    float ty, cw, tl, tv;     /* trip band top, cell width, scales   */
} Frame;

static void frame_init(Frame *f, float x, float y, float w, float h, bool trip) {
    memset(f, 0, sizeof(*f));
    f->ox = x;
    f->oy = y;
    f->w = w;
    f->h = h;
    f->trip = trip;

    f->pad = clampf(w * 0.03f, 2.0f, 12.0f);
    f->padv = clampf(h * 0.03f, 2.0f, 12.0f);
    f->sb = clampf(h * 0.11f, 10.0f, 26.0f);
    f->st_scale = clampf(f->sb / 52.0f, 0.25f, 0.5f);
    f->tb = trip ? clampf(h * 0.22f, 30.0f, 52.0f) : 0.0f;

    float top = f->sb + f->padv;
    float avail_h = h - top - f->tb - f->padv;
    f->lw = w * 0.18f;
    float avail_w = w - 3.0f * f->pad - f->lw;
    if (avail_h < 4.0f) avail_h = 4.0f;
    if (avail_w < 4.0f) avail_w = 4.0f;

    /* Digit width from the room across, or from the room down, whichever
     * is tighter. */
    float dw_across = avail_w / (DIGIT_COUNT + (DIGIT_COUNT - 1) * DIGIT_SPACING);
    float dw_down = avail_h * DIGIT_ASPECT;
    f->dw = (dw_across < dw_down) ? dw_across : dw_down;
    f->dh = f->dw / DIGIT_ASPECT;
    f->dg = f->dw * DIGIT_SPACING;
    f->dt = clampf(f->dh * 0.12f, 2.0f, f->dw * 0.3f);
    f->dy = top;
    f->l_scale = clampf(f->dh / 230.0f, 0.3f, 0.7f);

    f->ty = h - f->tb;
    f->cw = (w - 2.0f * f->pad) / 4.0f;
    f->tl = clampf(f->tb / 120.0f, 0.3f, 0.42f);
    f->tv = clampf(f->tb / 80.0f, 0.38f, 0.6f);
}

static u32 col_primary(void)   { return C2D_Color32f(0.0f, 1.0f, 0.4f, 1.0f); }           /* #00FF66 */
static u32 col_secondary(void) { return C2D_Color32f(0.4118f, 0.7216f, 0.5412f, 1.0f); }  /* #69B88A */
static u32 col_black(void)     { return C2D_Color32f(0.0f, 0.0f, 0.0f, 1.0f); }

static void rect(const Frame *f, float x, float y, float w, float h, u32 color) {
    C2D_DrawRectSolid(f->ox + x, f->oy + y, SPEEDO_RECT_Z, w, h, color);
}

static void text(const Frame *f, float x, float y, float scale, u32 color, u32 flags, const char *s) {
    ui_text(f->ox + x, f->oy + y, scale, color, flags, s);
}

/* Lit segments of one digit in the box (x, y, w, h). */
static void draw_segments(const Frame *f, float x, float y, float w, float h, float t,
                          int mask, u32 color) {
    float mid = y + (h - t) * 0.5f;
    float inner = (h - 3.0f * t) * 0.5f;
    float span = w - 2.0f * t;

#define ON(bit) (mask & (1 << (bit)))
    if (ON(0)) rect(f, x + t, y, span, t, color);                     /* top          */
    if (ON(1)) rect(f, x + w - t, y + t, t, inner, color);            /* top right    */
    if (ON(2)) rect(f, x + w - t, mid + t, t, inner, color);          /* bottom right */
    if (ON(3)) rect(f, x + t, y + h - t, span, t, color);             /* bottom       */
    if (ON(4)) rect(f, x, mid + t, t, inner, color);                  /* bottom left  */
    if (ON(5)) rect(f, x, y + t, t, inner, color);                    /* top left     */
    if (ON(6)) rect(f, x + t, mid, span, t, color);                   /* middle       */
#undef ON
}

static void draw_status(const Frame *f, const SpeedoView *v, const SpeedoRenderOptions *opt) {
    char buf[40];
    float ty = clampf((f->sb - 30.0f * f->st_scale) * 0.5f, 0.0f, f->sb);

    if (v->valid) {
        int lit = bars_for_accuracy(v->accuracy_m);
        float bw = (f->sb * 0.14f > 2.0f) ? f->sb * 0.14f : 2.0f;
        float gap = bw * 0.6f;
        float base = f->sb * 0.92f;   /* tallest bar reaches 0.92 - 0.84 of the band */
        for (int i = 0; i < lit; i++) {
            float bh = f->sb * (0.30f + 0.18f * (float)i);
            rect(f, f->pad + (float)i * (bw + gap), base - bh, bw, bh, col_secondary());
        }
        float tx = f->pad + 4.0f * bw + 3.0f * gap + f->pad;
        if (opt->show_accuracy && v->accuracy_m >= 0.0f) {
            snprintf(buf, sizeof(buf), "GPS \xC2\xB1%.0f m", (double)v->accuracy_m);
        } else {
            snprintf(buf, sizeof(buf), "GPS");
        }
        text(f, tx, ty, f->st_scale, col_secondary(), 0, buf);
    } else {
        /* The label names the problem in the speed's place. */
        float inv = clampf(f->st_scale * 1.4f, 0.25f, 0.7f);
        float iy = clampf((f->sb - 30.0f * inv) * 0.5f, 0.0f, f->sb);
        text(f, f->pad, iy, inv, col_primary(), 0,
             v->signal == SPEEDO_SIGNAL_STALE ? "GPS WEAK" : "NO GPS");
    }

    if (opt->show_connection) {
        text(f, f->w - f->pad, ty, f->st_scale, col_secondary(), C2D_AlignRight,
             v->connected ? "LINK OK" : "NO LINK");
    }
}

static void draw_speed(const Frame *f, const SpeedoView *v) {
    int value = v->speed_kmh;
    if (value < 0) value = 0;
    if (value > SPEED_MAX_DISPLAY) value = SPEED_MAX_DISPLAY;

    for (int i = 0; i < DIGIT_COUNT; i++) {
        float x = f->pad + (float)i * (f->dw + f->dg);
        int mask;
        if (!v->valid) {
            mask = SEG_MIDDLE_ONLY;
        } else {
            /* Digits sit in fixed slots and leading zeros are blank, so the
             * number grows to the left and nothing jumps. */
            int digit = (i == 0) ? value / 100 : (i == 1) ? (value / 10) % 10 : value % 10;
            bool blank = (i == 0 && value < 100) || (i == 1 && value < 10);
            mask = blank ? 0 : g_seven_seg[digit];
        }
        draw_segments(f, x, f->dy, f->dw, f->dh, f->dt, mask,
                      v->valid ? col_primary() : col_secondary());
    }
}

static void draw_unit(const Frame *f) {
    float ly = f->dy + f->dh - 30.0f * f->l_scale;
    if (ly < 0.0f) ly = 0.0f;
    text(f, f->w - f->pad, ly, f->l_scale, col_secondary(), C2D_AlignRight, "km/h");
}

static void draw_trip(const Frame *f, const SpeedoView *v) {
    static const char *const names[4] = { "MAX km/h", "AVG km/h", "DIST km", "TIME" };
    char values[4][24];
    unsigned secs = v->elapsed_s;

    snprintf(values[0], sizeof(values[0]), "%d", v->max_kmh);
    if (v->avg_kmh > 0) snprintf(values[1], sizeof(values[1]), "%d", v->avg_kmh);
    else snprintf(values[1], sizeof(values[1]), "--");
    snprintf(values[2], sizeof(values[2]), "%.1f", v->distance_km);
    snprintf(values[3], sizeof(values[3]), "%u:%02u:%02u", secs / 3600u, (secs / 60u) % 60u, secs % 60u);

    for (int i = 0; i < 4; i++) {
        float x = f->pad + (float)i * f->cw;
        text(f, x, f->ty + f->tb * 0.12f, f->tl, col_secondary(), 0, names[i]);
        text(f, x, f->ty + f->tb * 0.48f, f->tv, col_secondary(), 0, values[i]);
    }
}

void speedo_render_draw(const SpeedoView *view, SpeedoLayout layout,
                        float x, float y, float w, float h,
                        const SpeedoRenderOptions *opt) {
    static const SpeedoRenderOptions defaults = { true, false, false };
    if (!opt) opt = &defaults;

    /* The compact readout has no room for a trip band. */
    bool trip = opt->show_trip && layout != SPEEDO_LAYOUT_COMPACT;

    Frame f;
    frame_init(&f, x, y, w, h, trip);

    C2D_DrawRectSolid(x, y, SPEEDO_RECT_Z, w, h, col_black());
    draw_status(&f, view, opt);
    draw_speed(&f, view);
    draw_unit(&f);
    if (trip) draw_trip(&f, view);
}

#endif /* !SPEEDO_RENDER_HOST_ONLY */
