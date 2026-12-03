#ifndef SPEEDO_RENDER_H
#define SPEEDO_RENDER_H

/*
 * Shared interface: the one speedometer renderer, used by the Speedo screen,
 * and the Japanese navigation panel.
 *
 * km/h only. A view that isn't valid is drawn as an invalid state (dashes and a
 * "NO GPS" style label), never as 0.
 */

#include <stdbool.h>
#include "speedo.h"

typedef struct {
    bool         valid;        /* false: no fix, stale or lost. Never show a number */
    int          speed_kmh;    /* rounded, only meaningful when valid */
    SpeedoSignal signal;
    float        accuracy_m;   /* GPS_UNKNOWN when the source gives none */
    bool         connected;    /* phone link is up, even if the fix is old */
    int          heading_deg;  /* 0-359, or -1 when unknown */
    int          max_kmh;
    int          avg_kmh;      /* average while moving */
    double       distance_km;
    unsigned     elapsed_s;
} SpeedoView;

typedef enum {
    SPEEDO_LAYOUT_TOP = 0,     /* 400x240 top screen, speed dominant */
    SPEEDO_LAYOUT_BOTTOM,      /* 320x240 bottom screen, speed dominant */
    SPEEDO_LAYOUT_COMPACT      /* small readout inside another screen */
} SpeedoLayout;

typedef struct {
    bool show_accuracy;
    bool show_connection;
    bool show_trip;            /* max, average, distance, time */
} SpeedoRenderOptions;

/* Pure: no 3DS dependencies, so it's tested on a PC. */
void speedo_view_from(const Speedo *s, bool connected, SpeedoView *out);

/* Draws with citro2d into the current scene, inside the given rectangle.
 * Fills the rectangle with black first. opt may be NULL for defaults. */
void speedo_render_draw(const SpeedoView *view, SpeedoLayout layout,
                        float x, float y, float w, float h,
                        const SpeedoRenderOptions *opt);

#endif /* SPEEDO_RENDER_H */
