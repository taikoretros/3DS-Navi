#ifndef SPEEDO_H
#define SPEEDO_H

/*
 * speedo.h  --  GPS trip computer: filtered speed, heading and trip statistics.
 *
 * Pure logic with no libctru dependency; see SPEEDOMETER.md for the filter
 * design and tests/host/test_speedo.c for the simulated-drive test.
 *
 * GPS speed is an estimate. It is not a certified or safety-critical vehicle
 * speed measurement.
 */

#include <stdbool.h>
#include <stdint.h>
#include "gps_parse.h"

#define SPEEDO_WINDOW 8

typedef enum {
    SPEEDO_SIGNAL_NONE = 0,   /* nothing received yet              */
    SPEEDO_SIGNAL_OK,         /* fixes are arriving                */
    SPEEDO_SIGNAL_STALE,      /* last fix is too old to display    */
    SPEEDO_SIGNAL_LOST        /* no fix for long enough to give up */
} SpeedoSignal;

typedef enum {
    SPEEDO_SOURCE_NONE = 0,
    SPEEDO_SOURCE_REPORTED,   /* receiver's Doppler velocity       */
    SPEEDO_SOURCE_DERIVED     /* computed from successive positions */
} SpeedoSource;

typedef enum {
    SPEEDO_QUALITY_UNKNOWN = 0,
    SPEEDO_QUALITY_POOR,
    SPEEDO_QUALITY_FAIR,
    SPEEDO_QUALITY_GOOD
} SpeedoQuality;

/* Smoothing levels for speedo_set_smoothing(). */
#define SPEEDO_SMOOTHING_OFF     0   /* show each fix's reported speed as it is */
#define SPEEDO_SMOOTHING_LIGHT   1
#define SPEEDO_SMOOTHING_STRONG  2
#define SPEEDO_SMOOTHING_DEFAULT SPEEDO_SMOOTHING_LIGHT

typedef struct {
    uint64_t t_ms;
    double   lat;
    double   lon;
} SpeedoPoint;

typedef struct {
    /* Latest display values */
    float         speed_mps;      /* filtered; 0 when stopped           */
    float         heading_deg;    /* valid when has_heading             */
    bool          has_heading;
    float         accuracy_m;     /* GPS_UNKNOWN if the source has none */
    SpeedoSignal  signal;
    SpeedoSource  source;
    SpeedoQuality quality;
    bool          moving;
    int           smoothing;      /* SPEEDO_SMOOTHING_*, see speedo_set_smoothing */

    /* Trip statistics */
    float         max_speed_mps;
    double        distance_m;
    uint64_t      moving_ms;
    uint64_t      elapsed_ms;

    /* Diagnostics */
    uint32_t      fixes_used;
    uint32_t      fixes_rejected;

    /* Filter state, not for display */
    SpeedoPoint   window[SPEEDO_WINDOW];
    int           window_count;
    SpeedoPoint   anchor;
    SpeedoPoint   last;
    bool          has_last;
    float         last_raw_mps;
    float         prev_filtered_mps;
    float         last_good_mps;
    uint32_t      last_seq;
    uint64_t      trip_start_ms;
    uint64_t      last_fix_ms;
    int           pending_rejects;
} Speedo;

void speedo_init(Speedo *s);

/* Sets how much the displayed speed is smoothed: SPEEDO_SMOOTHING_OFF,
 * _LIGHT (default) or _STRONG. Other values are clamped. Applies from the next
 * fix on. Light reaches within 2 km/h of a 30 km/h step in two fixes, strong in
 * four (at 1 Hz). */
void speedo_set_smoothing(Speedo *s, int level);

/* Clears the trip statistics but keeps the current signal state. */
void speedo_reset_trip(Speedo *s);

/* Feed each new GPS fix. Fixes with an unchanged seq are ignored. */
void speedo_feed(Speedo *s, const GpsFix *fix);

/* Call regularly (once a frame is fine) to age the signal and journey time. */
void speedo_tick(Speedo *s, uint64_t now_ms);

/* Average speed while moving, in m/s. Zero until the trip has moved. */
float speedo_average_moving_mps(const Speedo *s);

/* Compass point for a heading: "N", "NE", ... */
const char *speedo_cardinal(float heading_deg);

float speedo_mps_to_kmh(float mps);
float speedo_mps_to_mph(float mps);

/* Great-circle distance in metres. */
double speedo_distance_m(double lat1, double lon1, double lat2, double lon2);

/* Initial bearing from point 1 to point 2, 0-360 degrees. */
float speedo_bearing_deg(double lat1, double lon1, double lat2, double lon2);

#endif /* SPEEDO_H */
