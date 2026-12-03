/*
 * speedo.c  --  GPS trip computer.
 *
 * Speed comes from the receiver's reported velocity whenever it has one.
 * Doppler velocity is an order of magnitude less noisy than differencing
 * positions, so differencing is only the fallback for sources that send
 * coordinates alone. SPEEDOMETER.md has the reasoning and measured results.
 */

#include "speedo.h"

#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define EARTH_RADIUS_M        6371008.8
#define DEG_TO_RAD            (M_PI / 180.0)

/* Signal ageing */
#define STALE_AFTER_MS        3000
#define LOST_AFTER_MS         10000

/* Plausibility limits. Generous, since this also has to work on a train. */
#define MAX_PLAUSIBLE_MPS     110.0f   /* ~400 km/h */
#define MAX_PLAUSIBLE_ACCEL   14.0f    /* ~1.4 g    */
#define UNKNOWN_ACCURACY_M    15.0f
#define REJECTS_BEFORE_RELOCK 2

/* Adaptive filter: heavy smoothing while the reading only differs by noise,
 * blending to light smoothing as the difference grows, so the display settles
 * without lagging behind braking. The blend works on the size of the error and
 * not the step between fixes, so it behaves the same at 1 Hz and 5 Hz. */
#define FILTER_TAU_STEADY_S   1.2f
#define FILTER_TAU_CHANGE_S   0.35f
#define FILTER_BLEND_FROM_MPS 0.5f
#define FILTER_BLEND_TO_MPS   1.5f

/* Strong smoothing: slower at steady speed and for moderate changes, but a
 * 30 km/h step still gets within 2 km/h of its new value in four fixes. */
#define STRONG_TAU_STEADY_S   2.5f
#define STRONG_TAU_CHANGE_S   1.0f

/* Stationary gate. GPS never reports exactly zero. */
#define MOVING_START_MPS      1.0f
#define MOVING_STOP_MPS       0.5f
#define ZERO_SNAP_MPS         0.5f

/* Position differencing */
#define DERIVED_BASELINE_MS   3000
#define DERIVED_MIN_MOVE_M    5.0

/* A dropout up to this long is bridged by the straight line across the gap. */
#define MAX_BRIDGED_GAP_MS    60000
#define GAP_MS                5000

/* Reported heading is meaningless at walking pace and below. */
#define HEADING_MIN_MPS       1.5f
#define HEADING_DERIVED_MIN_M 8.0

#define QUALITY_GOOD_M        10.0f
#define QUALITY_FAIR_M        25.0f
#define MAX_RECORD_ACCURACY_M 30.0f

double speedo_distance_m(double lat1, double lon1, double lat2, double lon2) {
    double p1 = lat1 * DEG_TO_RAD;
    double p2 = lat2 * DEG_TO_RAD;
    double dp = (lat2 - lat1) * DEG_TO_RAD;
    double dl = (lon2 - lon1) * DEG_TO_RAD;
    double sp = sin(dp * 0.5);
    double sl = sin(dl * 0.5);
    double a = sp * sp + cos(p1) * cos(p2) * sl * sl;
    return 2.0 * EARTH_RADIUS_M * atan2(sqrt(a), sqrt(1.0 - a));
}

float speedo_bearing_deg(double lat1, double lon1, double lat2, double lon2) {
    double p1 = lat1 * DEG_TO_RAD;
    double p2 = lat2 * DEG_TO_RAD;
    double dl = (lon2 - lon1) * DEG_TO_RAD;
    double y = sin(dl) * cos(p2);
    double x = cos(p1) * sin(p2) - sin(p1) * cos(p2) * cos(dl);
    double deg = atan2(y, x) / DEG_TO_RAD;
    if (deg < 0.0) deg += 360.0;
    return (float)deg;
}

float speedo_mps_to_kmh(float mps) { return mps * 3.6f; }
float speedo_mps_to_mph(float mps) { return mps * 2.2369363f; }

const char *speedo_cardinal(float heading_deg) {
    static const char *const names[8] = { "N", "NE", "E", "SE", "S", "SW", "W", "NW" };
    float h = fmodf(heading_deg, 360.0f);
    if (h < 0.0f) h += 360.0f;
    return names[(int)((h + 22.5f) / 45.0f) % 8];
}

float speedo_average_moving_mps(const Speedo *s) {
    if (s->moving_ms == 0) return 0.0f;
    return (float)(s->distance_m / ((double)s->moving_ms / 1000.0));
}

void speedo_init(Speedo *s) {
    memset(s, 0, sizeof(*s));
    s->accuracy_m = GPS_UNKNOWN;
    s->smoothing = SPEEDO_SMOOTHING_DEFAULT;
}

void speedo_set_smoothing(Speedo *s, int level) {
    if (level < SPEEDO_SMOOTHING_OFF) level = SPEEDO_SMOOTHING_OFF;
    if (level > SPEEDO_SMOOTHING_STRONG) level = SPEEDO_SMOOTHING_STRONG;
    s->smoothing = level;
}

void speedo_reset_trip(Speedo *s) {
    s->max_speed_mps = 0.0f;
    s->distance_m = 0.0;
    s->moving_ms = 0;
    s->elapsed_ms = 0;
    s->fixes_used = 0;
    s->fixes_rejected = 0;
    s->trip_start_ms = s->last_fix_ms;
    s->anchor = s->last;
}

static SpeedoQuality quality_from_accuracy(float accuracy_m) {
    if (accuracy_m < 0.0f) return SPEEDO_QUALITY_UNKNOWN;
    if (accuracy_m <= QUALITY_GOOD_M) return SPEEDO_QUALITY_GOOD;
    if (accuracy_m <= QUALITY_FAIR_M) return SPEEDO_QUALITY_FAIR;
    return SPEEDO_QUALITY_POOR;
}

static float accuracy_or_default(float accuracy_m) {
    return (accuracy_m >= 0.0f) ? accuracy_m : UNKNOWN_ACCURACY_M;
}

static void window_clear(Speedo *s) {
    s->window_count = 0;
}

static void window_push(Speedo *s, const SpeedoPoint *p) {
    if (s->window_count == SPEEDO_WINDOW) {
        memmove(&s->window[0], &s->window[1], sizeof(s->window[0]) * (SPEEDO_WINDOW - 1));
        s->window_count--;
    }
    s->window[s->window_count++] = *p;
}

/* Speed from the oldest position at least DERIVED_BASELINE_MS back. A longer
 * baseline divides the position noise by a larger time, trading a little
 * latency for a usable reading. Returns a negative value until the window is
 * long enough. */
static float derived_speed_mps(const Speedo *s, const SpeedoPoint *cur, float accuracy_m) {
    const SpeedoPoint *base = NULL;
    for (int i = s->window_count - 1; i >= 0; i--) {
        if (cur->t_ms - s->window[i].t_ms >= DERIVED_BASELINE_MS) {
            base = &s->window[i];
            break;
        }
    }
    if (!base) return -1.0f;

    double moved = speedo_distance_m(base->lat, base->lon, cur->lat, cur->lon);
    double floor_m = (accuracy_m > DERIVED_MIN_MOVE_M) ? accuracy_m : DERIVED_MIN_MOVE_M;
    if (moved < floor_m) return 0.0f;
    return (float)(moved / ((double)(cur->t_ms - base->t_ms) / 1000.0));
}

static float blend_angle(float from, float to, float alpha) {
    float diff = fmodf(to - from + 540.0f, 360.0f) - 180.0f;
    float out = from + diff * alpha;
    if (out < 0.0f) out += 360.0f;
    if (out >= 360.0f) out -= 360.0f;
    return out;
}

static void update_heading(Speedo *s, const GpsFix *fix, const SpeedoPoint *cur, float alpha) {
    if (fix->heading_deg >= 0.0f && s->speed_mps >= HEADING_MIN_MPS) {
        s->heading_deg = s->has_heading ? blend_angle(s->heading_deg, fix->heading_deg, alpha)
                                        : fix->heading_deg;
        s->has_heading = true;
        return;
    }

    /* No usable reported course: use the direction across the window. */
    if (s->window_count == 0 || s->speed_mps < HEADING_MIN_MPS) return;
    const SpeedoPoint *base = &s->window[0];
    if (speedo_distance_m(base->lat, base->lon, cur->lat, cur->lon) < HEADING_DERIVED_MIN_M) return;

    float bearing = speedo_bearing_deg(base->lat, base->lon, cur->lat, cur->lon);
    s->heading_deg = s->has_heading ? blend_angle(s->heading_deg, bearing, alpha) : bearing;
    s->has_heading = true;
}

/* Rejects teleporting positions and impossible accelerations. A real change
 * looks identical to a single bad sample at first, so after a couple of
 * rejections in a row the new data is believed. */
static bool sample_is_plausible(Speedo *s, const SpeedoPoint *cur, float raw_mps,
                                float accuracy_m, float dt) {
    bool ok = true;

    double moved = speedo_distance_m(s->last.lat, s->last.lon, cur->lat, cur->lon);
    double allowed = (double)(MAX_PLAUSIBLE_MPS * dt) + 2.0 * (double)accuracy_m;
    if (moved > allowed) ok = false;

    if (raw_mps >= 0.0f && dt < (float)GAP_MS / 1000.0f) {
        if (fabsf(raw_mps - s->last_raw_mps) / dt > MAX_PLAUSIBLE_ACCEL) ok = false;
    }

    if (ok) {
        s->pending_rejects = 0;
        return true;
    }
    if (++s->pending_rejects > REJECTS_BEFORE_RELOCK) {
        s->pending_rejects = 0;
        window_clear(s);
        return true;
    }
    return false;
}

static float filter_time_constant(float error_mps, int level) {
    float steady = FILTER_TAU_STEADY_S, change = FILTER_TAU_CHANGE_S;
    if (level >= SPEEDO_SMOOTHING_STRONG) {
        steady = STRONG_TAU_STEADY_S;
        change = STRONG_TAU_CHANGE_S;
    }
    float t = (fabsf(error_mps) - FILTER_BLEND_FROM_MPS) /
              (FILTER_BLEND_TO_MPS - FILTER_BLEND_FROM_MPS);
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;
    return steady + (change - steady) * t;
}

static void add_distance(Speedo *s, const SpeedoPoint *cur, float accuracy_m,
                         float raw_mps, float dt, bool reported) {
    /* Ignoring everything while stopped is what keeps a parked car's position
     * drift from building up into phantom distance. */
    if (!s->moving) {
        s->anchor = *cur;
        return;
    }

    if (reported) {
        /* Integrating Doppler speed avoids summing position noise. */
        s->distance_m += 0.5 * ((double)s->last_good_mps + (double)raw_mps) * (double)dt;
        s->anchor = *cur;
        return;
    }

    double moved = speedo_distance_m(s->anchor.lat, s->anchor.lon, cur->lat, cur->lon);
    double gate = (accuracy_m > DERIVED_MIN_MOVE_M) ? accuracy_m : DERIVED_MIN_MOVE_M;
    if (moved >= gate) {
        s->distance_m += moved;
        s->anchor = *cur;
    }
}

void speedo_feed(Speedo *s, const GpsFix *fix) {
    if (!fix) return;
    if (s->has_last && fix->seq == s->last_seq) return;
    s->last_seq = fix->seq;

    SpeedoPoint cur = { fix->rx_ms, fix->lat, fix->lon };
    float accuracy = accuracy_or_default(fix->accuracy_m);

    s->accuracy_m = fix->accuracy_m;
    s->quality = quality_from_accuracy(fix->accuracy_m);
    s->signal = SPEEDO_SIGNAL_OK;
    s->last_fix_ms = fix->rx_ms;

    if (!s->has_last) {
        s->has_last = true;
        s->last = cur;
        s->anchor = cur;
        s->trip_start_ms = fix->rx_ms;
        s->last_raw_mps = (fix->speed_mps >= 0.0f) ? fix->speed_mps : 0.0f;
        window_push(s, &cur);
        s->fixes_used++;
        return;
    }

    if (fix->rx_ms <= s->last.t_ms) return;
    uint64_t gap_ms = fix->rx_ms - s->last.t_ms;
    float dt = (float)gap_ms / 1000.0f;

    bool reported = fix->speed_mps >= 0.0f;
    float raw = reported ? fix->speed_mps : -1.0f;

    if (!sample_is_plausible(s, &cur, raw, accuracy, dt)) {
        s->fixes_rejected++;
        return;
    }

    if (gap_ms >= GAP_MS) {
        /* Came back from a dropout. Credit the straight line across the gap
         * if it is believable, and restart the short-term filters. */
        double across = speedo_distance_m(s->last.lat, s->last.lon, cur.lat, cur.lon);
        if (gap_ms <= MAX_BRIDGED_GAP_MS && s->moving) {
            s->distance_m += across;
            s->moving_ms += gap_ms;
        }
        s->anchor = cur;
        window_clear(s);
        s->speed_mps = reported ? raw : (float)(across / (double)dt);
        s->last_good_mps = s->speed_mps;
        s->last_raw_mps = reported ? raw : 0.0f;
        s->last = cur;
        window_push(s, &cur);
        s->fixes_used++;
        return;
    }

    if (!reported) raw = derived_speed_mps(s, &cur, accuracy);
    window_push(s, &cur);
    s->source = reported ? SPEEDO_SOURCE_REPORTED : SPEEDO_SOURCE_DERIVED;

    if (raw >= 0.0f) {
        float alpha = (s->smoothing == SPEEDO_SMOOTHING_OFF)
                          ? 1.0f
                          : 1.0f - expf(-dt / filter_time_constant(raw - s->speed_mps, s->smoothing));

        s->prev_filtered_mps = s->speed_mps;
        s->speed_mps += (raw - s->speed_mps) * alpha;
        if (s->speed_mps < ZERO_SNAP_MPS && raw < ZERO_SNAP_MPS) s->speed_mps = 0.0f;

        if (s->moving) {
            if (s->speed_mps < MOVING_STOP_MPS) s->moving = false;
        } else if (s->speed_mps > MOVING_START_MPS) {
            s->moving = true;
        }

        update_heading(s, fix, &cur, alpha);

        /* min() of two consecutive values, so one filter excursion can't set
         * the record. */
        if (fix->accuracy_m <= MAX_RECORD_ACCURACY_M) {
            float sustained = (s->speed_mps < s->prev_filtered_mps) ? s->speed_mps
                                                                    : s->prev_filtered_mps;
            if (sustained > s->max_speed_mps) s->max_speed_mps = sustained;
        }
        s->last_raw_mps = reported ? raw : s->last_raw_mps;
    }

    if (s->moving) s->moving_ms += gap_ms;
    add_distance(s, &cur, accuracy, reported ? raw : 0.0f, dt, reported);
    if (raw >= 0.0f) s->last_good_mps = raw;

    s->last = cur;
    s->fixes_used++;
}

void speedo_tick(Speedo *s, uint64_t now_ms) {
    if (!s->has_last) {
        s->signal = SPEEDO_SIGNAL_NONE;
        return;
    }

    if (now_ms > s->trip_start_ms) s->elapsed_ms = now_ms - s->trip_start_ms;

    uint64_t age = (now_ms > s->last_fix_ms) ? (now_ms - s->last_fix_ms) : 0;
    if (age >= LOST_AFTER_MS) {
        s->signal = SPEEDO_SIGNAL_LOST;
    } else if (age >= STALE_AFTER_MS) {
        s->signal = SPEEDO_SIGNAL_STALE;
    } else {
        s->signal = SPEEDO_SIGNAL_OK;
    }
}
