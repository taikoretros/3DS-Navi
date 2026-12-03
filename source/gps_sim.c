/*
 * gps_sim.c  --  Deterministic simulated drive for testing GPS consumers.
 *
 * The drive is a fixed list of segments covering the cases that are awkward
 * for a speedometer: sitting still with position drift, hard braking, a tunnel
 * dropout, and single bad samples.
 */

#include "gps_sim.h"

#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define EARTH_RADIUS_M  6371008.8
#define DEG_TO_RAD      (M_PI / 180.0)
#define STEP_S          0.05
#define MAX_ACCEL_MPS2  3.0f
#define MAX_BRAKE_MPS2  7.0f

/* GPS position error is strongly correlated over seconds, so it is modelled as
 * a slow random walk rather than independent noise on each fix. */
#define NOISE_CORRELATION 0.92f

#define GLITCH_POSITION_S 95.0
#define GLITCH_SPEED_S    60.0
#define GLITCH_POSITION_M 180.0

typedef struct {
    float duration_s;
    float target_mps;
    float turn_deg_per_s;
    bool  dropout;
} DriveSegment;

static const DriveSegment g_drive[] = {
    {  10.0f,  0.0f,   0.0f, false },   /* parked, position drifting      */
    {  20.0f, 13.9f,   0.0f, false },   /* pull away to 50 km/h           */
    {  15.0f, 13.9f,   2.0f, false },   /* long right-hand bend           */
    {  25.0f, 27.8f,   0.0f, false },   /* accelerate to 100 km/h         */
    {  30.0f, 27.8f,   0.0f, false },   /* cruise                         */
    {   8.0f, 27.8f,   0.0f, true  },   /* tunnel: no fixes               */
    {  20.0f,  8.3f,  -3.0f, false },   /* slow to 30 km/h through a bend */
    {   6.0f,  0.0f,   0.0f, false },   /* hard stop                      */
    {  15.0f,  0.0f,   0.0f, false },   /* junction                       */
    {  20.0f, 16.7f,   0.0f, false },   /* away to 60 km/h                */
    {  12.0f,  0.0f,   0.0f, false },   /* coast to a stop                */
    {  10.0f,  0.0f,   0.0f, false },   /* parked                         */
};
#define DRIVE_SEGMENTS ((int)(sizeof(g_drive) / sizeof(g_drive[0])))

void gps_sim_default_config(GpsSimConfig *cfg) {
    memset(cfg, 0, sizeof(*cfg));
    cfg->start_lat = 40.7128;
    cfg->start_lon = -74.0060;
    cfg->start_heading_deg = 30.0f;
    cfg->update_hz = 1.0f;
    cfg->position_noise_m = 3.0f;
    cfg->speed_noise_mps = 0.15f;
    cfg->reported_accuracy_m = 6.0f;
    cfg->report_speed = true;
    cfg->report_heading = true;
    cfg->seed = 0x3D5C0DE1u;
}

static uint32_t rng_next(GpsSim *sim) {
    uint32_t x = sim->rng;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    sim->rng = x;
    return x;
}

/* Standard normal sample (Box-Muller). */
static float rng_gaussian(GpsSim *sim) {
    float u1 = ((float)(rng_next(sim) >> 8) + 1.0f) / 16777217.0f;
    float u2 = (float)(rng_next(sim) >> 8) / 16777216.0f;
    return sqrtf(-2.0f * logf(u1)) * cosf(2.0f * (float)M_PI * u2);
}

static void advance_position(double *lat, double *lon, float heading_deg, double metres) {
    double h = (double)heading_deg * DEG_TO_RAD;
    *lat += (metres * cos(h)) / EARTH_RADIUS_M / DEG_TO_RAD;
    *lon += (metres * sin(h)) / (EARTH_RADIUS_M * cos(*lat * DEG_TO_RAD)) / DEG_TO_RAD;
}

static void reset_drive(GpsSim *sim) {
    GpsSimTruth *t = &sim->truth;
    memset(t, 0, sizeof(*t));
    t->lat = sim->cfg.start_lat;
    t->lon = sim->cfg.start_lon;
    t->heading_deg = sim->cfg.start_heading_deg;
    sim->segment = 0;
    sim->segment_t = 0.0;
    sim->glitch_pos_done = false;
    sim->glitch_speed_done = false;
}

void gps_sim_init(GpsSim *sim, const GpsSimConfig *cfg, uint64_t now_ms) {
    memset(sim, 0, sizeof(*sim));
    sim->cfg = *cfg;
    sim->rng = cfg->seed ? cfg->seed : 1u;
    sim->start_ms = now_ms;
    sim->last_step_ms = now_ms;
    sim->next_fix_ms = now_ms;
    reset_drive(sim);
}

static void step_truth(GpsSim *sim, double dt) {
    GpsSimTruth *t = &sim->truth;

    if (sim->segment >= DRIVE_SEGMENTS) {
        if (!sim->cfg.loop) {
            t->finished = true;
            return;
        }
        double elapsed = t->elapsed_s;
        reset_drive(sim);
        t->elapsed_s = elapsed;
    }

    const DriveSegment *seg = &g_drive[sim->segment];

    float diff = seg->target_mps - t->speed_mps;
    float limit = (float)dt * ((diff > 0.0f) ? MAX_ACCEL_MPS2 : MAX_BRAKE_MPS2);
    if (diff > limit) diff = limit;
    if (diff < -limit) diff = -limit;
    t->speed_mps += diff;

    t->heading_deg = fmodf(t->heading_deg + seg->turn_deg_per_s * (float)dt + 360.0f, 360.0f);

    double step_m = (double)t->speed_mps * dt;
    advance_position(&t->lat, &t->lon, t->heading_deg, step_m);
    t->distance_m += step_m;
    if (t->speed_mps > t->max_speed_mps) t->max_speed_mps = t->speed_mps;

    t->elapsed_s += dt;
    t->in_dropout = seg->dropout;

    sim->segment_t += dt;
    if (sim->segment_t >= (double)seg->duration_s) {
        sim->segment_t = 0.0;
        sim->segment++;
    }
}

bool gps_sim_poll(GpsSim *sim, uint64_t now_ms, GpsFix *fix) {
    while (now_ms >= sim->last_step_ms + (uint64_t)(STEP_S * 1000.0)) {
        step_truth(sim, STEP_S);
        sim->last_step_ms += (uint64_t)(STEP_S * 1000.0);
    }

    if (now_ms < sim->next_fix_ms) return false;
    sim->next_fix_ms += (uint64_t)(1000.0f / sim->cfg.update_hz);

    GpsSimTruth *t = &sim->truth;
    if (t->finished || t->in_dropout) return false;

    /* Correlated position error, scaled to stay at the configured std dev. */
    float drive = sim->cfg.position_noise_m * sqrtf(1.0f - NOISE_CORRELATION * NOISE_CORRELATION);
    sim->noise_n = sim->noise_n * NOISE_CORRELATION + drive * rng_gaussian(sim);
    sim->noise_e = sim->noise_e * NOISE_CORRELATION + drive * rng_gaussian(sim);

    gps_fix_clear(fix);
    fix->lat = t->lat;
    fix->lon = t->lon;
    advance_position(&fix->lat, &fix->lon, 0.0f, sim->noise_n);
    advance_position(&fix->lat, &fix->lon, 90.0f, sim->noise_e);

    if (sim->cfg.inject_glitches && !sim->glitch_pos_done && t->elapsed_s >= GLITCH_POSITION_S) {
        advance_position(&fix->lat, &fix->lon, 135.0f, GLITCH_POSITION_M);
        sim->glitch_pos_done = true;
    }

    if (sim->cfg.report_speed) {
        float v = t->speed_mps + sim->cfg.speed_noise_mps * rng_gaussian(sim);
        if (sim->cfg.inject_glitches && !sim->glitch_speed_done && t->elapsed_s >= GLITCH_SPEED_S) {
            v += 25.0f;
            sim->glitch_speed_done = true;
        }
        fix->speed_mps = (v > 0.0f) ? v : 0.0f;
    }
    if (sim->cfg.report_heading && t->speed_mps > 0.5f) {
        fix->heading_deg = t->heading_deg;
    }

    fix->accuracy_m = sim->cfg.reported_accuracy_m;
    fix->altitude_m = 20.0f;
    fix->has_altitude = true;
    fix->seq = ++sim->seq;
    fix->rx_ms = now_ms;
    return true;
}
