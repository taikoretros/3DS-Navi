#ifndef GPS_SIM_H
#define GPS_SIM_H

/*
 * gps_sim.h  --  Deterministic simulated GPS receiver.
 *
 * Used two ways: the PC test suite feeds it to the speedometer and compares
 * against the known true motion, and on the 3DS it is a selectable GPS source
 * so the speedometer and map tracking can be tried without a phone.
 */

#include <stdbool.h>
#include <stdint.h>
#include "gps_parse.h"

typedef struct {
    double   start_lat;
    double   start_lon;
    float    start_heading_deg;
    float    update_hz;
    float    position_noise_m;   /* std dev of the correlated position error */
    float    speed_noise_mps;    /* std dev of the velocity error            */
    float    reported_accuracy_m;
    bool     report_speed;       /* false simulates a coordinates-only source */
    bool     report_heading;
    bool     inject_glitches;    /* one bad position and one speed spike      */
    bool     loop;               /* restart the drive when it ends            */
    uint32_t seed;
} GpsSimConfig;

/* The true motion at the time of the last fix. */
typedef struct {
    double lat;
    double lon;
    float  speed_mps;
    float  heading_deg;
    double distance_m;
    float  max_speed_mps;
    double elapsed_s;
    bool   in_dropout;
    bool   finished;
} GpsSimTruth;

typedef struct {
    GpsSimConfig cfg;
    GpsSimTruth  truth;
    uint64_t     start_ms;
    uint64_t     last_step_ms;
    uint64_t     next_fix_ms;
    int          segment;
    double       segment_t;
    float        noise_n;
    float        noise_e;
    uint32_t     rng;
    uint32_t     seq;
    bool         glitch_pos_done;
    bool         glitch_speed_done;
} GpsSim;

/* Sensible defaults: 1 Hz, phone-grade noise, reports speed and heading. */
void gps_sim_default_config(GpsSimConfig *cfg);

void gps_sim_init(GpsSim *sim, const GpsSimConfig *cfg, uint64_t now_ms);

/* Advances the simulation to now_ms. Returns true and fills fix when a new
 * fix is due. Returns false between fixes and during simulated dropouts. */
bool gps_sim_poll(GpsSim *sim, uint64_t now_ms, GpsFix *fix);

#endif /* GPS_SIM_H */
