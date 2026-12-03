#include "app_settings.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define MIN_ZOOM 1
#define MAX_ZOOM 18

void app_settings_defaults(AppSettings *s) {
    memset(s, 0, sizeof(*s));
    s->street_tiles = true;
    s->alerts_on = true;
    s->lat = 40.7128;
    s->lon = -74.0060;
    s->zoom = 10;
    s->speedo_smoothing = 1;
}

static void apply_line(AppSettings *s, const char *key, const char *value) {
    char *end = NULL;

    if (strcmp(key, "street_tiles") == 0) {
        s->street_tiles = atoi(value) != 0;
    } else if (strcmp(key, "use_mph") == 0) {
        s->use_mph = atoi(value) != 0;
    } else if (strcmp(key, "heading_up") == 0) {
        s->heading_up = atoi(value) != 0;
    } else if (strcmp(key, "night_mode") == 0) {
        s->night_mode = atoi(value) != 0;
    } else if (strcmp(key, "retro_nav") == 0) {
        s->retro_nav = atoi(value) != 0;
    } else if (strcmp(key, "alerts_on") == 0) {
        s->alerts_on = atoi(value) != 0;
    } else if (strcmp(key, "speedo_smoothing") == 0) {
        long v = strtol(value, &end, 10);
        if (end != value && v >= 0 && v <= 2) s->speedo_smoothing = (int)v;
    } else if (strcmp(key, "voice_lang") == 0) {
        long v = strtol(value, &end, 10);
        if (end != value && v >= 0 && v <= 2) s->voice_lang = (int)v;
    } else if (strcmp(key, "map3d") == 0) {
        s->map3d = atoi(value) != 0;
    } else if (strcmp(key, "lat") == 0) {
        double v = strtod(value, &end);
        if (end != value && isfinite(v) && v >= -85.0 && v <= 85.0) s->lat = v;
    } else if (strcmp(key, "lon") == 0) {
        double v = strtod(value, &end);
        if (end != value && isfinite(v) && v >= -180.0 && v <= 180.0) s->lon = v;
    } else if (strcmp(key, "zoom") == 0) {
        long v = strtol(value, &end, 10);
        if (end != value && v >= MIN_ZOOM && v <= MAX_ZOOM) s->zoom = (int)v;
    }
}

bool app_settings_load(const char *path, AppSettings *s) {
    FILE *f = fopen(path, "r");
    if (!f) return false;

    char line[96];
    while (fgets(line, sizeof(line), f)) {
        char *eq = strchr(line, '=');
        if (!eq) continue;
        *eq = '\0';
        apply_line(s, line, eq + 1);
    }

    fclose(f);
    return true;
}

bool app_settings_save(const char *path, const AppSettings *s) {
    FILE *f = fopen(path, "w");
    if (!f) return false;

    fprintf(f, "street_tiles=%d\n", s->street_tiles ? 1 : 0);
    fprintf(f, "use_mph=%d\n", s->use_mph ? 1 : 0);
    fprintf(f, "heading_up=%d\n", s->heading_up ? 1 : 0);
    fprintf(f, "night_mode=%d\n", s->night_mode ? 1 : 0);
    fprintf(f, "retro_nav=%d\n", s->retro_nav ? 1 : 0);
    fprintf(f, "alerts_on=%d\n", s->alerts_on ? 1 : 0);
    fprintf(f, "speedo_smoothing=%d\n", s->speedo_smoothing);
    fprintf(f, "voice_lang=%d\n", s->voice_lang);
    fprintf(f, "map3d=%d\n", s->map3d ? 1 : 0);
    fprintf(f, "lat=%.6f\n", s->lat);
    fprintf(f, "lon=%.6f\n", s->lon);
    fprintf(f, "zoom=%d\n", s->zoom);

    bool ok = !ferror(f);
    return (fclose(f) == 0) && ok;
}
