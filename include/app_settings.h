#ifndef APP_SETTINGS_H
#define APP_SETTINGS_H

/*
 * app_settings.h  --  Choices that survive a restart.
 *
 * A small key=value text file, so a damaged or hand-edited file only loses the
 * lines it can't read. No libctru dependency: see tests/host/test_settings.c.
 */

#include <stdbool.h>

typedef struct {
    bool   street_tiles;
    bool   use_mph;
    bool   heading_up;
    bool   night_mode;
    bool   retro_nav;
    bool   alerts_on;
    int    speedo_smoothing;   /* 0 off, 1 light, 2 strong */
    int    voice_lang;         /* VoiceLang, 0 off */
    bool   map3d;              /* 3D vector map instead of tiles where data exists */
    double lat;
    double lon;
    int    zoom;
} AppSettings;

void app_settings_defaults(AppSettings *s);

/* Unknown keys and out-of-range values are ignored, keeping the defaults.
 * Returns false if the file couldn't be opened. */
bool app_settings_load(const char *path, AppSettings *s);

bool app_settings_save(const char *path, const AppSettings *s);

#endif /* APP_SETTINGS_H */
