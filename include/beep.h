#ifndef BEEP_H
#define BEEP_H

/*
 * beep.h  --  Short generated alert tones.
 *
 * Everything that can wait happens on a thread of its own: starting the sound
 * service, loading DSP firmware, and playing, which spins until the service
 * replies. beep_play only leaves a note for that thread, so it can't delay a
 * frame. With no working sound service the app simply stays silent.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum {
    BEEP_CAMERA = 0,   /* two notes */
    BEEP_BUMP,         /* one low note */
    BEEP_OVERSPEED,    /* three quick high notes */
    BEEP_KIND_COUNT
} BeepKind;

/* Call after gfxInit, once. Returns at once, and sound starts shortly after. */
void beep_init(void);

/* Never blocks. Only the latest request is kept if several arrive at once. */
void beep_play(BeepKind kind);

void beep_set_enabled(bool enabled);
bool beep_get_enabled(void);

/* Gives up after a second if the sound service has stopped answering. */
void beep_exit(void);

/* "csnd", "ndsp", "starting", "silent" or "off". For the log and settings. A name
 * means the service started. It can't tell whether anything was audible. */
const char *beep_backend_name(void);

/* The samples for a tone, mono 16 bit. Returns how many, or 0 if out is too small
 * or kind is invalid. Pure, so it can be checked on a PC. */
size_t beep_render(BeepKind kind, int16_t *out, size_t max_samples);

/* Samples beep_render needs for the longest tone. */
#define BEEP_MAX_SAMPLES 8000
#define BEEP_SAMPLE_RATE 22050

#endif /* BEEP_H */
