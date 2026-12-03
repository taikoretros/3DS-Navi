#ifndef VOICE_H
#define VOICE_H

/*
 * Shared interface: spoken guidance in English or Japanese, from recorded or
 * pre-generated phrase clips in sdmc:/3ds_google_maps/voice/<lang>.vpk.
 * The same phrase list produces the on-screen text, so text and speech match.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "nav_guidance.h"

typedef enum { VOICE_LANG_OFF = 0, VOICE_LANG_EN, VOICE_LANG_JA } VoiceLang;

/* An utterance is a playlist of phrase ids. Longest is the remaining-distance
 * and time readout, about ten. */
#define VOICE_MAX_PHRASES 24

typedef struct {
    int count;
    int ids[VOICE_MAX_PHRASES];    /* phrase clip ids, in order */
} VoiceUtterance;

/* Priority. Urgent pre-empts whatever is speaking. Normal waits its turn in a
 * short queue. Chatter is dropped if anything is speaking, and is rate limited. */
typedef enum {
    VOICE_PRIO_CHATTER = 0,
    VOICE_PRIO_NORMAL,
    VOICE_PRIO_URGENT
} VoicePriority;

#define VOICE_QUEUE_MAX 2
#define VOICE_CHATTER_GAP_MS 20000u

/* Scheduling state. Pure: no 3DS calls, so it is tested on a PC. */
typedef struct {
    VoiceUtterance queue[VOICE_QUEUE_MAX];
    VoicePriority  queue_prio[VOICE_QUEUE_MAX];
    int            queue_count;
    bool           busy;              /* something is playing or queued to play */
    VoicePriority  cur_prio;          /* priority of what is playing */
    bool           chatter_seen;
    uint32_t       last_chatter_ms;
} VoiceSched;

typedef enum {
    VOICE_OFFER_DROP = 0,   /* not spoken */
    VOICE_OFFER_START,      /* nothing was speaking: play it now */
    VOICE_OFFER_QUEUE,      /* kept for after the current utterance */
    VOICE_OFFER_PREEMPT     /* stop the current utterance and play this one */
} VoiceOffer;

VoiceOffer voice_sched_offer(VoiceSched *s, const VoiceUtterance *u, VoicePriority p, uint32_t now_ms);
/* Called when the current utterance ends. Returns the next queued one, or false
 * and clears busy when nothing is left. */
bool voice_sched_next(VoiceSched *s, VoiceUtterance *out);

/* Pure, tested on a PC. */
bool voice_compose(VoiceLang lang, const GuideInstruction *g, GuideEvent ev, VoiceUtterance *out);
bool voice_compose_start(VoiceLang lang, int hour, VoiceUtterance *out);   /* hour -1: no greeting */
bool voice_compose_search(VoiceLang lang, VoiceUtterance *out);
bool voice_compose_return(VoiceLang lang, int meters, VoiceUtterance *out);
bool voice_compose_remaining(VoiceLang lang, float remaining_m, float remaining_s, VoiceUtterance *out);
bool voice_compose_time(VoiceLang lang, int hour, int minute, VoiceUtterance *out);
bool voice_compose_date(VoiceLang lang, int month, int day, VoiceUtterance *out);
/* The next instruction, the distance left and the arrival time (hour, minute; -1 if unknown). */
bool voice_compose_repeat(VoiceLang lang, const GuideInstruction *g, int arrive_hour, int arrive_min,
                          VoiceUtterance *out);
VoicePriority voice_priority_for(GuideEvent ev);
void voice_text(VoiceLang lang, const VoiceUtterance *u, char *out, size_t size);  /* UTF-8 */

/* 3DS side. Playback is asynchronous and never blocks the frame. */
bool voice_init(void);
void voice_shutdown(void);
void voice_set_language(VoiceLang lang);
bool voice_available(VoiceLang lang);      /* clips for that language are on the SD card */
bool voice_play(const VoiceUtterance *u, VoicePriority prio);  /* false if dropped */
bool voice_busy(void);

#endif /* VOICE_H */
