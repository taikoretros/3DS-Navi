/*
 * voice.c  --  Spoken guidance from recorded phrase clips.
 *
 * Each language has one pack, sdmc:/3ds_google_maps/voice/<en|ja>.vpk, with one
 * PCM16 mono clip per phrase id (see docs/VOICE.md for the layout, and
 * tools/voice/generate.py for the tool that writes it). The reader and the
 * clip lookup below are pure C, so tests/host/test_voice.c checks them on a PC.
 * The 3DS half, under __3DS__, plays clips on csnd channel 9. Beep uses channel 8.
 *
 * Playback runs on a thread of its own, as beep.c does: csndPlaySound ends in a
 * busy-wait, so nothing on the frame thread ever calls it. A request is dropped
 * if the previous utterance hasn't finished. Loading a pack reads the whole file
 * into linear memory, which also happens on that thread. If csnd won't start, or
 * a pack is missing or damaged, the guidance stays silent and nothing crashes.
 */

#include "voice.h"
#include "voice_pack.h"
#include "voice_phrases.h"

#include <stdint.h>
#include <string.h>

/* ---- pack reader (pure) ------------------------------------------------------ */

#define VOICE_HEADER_SIZE 16
#define VOICE_INDEX_ENTRY_SIZE 12
#define VOICE_FORMAT_PCM16 1
#define VOICE_PACK_VERSION 1
#define VOICE_PACK_MAGIC "3DVP"
#define VOICE_PACK_RATE_MIN 8000u
#define VOICE_PACK_RATE_MAX 48000u

static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t rd32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

const char *voice_pack_status_name(VoicePackStatus s) {
    switch (s) {
        case VOICE_PACK_OK:          return "ok";
        case VOICE_PACK_SHORT:       return "too short";
        case VOICE_PACK_BAD_MAGIC:   return "not a voice pack";
        case VOICE_PACK_BAD_VERSION: return "unsupported version";
        case VOICE_PACK_BAD_COUNT:   return "phrase count out of range";
        case VOICE_PACK_BAD_RATE:    return "sample rate out of range";
        case VOICE_PACK_TRUNCATED:   return "truncated";
        case VOICE_PACK_BAD_INDEX:   return "bad index or clip outside the file";
        case VOICE_PACK_BAD_FORMAT:  return "unknown clip format";
        default:                     return "unknown";
    }
}

VoicePackStatus voice_pack_parse_header(const uint8_t *data, size_t size,
                                        uint32_t *file_size, uint16_t *count, uint32_t *rate) {
    if (!data || size < VOICE_HEADER_SIZE) return VOICE_PACK_SHORT;
    if (memcmp(data, VOICE_PACK_MAGIC, 4) != 0) return VOICE_PACK_BAD_MAGIC;
    if (rd16(data + 4) != VOICE_PACK_VERSION) return VOICE_PACK_BAD_VERSION;
    uint16_t n = rd16(data + 6);
    if (n == 0 || n > VOICE_PACK_MAX_PHRASES) return VOICE_PACK_BAD_COUNT;
    uint32_t r = rd32(data + 8);
    if (r < VOICE_PACK_RATE_MIN || r > VOICE_PACK_RATE_MAX) return VOICE_PACK_BAD_RATE;
    if (file_size) *file_size = rd32(data + 12);
    if (count) *count = n;
    if (rate) *rate = r;
    return VOICE_PACK_OK;
}

VoicePackStatus voice_pack_parse(VoicePack *pack, const uint8_t *data, size_t size) {
    if (!pack) return VOICE_PACK_SHORT;
    memset(pack, 0, sizeof(*pack));

    uint32_t file_size = 0, rate = 0;
    uint16_t count = 0;
    VoicePackStatus st = voice_pack_parse_header(data, size, &file_size, &count, &rate);
    if (st != VOICE_PACK_OK) return st;

    /* Fewer bytes than the header says is a truncated download. More is junk. */
    if (size < file_size) return VOICE_PACK_TRUNCATED;
    if (size > file_size) return VOICE_PACK_BAD_INDEX;

    size_t index_end = VOICE_HEADER_SIZE + (size_t)VOICE_INDEX_ENTRY_SIZE * count;
    if (index_end > size) return VOICE_PACK_TRUNCATED;

    for (uint16_t i = 0; i < count; i++) {
        const uint8_t *e = data + VOICE_HEADER_SIZE + (size_t)VOICE_INDEX_ENTRY_SIZE * i;
        uint32_t off = rd32(e), len = rd32(e + 4), fmt = rd16(e + 8);
        if (len == 0) {
            if (fmt != 0) return VOICE_PACK_BAD_FORMAT;
            continue;
        }
        if (fmt != VOICE_FORMAT_PCM16) return VOICE_PACK_BAD_FORMAT;
        if (len % 2 != 0) return VOICE_PACK_BAD_INDEX;
        if (off < index_end || (uint64_t)off + len > size) return VOICE_PACK_BAD_INDEX;
        pack->clips[i].offset = off;
        pack->clips[i].length = len;
    }

    pack->data = data;
    pack->size = size;
    pack->count = count;
    pack->sample_rate = rate;
    return VOICE_PACK_OK;
}

int voice_pack_clips(const VoicePack *pack, const VoiceUtterance *u, VoiceClip *out, int max) {
    if (!pack || !u || !out || max <= 0) return 0;
    int n = 0;
    for (int i = 0; i < u->count && i < VOICE_MAX_PHRASES; i++) {
        int id = u->ids[i];
        if (id <= 0 || id >= pack->count) continue;     /* VP_NONE and unknown ids */
        if (pack->clips[id].length == 0) continue;       /* no clip for this language */
        if (n < max) out[n++] = pack->clips[id];
    }
    return n;
}

/* ---- playback queue (pure) ---------------------------------------------------- */

VoiceOffer voice_sched_offer(VoiceSched *s, const VoiceUtterance *u, VoicePriority p, uint32_t now_ms) {
    if (!s || !u || u->count <= 0) return VOICE_OFFER_DROP;

    /* Chatter is never queued: it is spoken now or not at all, and no more often
     * than every VOICE_CHATTER_GAP_MS. */
    if (p == VOICE_PRIO_CHATTER) {
        if (s->busy) return VOICE_OFFER_DROP;
        if (s->chatter_seen && (uint32_t)(now_ms - s->last_chatter_ms) < VOICE_CHATTER_GAP_MS) {
            return VOICE_OFFER_DROP;
        }
        s->chatter_seen = true;
        s->last_chatter_ms = now_ms;
        s->busy = true;
        s->cur_prio = p;
        return VOICE_OFFER_START;
    }

    if (!s->busy) {
        s->busy = true;
        s->cur_prio = p;
        return VOICE_OFFER_START;
    }

    /* Urgent cuts anything that is not already urgent, and drops what was waiting
     * behind it, since that is now out of date. */
    if (p == VOICE_PRIO_URGENT && s->cur_prio != VOICE_PRIO_URGENT) {
        s->queue_count = 0;
        s->cur_prio = p;
        return VOICE_OFFER_PREEMPT;
    }

    if (s->queue_count < VOICE_QUEUE_MAX) {
        s->queue[s->queue_count] = *u;
        s->queue_prio[s->queue_count] = p;
        s->queue_count++;
        return VOICE_OFFER_QUEUE;
    }
    return VOICE_OFFER_DROP;
}

bool voice_sched_next(VoiceSched *s, VoiceUtterance *out) {
    if (!s) return false;
    if (s->queue_count == 0) {
        s->busy = false;
        s->cur_prio = VOICE_PRIO_CHATTER;
        return false;
    }
    int best = 0;
    for (int i = 1; i < s->queue_count; i++) {
        if (s->queue_prio[i] > s->queue_prio[best]) best = i;
    }
    if (out) *out = s->queue[best];
    s->cur_prio = s->queue_prio[best];
    for (int i = best; i + 1 < s->queue_count; i++) {
        s->queue[i] = s->queue[i + 1];
        s->queue_prio[i] = s->queue_prio[i + 1];
    }
    s->queue_count--;
    return true;
}

#ifdef __3DS__

#include <3ds.h>
#include <stdio.h>
#include <stdlib.h>
#include "logging.h"

#define VOICE_STACK_SIZE (32 * 1024)
#define VOICE_THREAD_PRIO 0x3C          /* a little below beep's 0x3A */
#define VOICE_EXIT_WAIT_NS 1000000000ULL
#define VOICE_CSND_CHANNEL 9            /* 8 is beep's; csnd 0-7 belong to the DSP */
/* Both ears at full scale. csndPlaySound's vol 1.0 with pan 0.0 gives each ear half
 * (0x4000, -6 dB), because CSND_VOL splits the volume between the two sides. */
#define VOICE_CSND_FULL_VOL (0x8000u | (0x8000u << 16))
#define VOICE_MAX_PACK_BYTES (8u * 1024u * 1024u)
#define VOICE_SLEEP_STEP_NS 10000000LL

static const char *const g_pack_path[VOICE_LANG_JA + 1] = {
    NULL,
    "sdmc:/3ds_google_maps/voice/en.vpk",
    "sdmc:/3ds_google_maps/voice/ja.vpk",
};

typedef enum { BACKEND_STARTING = 0, BACKEND_SILENT, BACKEND_CSND } Backend;

/* Shared with the frame thread. Everything below is guarded by g_lock, or is
 * volatile and only ever written in one direction, as beep.c does. */
static Thread g_thread = NULL;
static LightEvent g_wake;
static LightLock g_lock;
static volatile bool g_stop = false;
static volatile Backend g_backend = BACKEND_STARTING;
static volatile bool g_available[VOICE_LANG_JA + 1];
static volatile VoiceLang g_wanted = VOICE_LANG_OFF;    /* set by voice_set_language */
static volatile VoiceLang g_ready_lang = VOICE_LANG_OFF; /* the pack in memory, if any */
static volatile bool g_busy = false;          /* mirrors g_sched.busy */
static volatile bool g_cut = false;           /* an urgent utterance pre-empts the current one */
static bool g_load_pending = false;                     /* under g_lock */
static bool g_req_pending = false;                      /* under g_lock */
static VoiceUtterance g_req;                            /* under g_lock */
static VoiceSched g_sched;                              /* under g_lock */

/* Only the playback thread touches these. */
static uint8_t *g_pack_mem = NULL;
static VoicePack g_pack;

static bool probe_pack(VoiceLang lang) {
    FILE *f = fopen(g_pack_path[lang], "rb");
    if (!f) return false;
    uint8_t hdr[VOICE_HEADER_SIZE];
    bool ok = fread(hdr, 1, sizeof(hdr), f) == sizeof(hdr);
    long total = 0;
    if (ok && fseek(f, 0, SEEK_END) == 0) total = ftell(f);
    fclose(f);
    if (!ok || total <= 0 || (unsigned long)total > VOICE_MAX_PACK_BYTES) return false;

    uint32_t file_size = 0, rate = 0;
    uint16_t count = 0;
    VoicePackStatus st = voice_pack_parse_header(hdr, sizeof(hdr), &file_size, &count, &rate);
    if (st != VOICE_PACK_OK) {
        log_write("[VOICE] %s: %s\n", g_pack_path[lang], voice_pack_status_name(st));
        return false;
    }
    if (file_size != (uint32_t)total || count != VP_COUNT) {
        log_write("[VOICE] %s: size or phrase count does not match this build\n", g_pack_path[lang]);
        return false;
    }
    return true;
}

static void unload_pack(void) {
    if (g_pack_mem) linearFree(g_pack_mem);
    g_pack_mem = NULL;
    memset(&g_pack, 0, sizeof(g_pack));
    g_ready_lang = VOICE_LANG_OFF;
}

static bool load_pack(VoiceLang lang) {
    FILE *f = fopen(g_pack_path[lang], "rb");
    if (!f) return false;
    long size = 0;
    if (fseek(f, 0, SEEK_END) == 0) size = ftell(f);
    if (fseek(f, 0, SEEK_SET) != 0 || size <= 0 || (unsigned long)size > VOICE_MAX_PACK_BYTES) {
        fclose(f);
        return false;
    }
    uint8_t *mem = (uint8_t *)linearAlloc((size_t)size);
    if (!mem) {
        fclose(f);
        log_write("[VOICE] no linear memory for %s\n", g_pack_path[lang]);
        return false;
    }
    size_t got = fread(mem, 1, (size_t)size, f);
    fclose(f);

    VoicePack p;
    VoicePackStatus st = (got == (size_t)size) ? voice_pack_parse(&p, mem, (size_t)size) : VOICE_PACK_TRUNCATED;
    if (st == VOICE_PACK_OK && p.count != VP_COUNT) st = VOICE_PACK_BAD_COUNT;
    if (st != VOICE_PACK_OK) {
        log_write("[VOICE] %s: %s\n", g_pack_path[lang], voice_pack_status_name(st));
        linearFree(mem);
        return false;
    }
    GSPGPU_FlushDataCache(mem, (u32)size);
    g_pack_mem = mem;
    g_pack = p;
    g_pack.data = mem;
    return true;
}

/* Sleeps for ns, but gives up early if voice_shutdown has been called. */
static void wait_ns(uint64_t ns) {
    while (ns > 0 && !g_stop && !g_cut) {
        int64_t step = ns > (uint64_t)VOICE_SLEEP_STEP_NS ? VOICE_SLEEP_STEP_NS : (int64_t)ns;
        svcSleepThread(step);
        ns -= (uint64_t)step;
    }
}

static void play_utterance(const VoiceUtterance *u) {
    if (g_backend != BACKEND_CSND || !g_pack_mem) return;

    VoiceClip clips[VOICE_MAX_PHRASES];
    int n = voice_pack_clips(&g_pack, u, clips, VOICE_MAX_PHRASES);
    for (int i = 0; i < n && !g_stop && !g_cut; i++) {
        /* csndPlaySound busy-waits until the service replies, which is fine here
         * and nowhere else. Playback itself runs on the channel, so we sleep for
         * the clip's length before starting the next one. */
        CSND_SetPlayState(VOICE_CSND_CHANNEL, 0);
        Result rc = csndPlaySound(VOICE_CSND_CHANNEL, SOUND_FORMAT_16BIT | SOUND_ONE_SHOT,
                                  g_pack.sample_rate, 1.0f, 0.0f,
                                  g_pack_mem + clips[i].offset, NULL, clips[i].length);
        if (rc != 0) {
            log_write("[VOICE] csnd play failed: 0x%08lX\n", (unsigned long)rc);
            return;
        }
        /* The pack peaks at -1 dBFS, so full scale on both sides can't clip. */
        CSND_SetVol(VOICE_CSND_CHANNEL, VOICE_CSND_FULL_VOL, 0);
        csndExecCmds(true);   /* SetVol only queues the command; send it now */
        uint64_t samples = clips[i].length / 2;
        wait_ns(samples * 1000000000ULL / g_pack.sample_rate);
    }
    if (g_cut || g_stop) {    /* cut off by an urgent utterance, or shutting down */
        CSND_SetPlayState(VOICE_CSND_CHANNEL, 0);
        csndExecCmds(true);
    }
}

static void voice_thread(void *arg) {
    (void)arg;

    if (R_SUCCEEDED(csndInit())) g_backend = BACKEND_CSND;
    else g_backend = BACKEND_SILENT;
    log_write("[VOICE] sound: %s\n", g_backend == BACKEND_CSND ? "csnd" : "silent");

    for (VoiceLang lang = VOICE_LANG_EN; lang <= VOICE_LANG_JA; lang++) {
        g_available[lang] = probe_pack(lang);
        log_write("[VOICE] %s pack: %s\n", lang == VOICE_LANG_EN ? "en" : "ja",
                  g_available[lang] ? "found" : "not found");
    }

    while (!g_stop) {
        LightEvent_Wait(&g_wake);
        if (g_stop) break;

        LightLock_Lock(&g_lock);
        bool load = g_load_pending;
        g_load_pending = false;
        LightLock_Unlock(&g_lock);

        if (load) {
            VoiceLang want = g_wanted;
            if (want != g_ready_lang) {
                unload_pack();
                if ((want == VOICE_LANG_EN || want == VOICE_LANG_JA) && load_pack(want)) {
                    g_ready_lang = want;
                }
            }
        }

        /* Play what was asked for, then the queue, until both are empty. */
        for (;;) {
            VoiceUtterance u;
            bool have;
            LightLock_Lock(&g_lock);
            if (g_req_pending) {
                u = g_req;
                g_req_pending = false;
                g_cut = false;
                have = true;
            } else {
                have = voice_sched_next(&g_sched, &u);
            }
            g_busy = g_sched.busy;
            LightLock_Unlock(&g_lock);
            if (!have || g_stop) break;
            play_utterance(&u);
        }
    }

    unload_pack();
    if (g_backend == BACKEND_CSND) csndExit();
}

bool voice_init(void) {
    if (g_thread) return true;

    g_stop = false;
    g_busy = false;
    g_wanted = VOICE_LANG_OFF;
    g_ready_lang = VOICE_LANG_OFF;
    g_backend = BACKEND_STARTING;
    g_load_pending = false;
    g_req_pending = false;
    g_cut = false;
    memset(&g_sched, 0, sizeof(g_sched));
    LightLock_Init(&g_lock);
    LightEvent_Init(&g_wake, RESET_ONESHOT);

    g_thread = threadCreate(voice_thread, NULL, VOICE_STACK_SIZE, VOICE_THREAD_PRIO, -2, false);
    if (!g_thread) {
        log_write("[VOICE] no thread, staying silent\n");
        return false;
    }
    return true;
}

void voice_shutdown(void) {
    if (!g_thread) return;

    g_stop = true;
    LightEvent_Signal(&g_wake);

    /* If the wait runs out, the thread may still be using the pack, so it stays
     * in memory. The app is closing, so that costs nothing. */
    if (R_SUCCEEDED(threadJoin(g_thread, VOICE_EXIT_WAIT_NS))) threadFree(g_thread);
    g_thread = NULL;
    g_busy = false;
}

void voice_set_language(VoiceLang lang) {
    if (lang != VOICE_LANG_EN && lang != VOICE_LANG_JA) lang = VOICE_LANG_OFF;
    if (!g_thread) return;

    LightLock_Lock(&g_lock);
    g_wanted = lang;
    g_load_pending = true;
    LightLock_Unlock(&g_lock);
    LightEvent_Signal(&g_wake);
}

bool voice_available(VoiceLang lang) {
    if (lang != VOICE_LANG_EN && lang != VOICE_LANG_JA) return false;
    return g_available[lang];
}

/* Queues an utterance, or pre-empts for urgent ones. See voice_sched_offer for the rules. */
bool voice_play(const VoiceUtterance *u, VoicePriority prio) {
    if (!u || u->count <= 0 || !g_thread) return false;
    if (g_backend != BACKEND_CSND) return false;

    VoiceOffer offer = VOICE_OFFER_DROP;
    LightLock_Lock(&g_lock);
    if (g_ready_lang != VOICE_LANG_OFF && g_ready_lang == g_wanted) {
        offer = voice_sched_offer(&g_sched, u, prio, (uint32_t)osGetTime());
        if (offer == VOICE_OFFER_START || offer == VOICE_OFFER_PREEMPT) {
            g_req = *u;
            g_req_pending = true;
            g_cut = (offer == VOICE_OFFER_PREEMPT);
        }
        g_busy = g_sched.busy;
    }
    LightLock_Unlock(&g_lock);

    if (offer == VOICE_OFFER_START || offer == VOICE_OFFER_PREEMPT) LightEvent_Signal(&g_wake);
    return offer != VOICE_OFFER_DROP;
}

bool voice_busy(void) { return g_busy; }

#endif /* __3DS__ */
