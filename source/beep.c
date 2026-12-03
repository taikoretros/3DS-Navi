/*
 * beep.c  --  Alert tones through csnd, or ndsp if csnd won't start.
 *
 * csnd comes first because it works on a stock setup. ndsp needs a dump of the
 * console's DSP firmware at sdmc:/3ds/dspfirm.cdc, which most people don't have,
 * and refuses to start without it. Luma's homebrew loader grants both services to
 * a .3dsx, and cia/app.rsf lists both for the .cia, so either build can try them.
 * libctru calls csnd deprecated, but it has nothing to replace it with here.
 *
 * csndPlaySound ends in a bare busy-wait on shared memory, with a FIXME on it in
 * libctru. That's why it runs here and not on the main thread, at a priority
 * above the tile workers so that a decode can't hold up an alert, and why
 * beep_exit won't wait for this thread for ever.
 */

#include "beep.h"
#include "logging.h"

#include <3ds.h>
#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define BEEP_STACK_SIZE (32 * 1024)
#define BEEP_THREAD_PRIO 0x3A
#define BEEP_EXIT_WAIT_NS 1000000000ULL

/* csnd's channels 0-7 belong to the DSP. */
#define CSND_CHANNEL 8
#define NDSP_CHANNEL 0

#define FADE_SAMPLES 110    /* 5 ms, so that notes start and stop without a click */
#define AMPLITUDE 20000.0f

typedef struct {
    float frequency;
    int   on_ms;
    int   off_ms;
    int   notes;
} Tone;

static const Tone g_tones[BEEP_KIND_COUNT] = {
    [BEEP_CAMERA]    = { 1400.0f, 130, 70, 2 },
    [BEEP_BUMP]      = {  880.0f, 170,  0, 1 },
    [BEEP_OVERSPEED] = { 1800.0f,  80, 50, 3 },
};

typedef enum { BACKEND_STARTING = 0, BACKEND_SILENT, BACKEND_CSND, BACKEND_NDSP } Backend;

static Thread g_thread = NULL;
static LightEvent g_wake;
static volatile bool g_stop = false;
static volatile int g_pending = -1;
static volatile bool g_enabled = true;
static volatile Backend g_backend = BACKEND_STARTING;

static s16 *g_samples[BEEP_KIND_COUNT];
static u32 g_sample_count[BEEP_KIND_COUNT];
static ndspWaveBuf g_wave;

size_t beep_render(BeepKind kind, int16_t *out, size_t max_samples) {
    if ((unsigned)kind >= BEEP_KIND_COUNT || !out) return 0;

    const Tone *tone = &g_tones[kind];
    size_t on = (size_t)tone->on_ms * BEEP_SAMPLE_RATE / 1000;
    size_t off = (size_t)tone->off_ms * BEEP_SAMPLE_RATE / 1000;
    size_t total = on * (size_t)tone->notes + off * (size_t)(tone->notes - 1);
    if (total > max_samples) return 0;

    float step = 2.0f * (float)M_PI * tone->frequency / (float)BEEP_SAMPLE_RATE;
    size_t pos = 0;

    for (int note = 0; note < tone->notes; note++) {
        for (size_t i = 0; i < on; i++) {
            float level = 1.0f;
            if (i < FADE_SAMPLES) level = (float)i / FADE_SAMPLES;
            if (on - 1 - i < FADE_SAMPLES) level = (float)(on - 1 - i) / FADE_SAMPLES;
            out[pos++] = (int16_t)(sinf(step * (float)i) * AMPLITUDE * level);
        }
        if (note + 1 < tone->notes) {
            memset(out + pos, 0, off * sizeof(int16_t));
            pos += off;
        }
    }
    return total;
}

static bool start_ndsp(void) {
    if (R_FAILED(ndspInit())) return false;

    float mix[12];
    memset(mix, 0, sizeof(mix));
    mix[0] = 1.0f;
    mix[1] = 1.0f;

    ndspSetOutputMode(NDSP_OUTPUT_STEREO);
    ndspChnReset(NDSP_CHANNEL);
    ndspChnSetInterp(NDSP_CHANNEL, NDSP_INTERP_NONE);
    ndspChnSetRate(NDSP_CHANNEL, (float)BEEP_SAMPLE_RATE);
    ndspChnSetFormat(NDSP_CHANNEL, NDSP_FORMAT_MONO_PCM16);
    ndspChnSetMix(NDSP_CHANNEL, mix);
    return true;
}

static void play_now(int kind) {
    s16 *samples = g_samples[kind];
    u32 count = g_sample_count[kind];
    if (!samples || count == 0) return;

    if (g_backend == BACKEND_CSND) {
        CSND_SetPlayState(CSND_CHANNEL, 0);
        Result rc = csndPlaySound(CSND_CHANNEL, SOUND_FORMAT_16BIT | SOUND_ONE_SHOT, BEEP_SAMPLE_RATE,
                                  1.0f, 0.0f, samples, NULL, count * sizeof(s16));
        if (rc != 0) log_write("[BEEP] csnd play failed: 0x%08lX\n", (unsigned long)rc);
    } else if (g_backend == BACKEND_NDSP) {
        ndspChnWaveBufClear(NDSP_CHANNEL);
        memset(&g_wave, 0, sizeof(g_wave));
        g_wave.data_vaddr = samples;
        g_wave.nsamples = count;
        ndspChnWaveBufAdd(NDSP_CHANNEL, &g_wave);
    }
}

static void beep_thread(void *arg) {
    (void)arg;

    if (R_SUCCEEDED(csndInit())) {
        g_backend = BACKEND_CSND;
    } else if (start_ndsp()) {
        g_backend = BACKEND_NDSP;
    } else {
        g_backend = BACKEND_SILENT;
    }
    log_write("[BEEP] sound: %s\n", beep_backend_name());

    while (!g_stop) {
        LightEvent_Wait(&g_wake);
        if (g_stop) break;

        int kind = g_pending;
        g_pending = -1;
        if (kind >= 0 && kind < BEEP_KIND_COUNT && g_enabled) play_now(kind);
    }

    if (g_backend == BACKEND_CSND) csndExit();
    else if (g_backend == BACKEND_NDSP) ndspExit();
}

void beep_init(void) {
    if (g_thread) return;

    /* Made here rather than on the thread: it's quick, and doing it first means
     * the buffers exist before anything can try to play them. */
    int16_t *scratch = (int16_t *)linearAlloc(BEEP_MAX_SAMPLES * sizeof(int16_t));
    if (scratch) {
        for (int kind = 0; kind < BEEP_KIND_COUNT; kind++) {
            size_t count = beep_render((BeepKind)kind, scratch, BEEP_MAX_SAMPLES);
            g_samples[kind] = count ? (s16 *)linearAlloc(count * sizeof(s16)) : NULL;
            if (g_samples[kind]) {
                memcpy(g_samples[kind], scratch, count * sizeof(s16));
                g_sample_count[kind] = (u32)count;
                GSPGPU_FlushDataCache(g_samples[kind], (u32)(count * sizeof(s16)));
            }
        }
        linearFree(scratch);
    }

    g_stop = false;
    g_pending = -1;
    g_backend = BACKEND_STARTING;
    LightEvent_Init(&g_wake, RESET_ONESHOT);

    g_thread = threadCreate(beep_thread, NULL, BEEP_STACK_SIZE, BEEP_THREAD_PRIO, -2, false);
    if (!g_thread) {
        g_backend = BACKEND_SILENT;
        log_write("[BEEP] no thread, staying silent\n");
    }
}

void beep_play(BeepKind kind) {
    if (!g_thread || !g_enabled || (unsigned)kind >= BEEP_KIND_COUNT) return;
    g_pending = (int)kind;
    LightEvent_Signal(&g_wake);
}

void beep_set_enabled(bool enabled) { g_enabled = enabled; }
bool beep_get_enabled(void) { return g_enabled; }

void beep_exit(void) {
    if (!g_thread) return;

    g_stop = true;
    LightEvent_Signal(&g_wake);

    /* If the wait runs out, the thread may still be using the samples, so they
     * stay allocated. The app is closing, so that costs nothing. */
    if (R_SUCCEEDED(threadJoin(g_thread, BEEP_EXIT_WAIT_NS))) {
        threadFree(g_thread);
        for (int kind = 0; kind < BEEP_KIND_COUNT; kind++) {
            linearFree(g_samples[kind]);
            g_samples[kind] = NULL;
            g_sample_count[kind] = 0;
        }
    }
    g_thread = NULL;
}

const char *beep_backend_name(void) {
    if (!g_enabled) return "off";
    switch (g_backend) {
        case BACKEND_CSND:   return "csnd";
        case BACKEND_NDSP:   return "ndsp";
        case BACKEND_SILENT: return "silent";
        default:             return "starting";
    }
}
