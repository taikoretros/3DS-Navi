#ifndef VOICE_PACK_H
#define VOICE_PACK_H

/*
 * voice_pack.h  --  The voice pack reader: pure C, so it can be tested on a PC.
 *
 * Layout (little endian), written by tools/voice/generate.py, described in
 * docs/VOICE.md:
 *   header  16 bytes: "3DVP", u16 version (1), u16 phrase count, u32 sample rate,
 *                     u32 total file size
 *   index   12 bytes per phrase id: u32 offset, u32 length, u16 format, u16 0
 *   data    PCM16 mono clips, little endian. Length 0 means no clip for that id.
 */

#include <stddef.h>
#include <stdint.h>

#include "voice.h"

#define VOICE_PACK_MAX_PHRASES 192

typedef struct {
    uint32_t offset;   /* from the start of the pack */
    uint32_t length;   /* bytes of PCM16 data, 0 if the phrase has no clip */
} VoiceClip;

typedef struct {
    const uint8_t *data;
    size_t size;
    uint32_t sample_rate;
    uint16_t count;                              /* phrase ids in the pack */
    VoiceClip clips[VOICE_PACK_MAX_PHRASES];     /* indexed by phrase id */
} VoicePack;

typedef enum {
    VOICE_PACK_OK = 0,
    VOICE_PACK_SHORT,         /* fewer bytes than a header */
    VOICE_PACK_BAD_MAGIC,
    VOICE_PACK_BAD_VERSION,
    VOICE_PACK_BAD_COUNT,
    VOICE_PACK_BAD_RATE,
    VOICE_PACK_TRUNCATED,     /* the file is shorter than its header says */
    VOICE_PACK_BAD_INDEX,     /* bad offsets, odd lengths, or extra bytes */
    VOICE_PACK_BAD_FORMAT
} VoicePackStatus;

const char *voice_pack_status_name(VoicePackStatus status);

/* Checks the first 16 bytes only: magic, version, count and rate. Reports the
 * file size the header claims. */
VoicePackStatus voice_pack_parse_header(const uint8_t *data, size_t size,
                                        uint32_t *file_size, uint16_t *count, uint32_t *rate);

/* Checks a whole pack in memory. On success, pack points into data, which must
 * stay alive while the pack is used. */
VoicePackStatus voice_pack_parse(VoicePack *pack, const uint8_t *data, size_t size);

/* The clips for an utterance, in order, skipping ids with no clip. Writes at
 * most max entries and returns how many. */
int voice_pack_clips(const VoicePack *pack, const VoiceUtterance *u, VoiceClip *out, int max);

#endif /* VOICE_PACK_H */
