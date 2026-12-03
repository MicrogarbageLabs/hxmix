/* ============================================================
 *  hxm_wav.h -- a sound from a WAV file's bytes. Optional: compile
 *  src/hxm_wav.c if you want it.
 *
 *      hxm_sound s;
 *      if (hxm_wav(bytes, size, &s) == HXM_WAV_OK) id = hxm_sound_add(m, &s);
 *
 *  Nothing is copied: s.data points into your bytes, which must stay valid
 *  while the sound can play. Takes 8- and 16-bit PCM (mono or stereo) and
 *  IMA ADPCM (mono, format 0x11), at any rate. A `smpl` chunk's first loop
 *  becomes the sound's loop. Volume starts at HXM_UNITY; set the rest
 *  (pan, sends, envelopes) on s before adding it.
 *
 *  Public domain (CC0). No warranty.
 * ============================================================ */
#ifndef HXM_WAV_H
#define HXM_WAV_H

#include "hxmix.h"
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
    HXM_WAV_OK = 0,
    HXM_WAV_NOT_WAV = -1,      /* not RIFF/WAVE, or cut short */
    HXM_WAV_FORMAT = -2,       /* a format hxmix doesn't play: 24/32-bit, float, stereo ADPCM, ... */
    HXM_WAV_NO_DATA = -3       /* no fmt or data chunk, or no frames */
};

int hxm_wav(const void *bytes, size_t size, hxm_sound *out);
const char *hxm_wav_error(int code);

/* ---- packing sounds into IMA ADPCM --------------------------------------
 * For sound effects kept in memory: about a quarter of 16-bit PCM. The
 * encoder runs hxmix's own decoder as it goes, so what it chose is exactly
 * what the mixer will play and nothing drifts. effort:
 *   0  fast: each code chosen looking a sample ahead. For packing at load
 *      time on a small board.
 *   1  best: each block searched for the path with the least error (a
 *      trellis over the 89 step sizes, starting at any of them). About 5x
 *      the work; for tools and desktops. Scratch: 0.7 MB while it runs.
 * Error against the original, 22 kHz: plucked tones about 33 dB (best) /
 * 29 dB (fast), sweeps 25 / 24, white noise 16 (no IMA encoder does well
 * on noise). Stereo is mixed to mono (IMA here is
 * mono); the rate, loop, volume, pan, sends and envelopes carry over.
 *
 *      size_t n = hxm_ima_size(s.frames, 0);
 *      void *mem = malloc(n);
 *      hxm_sound packed;
 *      if (hxm_ima_pack(&s, 0, 1, mem, n, &packed) == 0) id = hxm_sound_add(m, &packed);
 *
 * block_align: bytes a block, 0 = 256 (505 samples; each block's header
 * costs 4 bytes and restarts exactly from the true sample). */
size_t hxm_ima_size(uint32_t frames, uint16_t block_align);
int    hxm_ima_pack(const hxm_sound *s, uint16_t block_align, int effort, void *out, size_t cap, hxm_sound *packed);
/* A packed sound as a whole WAV file (fact chunk, and a smpl chunk for its
 * loop): the bytes it takes, written to out if cap is enough. */
size_t hxm_ima_wav(const hxm_sound *packed, void *out, size_t cap);

#ifdef __cplusplus
}
#endif
#endif
