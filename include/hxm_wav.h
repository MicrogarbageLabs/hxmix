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

#ifdef __cplusplus
}
#endif
#endif
