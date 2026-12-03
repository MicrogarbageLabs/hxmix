/* ============================================================
 *  hxm_wav.c -- a sound from a WAV file's bytes. See hxm_wav.h.
 *  Reads the bytes in place, little-endian, with no alignment assumed.
 *
 *  Public domain (CC0). No warranty.
 * ============================================================ */
#include "hxm_wav.h"

#include <string.h>

static uint32_t u16(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8; }
static uint32_t u32(const uint8_t *p) { return u16(p) | u16(p + 2) << 16; }

const char *hxm_wav_error(int code) {
    switch (code) {
    case HXM_WAV_OK:      return "ok";
    case HXM_WAV_NOT_WAV: return "not a WAV file (or cut short)";
    case HXM_WAV_FORMAT:  return "a WAV format hxmix doesn't play (it takes 8/16-bit PCM and mono IMA ADPCM)";
    case HXM_WAV_NO_DATA: return "no sound in it";
    }
    return "?";
}

int hxm_wav(const void *bytes, size_t size, hxm_sound *out) {
    const uint8_t *b = bytes;
    if (!b || !out || size < 12 || memcmp(b, "RIFF", 4) || memcmp(b + 8, "WAVE", 4)) return HXM_WAV_NOT_WAV;
    size_t end = (size_t)u32(b + 4) + 8;
    if (end > size) end = size;                     /* trust what's there, not the header */
    const uint8_t *fmt = NULL, *data = NULL, *smpl = NULL;
    uint32_t fmt_n = 0, data_n = 0, smpl_n = 0, fact = 0;
    int have_fact = 0;
    for (size_t at = 12; at + 8 <= end;) {
        uint32_t n = u32(b + at + 4);
        const uint8_t *c = b + at + 8;
        size_t room = end - (at + 8);
        if (n > room) n = (uint32_t)room;           /* a chunk cut short: take what there is */
        if (!memcmp(b + at, "fmt ", 4)) { fmt = c; fmt_n = n; }
        else if (!memcmp(b + at, "data", 4)) { data = c; data_n = n; }
        else if (!memcmp(b + at, "smpl", 4)) { smpl = c; smpl_n = n; }
        else if (!memcmp(b + at, "fact", 4) && n >= 4) { fact = u32(c); have_fact = 1; }
        at += 8 + (size_t)n + (n & 1);               /* chunks are padded to even sizes */
    }
    if (!fmt || fmt_n < 16 || !data) return HXM_WAV_NO_DATA;
    uint32_t tag = u16(fmt), ch = u16(fmt + 2), rate = u32(fmt + 4), align = u16(fmt + 12), bits = u16(fmt + 14);
    if (tag == 0xFFFE && fmt_n >= 40) tag = u16(fmt + 24);   /* WAVE_FORMAT_EXTENSIBLE: the sub-format's tag */

    hxm_sound s;
    memset(&s, 0, sizeof s);
    s.data = data;
    s.rate = rate;
    s.volume = HXM_UNITY;
    s.channels = (uint8_t)ch;
    if (!rate || (ch != 1 && ch != 2)) return HXM_WAV_FORMAT;
    if (tag == 1 && (bits == 8 || bits == 16)) {
        s.format = bits == 8 ? HXM_U8 : HXM_S16;
        s.frames = data_n / (ch * (bits / 8));
    } else if (tag == 0x11 && bits == 4 && ch == 1 && align >= 5) {
        uint32_t per_block = (align - 4) * 2 + 1;   /* the header's sample, then two a byte */
        uint32_t blocks = data_n / align, tail = data_n % align;
        uint32_t frames = blocks * per_block + (tail >= 4 ? 1 + (tail - 4) * 2 : 0);
        s.format = HXM_IMA;
        s.block_align = (uint16_t)align;
        s.frames = have_fact && fact <= frames ? fact : frames;
    } else {
        return HXM_WAV_FORMAT;
    }
    if (!s.frames) return HXM_WAV_NO_DATA;

    /* the first sampler loop: inclusive end; play count 0 = for ever, n = n times in all */
    if (smpl && smpl_n >= 36 && u32(smpl + 28) >= 1 && smpl_n >= 36 + 24) {
        const uint8_t *l = smpl + 36;
        uint32_t start = u32(l + 8), last = u32(l + 12), plays = u32(l + 20);
        if (start <= last && last < s.frames && plays != 1) {
            s.loop = 1;
            s.loop_start = start;
            s.loop_end = last + 1;
            s.repeats = (uint8_t)(plays == 0 ? 0 : plays - 1 > 255 ? 255 : plays - 1);
        }
    }
    *out = s;
    return HXM_WAV_OK;
}
