/* ============================================================
 *  hxm_wav.c -- a sound from a WAV file's bytes. See hxm_wav.h.
 *  Reads the bytes in place, little-endian, with no alignment assumed.
 *
 *  Public domain (CC0). No warranty.
 * ============================================================ */
#include "hxm_wav.h"

#include <stdlib.h>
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

/* ---- the IMA ADPCM encoder ----------------------------------------------------
 * The decoder below is hxmix's (src/hxmix.c, ima_nib): the same table and the
 * same shifts, so the encoder's picture of the output is the mixer's. Packing
 * allocates scratch while it runs: 89 states a sample of one block (about
 * 0.7 MB for the default 256-byte blocks). */
static const int16_t ima_step[89] = {
    7, 8, 9, 10, 11, 12, 13, 14, 16, 17, 19, 21, 23, 25, 28, 31, 34, 37, 41, 45,
    50, 55, 60, 66, 73, 80, 88, 97, 107, 118, 130, 143, 157, 173, 190, 209, 230,
    253, 279, 307, 337, 371, 408, 449, 494, 544, 598, 658, 724, 796, 876, 963,
    1060, 1166, 1282, 1411, 1552, 1707, 1878, 2066, 2272, 2499, 2749, 3024, 3327,
    3660, 4026, 4428, 4871, 5358, 5894, 6484, 7132, 7845, 8630, 9493, 10442,
    11487, 12635, 13899, 15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794,
    32767 };
static const int ima_idx[8] = { -1, -1, -1, -1, 2, 4, 6, 8 };

static void ima_nib(int32_t *pred, int *idx, int n) {
    int32_t step = ima_step[*idx], diff = step >> 3;
    if (n & 4) diff += step;
    if (n & 2) diff += step >> 1;
    if (n & 1) diff += step >> 2;
    *pred += (n & 8) ? -diff : diff;
    if (*pred > 32767) *pred = 32767;
    if (*pred < -32768) *pred = -32768;
    *idx += ima_idx[n & 7];
    if (*idx < 0) *idx = 0;
    if (*idx > 88) *idx = 88;
}

static uint16_t align_of(uint16_t block_align) { return block_align >= 5 ? block_align : 256; }

size_t hxm_ima_size(uint32_t frames, uint16_t block_align) {
    uint32_t B = align_of(block_align), spb = (B - 4) * 2 + 1;
    if (!frames) return 0;
    size_t full = frames / spb, rest = frames % spb;
    return full * B + (rest ? 4 + rest / 2 : 0);    /* a short last block: its header, then two codes a byte */
}

/* sample i of the sound as int16, stereo mixed to mono */
static int32_t sample(const hxm_sound *s, uint32_t i) {
    const uint8_t *d = s->data;
    if (s->format == HXM_U8) {
        if (s->channels == 2) return ((int32_t)d[2 * i] + d[2 * i + 1] - 256) << 7;
        return ((int32_t)d[i] - 128) << 8;
    }
    if (s->channels == 2) {
        int32_t l = (int16_t)(d[4 * i] | d[4 * i + 1] << 8), r = (int16_t)(d[4 * i + 2] | d[4 * i + 3] << 8);
        return (l + r) >> 1;
    }
    return (int16_t)(d[2 * i] | d[2 * i + 1] << 8);
}

/* Fast: each code in turn, the one that with the best next code after it
 * leaves the least error (two samples' worth of looking). */
static int greedy_code(int32_t pred, int idx, int32_t x, int have_y, int32_t y) {
    int best = 0;
    int64_t best_e = INT64_MAX;
    for (int n = 0; n < 16; n++) {
        int32_t p = pred;
        int i = idx;
        ima_nib(&p, &i, n);
        int64_t e = (int64_t)(x - p) * (x - p);
        if (e >= best_e) continue;
        if (have_y) {
            int64_t e2 = INT64_MAX;
            for (int k = 0; k < 16 && e2; k++) {
                int32_t q = p;
                int j = i;
                ima_nib(&q, &j, k);
                int64_t f = (int64_t)(y - q) * (y - q);
                if (f < e2) e2 = f;
            }
            e += e2;
        }
        if (e < best_e) { best_e = e; best = n; }
    }
    return best;
}

static int64_t greedy_block(const hxm_sound *s, uint32_t at, uint32_t count, int *idx, uint8_t *out) {
    int32_t pred = sample(s, at);
    out[0] = (uint8_t)pred; out[1] = (uint8_t)(pred >> 8); out[2] = (uint8_t)*idx; out[3] = 0;
    int64_t err = 0;
    for (uint32_t j = 1; j < count; j++) {
        int32_t x = sample(s, at + j);
        int have_y = j + 1 < count;
        int n = greedy_code(pred, *idx, x, have_y, have_y ? sample(s, at + j + 1) : 0);
        ima_nib(&pred, idx, n);
        err += (int64_t)(x - pred) * (x - pred);
        uint8_t *b = &out[4 + (j - 1) / 2];
        if ((j - 1) & 1) *b = (uint8_t)(*b | n << 4);
        else *b = (uint8_t)n;
    }
    return err;
}

/* Best: a search through one block over step sizes: at every sample, for each of
 * the 89 step sizes, the path with the least squared error so far that ends
 * there (a Viterbi trellis on the step size; the sample values ride along).
 * Every block may also start at any step size: the header says which, so it
 * costs nothing. Then follow the best path back. */
#define NIDX 89
typedef struct { int32_t pred; int64_t err; uint8_t from, code; } tstate;   /* from: the step size before */

/* one block of `count` samples from `at` into out; trail holds (count - 1) * NIDX states */
static int64_t encode_block(const hxm_sound *s, uint32_t at, uint32_t count, uint8_t *out, tstate *trail) {
    int32_t x0 = sample(s, at);
    out[0] = (uint8_t)x0; out[1] = (uint8_t)(x0 >> 8); out[2] = 0; out[3] = 0;
    if (count == 1) return 0;
    tstate start[NIDX];
    for (int i = 0; i < NIDX; i++) start[i] = (tstate){ x0, 0, 0, 0 };   /* the header's exact sample, any step size */
    const tstate *cur = start;
    for (uint32_t j = 1; j < count; j++) {
        int32_t x = sample(s, at + j);
        tstate *nxt = trail + (size_t)(j - 1) * NIDX;
        for (int i = 0; i < NIDX; i++) nxt[i].err = INT64_MAX;
        for (int k = 0; k < NIDX; k++) {
            if (cur[k].err == INT64_MAX) continue;
            for (int n = 0; n < 16; n++) {
                int32_t p = cur[k].pred;
                int i = k;
                ima_nib(&p, &i, n);
                int64_t e = cur[k].err + (int64_t)(x - p) * (x - p);
                if (e < nxt[i].err) nxt[i] = (tstate){ p, e, (uint8_t)k, (uint8_t)n };
            }
        }
        cur = nxt;
    }
    int k = 0;
    for (int i = 1; i < NIDX; i++) if (cur[i].err < cur[k].err) k = i;
    int64_t err = cur[k].err;
    for (uint32_t j = count - 1; j >= 1; j--) {        /* back along the best path */
        const tstate *st = &trail[(size_t)(j - 1) * NIDX + k];
        uint8_t *b = &out[4 + (j - 1) / 2];
        if ((j - 1) & 1) *b = (uint8_t)((*b & 15) | st->code << 4);
        else *b = (uint8_t)((*b & 0xF0) | st->code);
        k = st->from;
    }
    out[2] = (uint8_t)k;                               /* the step size it started at */
    return err;
}

int hxm_ima_pack(const hxm_sound *s, uint16_t block_align, int effort, void *out, size_t cap, hxm_sound *packed) {
    if (!s || !out || !packed || !s->data || !s->frames) return -1;
    if ((s->format != HXM_U8 && s->format != HXM_S16) || (s->channels != 1 && s->channels != 2)) return -1;
    uint32_t B = align_of(block_align), spb = (B - 4) * 2 + 1;
    if (B > 0x1FFF || cap < hxm_ima_size(s->frames, (uint16_t)B)) return -1;
    tstate *trail = effort ? malloc(sizeof *trail * (size_t)spb * NIDX) : NULL;
    if (effort && !trail) return -1;
    uint8_t *o = out;
    int idx = 0;
    if (!effort) {                                     /* the first block's step size: whichever does it best */
        uint32_t count = s->frames < spb ? s->frames : spb;
        int64_t best = INT64_MAX;
        static const int tries[] = { 0, 8, 16, 24, 32, 40, 48, 56, 64, 72, 80, 88 };
        uint8_t tmp[0x2000];
        for (int t = 0; t < 12; t++) {
            int i = tries[t];
            int64_t e = greedy_block(s, 0, count, &i, tmp);
            if (e < best) { best = e; idx = tries[t]; }
        }
    }
    for (uint32_t at = 0; at < s->frames; at += spb) {
        uint32_t count = s->frames - at < spb ? s->frames - at : spb;
        if (effort) encode_block(s, at, count, o, trail);
        else greedy_block(s, at, count, &idx, o);     /* the step size carries on from block to block */
        o += count == spb ? B : 4 + count / 2;          /* a short last block: count - 1 codes */
    }
    free(trail);
    hxm_sound p = *s;
    p.data = out;
    p.format = HXM_IMA;
    p.channels = 1;
    p.block_align = (uint16_t)B;
    *packed = p;
    return 0;
}

static void w16(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void w32(uint8_t *p, uint32_t v) { w16(p, v & 0xFFFF); w16(p + 2, v >> 16); }

size_t hxm_ima_wav(const hxm_sound *s, void *out, size_t cap) {
    if (!s || s->format != HXM_IMA || !s->frames) return 0;
    uint32_t B = s->block_align, spb = (B - 4) * 2 + 1;
    uint32_t data = (uint32_t)hxm_ima_size(s->frames, (uint16_t)B), pad = data & 1;
    uint32_t smpl = s->loop ? 8 + 60 : 0;
    uint32_t total = 12 + 8 + 20 + 8 + 4 + 8 + data + pad + smpl;
    if (!out || cap < total) return total;
    uint8_t *p = out;
    memcpy(p, "RIFF", 4); w32(p + 4, total - 8); memcpy(p + 8, "WAVE", 4); p += 12;
    memcpy(p, "fmt ", 4); w32(p + 4, 20);                 /* IMA's fmt: cbSize 2, samples a block */
    w16(p + 8, 0x11); w16(p + 10, 1); w32(p + 12, s->rate);
    w32(p + 16, (uint32_t)((uint64_t)s->rate * B / spb)); w16(p + 20, B); w16(p + 22, 4); w16(p + 24, 2); w16(p + 26, spb);
    p += 28;
    memcpy(p, "fact", 4); w32(p + 4, 4); w32(p + 8, s->frames); p += 12;
    memcpy(p, "data", 4); w32(p + 4, data); memcpy(p + 8, s->data, data); p += 8 + data;
    if (pad) *p++ = 0;
    if (s->loop) {
        memset(p, 0, 68);
        memcpy(p, "smpl", 4); w32(p + 4, 60);
        w32(p + 8 + 12, 60);                            /* MIDI unity note */
        w32(p + 8 + 28, 1);                             /* one loop */
        uint32_t end = s->loop_end ? s->loop_end : s->frames;
        w32(p + 8 + 36 + 8, s->loop_start); w32(p + 8 + 36 + 12, end - 1);
        w32(p + 8 + 36 + 20, s->repeats ? (uint32_t)s->repeats + 1 : 0);
        p += 68;
    }
    return total;
}
