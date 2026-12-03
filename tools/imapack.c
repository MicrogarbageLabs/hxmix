/* ============================================================
 *  imapack -- pack WAV sound effects into IMA ADPCM, the way hxmix plays it.
 *
 *      imapack [-f] [-b bytes] in.wav out.wav
 *
 *  -f        fast (as packing at load time would), instead of the best search
 *  -b bytes  block size, default 256 (505 samples a block)
 *
 *  Takes 8/16-bit PCM, mono or stereo (mixed to mono); keeps the rate and a
 *  smpl loop. Prints the sizes and how close the packed sound stays to the
 *  original (signal to noise, as hxmix will decode it).
 *
 *  Public domain (CC0). No warranty.
 * ============================================================ */
#include "hxm_wav.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void *load(const char *path, size_t *n) {
    FILE *f = fopen(path, "rb");
    if (!f) return NULL;
    fseek(f, 0, SEEK_END);
    long len = ftell(f);
    fseek(f, 0, SEEK_SET);
    void *p = len > 0 ? malloc((size_t)len) : NULL;
    *n = p ? fread(p, 1, (size_t)len, f) : 0;
    fclose(f);
    return p;
}

/* sample i of a PCM sound as int16, stereo mixed as the packer mixes it */
static int32_t pcm_at(const hxm_sound *s, uint32_t i) {
    const uint8_t *d = s->data;
    if (s->format == HXM_U8)
        return s->channels == 2 ? ((int32_t)d[2 * i] + d[2 * i + 1] - 256) << 7 : ((int32_t)d[i] - 128) << 8;
    if (s->channels == 2)
        return ((int16_t)(d[4 * i] | d[4 * i + 1] << 8) + (int16_t)(d[4 * i + 2] | d[4 * i + 3] << 8)) >> 1;
    return (int16_t)(d[2 * i] | d[2 * i + 1] << 8);
}

/* the packed sound decoded as hxmix decodes it, against the original */
static double snr_of(const hxm_sound *src, const hxm_sound *p) {
    static const int step[89] = { 7, 8, 9, 10, 11, 12, 13, 14, 16, 17, 19, 21, 23, 25, 28, 31, 34, 37, 41, 45, 50, 55, 60,
        66, 73, 80, 88, 97, 107, 118, 130, 143, 157, 173, 190, 209, 230, 253, 279, 307, 337, 371, 408, 449, 494, 544, 598,
        658, 724, 796, 876, 963, 1060, 1166, 1282, 1411, 1552, 1707, 1878, 2066, 2272, 2499, 2749, 3024, 3327, 3660, 4026,
        4428, 4871, 5358, 5894, 6484, 7132, 7845, 8630, 9493, 10442, 11487, 12635, 13899, 15289, 16818, 18500, 20350,
        22385, 24623, 27086, 29794, 32767 };
    static const int adj[8] = { -1, -1, -1, -1, 2, 4, 6, 8 };
    const uint8_t *d = p->data;
    uint32_t B = p->block_align, spb = (B - 4) * 2 + 1, o = 0;
    double sig = 0, err = 0;
    for (uint32_t blk = 0; o < p->frames; blk += B) {
        int pred = (int16_t)(d[blk] | d[blk + 1] << 8), idx = d[blk + 2] > 88 ? 88 : d[blk + 2];
        for (uint32_t j = 0; j < spb && o < p->frames; j++, o++) {
            if (j) {
                int n = (d[blk + 4 + (j - 1) / 2] >> (((j - 1) & 1) * 4)) & 15, s = step[idx];
                int diff = (s >> 3) + ((n & 4) ? s : 0) + ((n & 2) ? s >> 1 : 0) + ((n & 1) ? s >> 2 : 0);
                pred += (n & 8) ? -diff : diff;
                pred = pred > 32767 ? 32767 : pred < -32768 ? -32768 : pred;
                idx += adj[n & 7];
                idx = idx < 0 ? 0 : idx > 88 ? 88 : idx;
            }
            double x = pcm_at(src, o);
            sig += x * x;
            err += (x - pred) * (x - pred);
        }
    }
    return err > 0 ? 10 * log10(sig / err) : 99;
}

int main(int argc, char **argv) {
    int effort = 1, a = 1;
    unsigned block = 256;
    for (; a < argc && argv[a][0] == '-'; a++) {
        if (!strcmp(argv[a], "-f")) effort = 0;
        else if (!strcmp(argv[a], "-b") && a + 1 < argc) block = (unsigned)atoi(argv[++a]);
        else { fprintf(stderr, "imapack: what's %s?\n", argv[a]); return 2; }
    }
    if (argc - a != 2) { fprintf(stderr, "usage: imapack [-f] [-b bytes] in.wav out.wav\n"); return 2; }
    if (block < 5 || block > 0x1FFF) { fprintf(stderr, "imapack: a block is 5 to 8191 bytes\n"); return 2; }
    size_t n;
    void *in = load(argv[a], &n);
    if (!in) { fprintf(stderr, "imapack: can't read %s\n", argv[a]); return 1; }
    hxm_sound s, p;
    int e = hxm_wav(in, n, &s);
    if (e) { fprintf(stderr, "imapack: %s: %s\n", argv[a], hxm_wav_error(e)); return 1; }
    if (s.format == HXM_IMA) { fprintf(stderr, "imapack: %s is IMA already\n", argv[a]); return 1; }
    size_t pn = hxm_ima_size(s.frames, (uint16_t)block);
    void *packed = malloc(pn);
    if (!packed || hxm_ima_pack(&s, (uint16_t)block, effort, packed, pn, &p)) { fprintf(stderr, "imapack: packing failed\n"); return 1; }
    size_t wn = hxm_ima_wav(&p, NULL, 0);
    void *w = malloc(wn);
    hxm_ima_wav(&p, w, wn);
    FILE *f = fopen(argv[a + 1], "wb");
    if (!f || fwrite(w, 1, wn, f) != wn) { fprintf(stderr, "imapack: can't write %s\n", argv[a + 1]); return 1; }
    fclose(f);
    size_t was = (size_t)s.frames * s.channels * (s.format == HXM_S16 ? 2 : 1);
    printf("%s: %u frames at %u Hz%s%s: %zu bytes of sound -> %zu (%.1f to 1), %.1f dB\n", argv[a + 1], s.frames, s.rate,
           s.channels == 2 ? ", stereo mixed to mono" : "", s.loop ? ", loop kept" : "", was, pn, (double)was / (double)pn,
           snr_of(&s, &p));
    return 0;
}
