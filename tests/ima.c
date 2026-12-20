/* tests/ima.c -- hxm_ima_pack, the IMA ADPCM encoder for effects in memory.
 *  - the mixer plays a packed sound exactly as a plain IMA decoder (written
 *    here from the format's description) reads it: so the encoder's blocks
 *    are standard and the mixer agrees with them, sample for sample;
 *  - quality: signal-to-noise on a sweep, plucks and noise bursts, against
 *    ffmpeg's own IMA encoder played through hxmix (HXMIX_IMA_FFMPEG names its
 *    WAV; the signal_wav test writes the signal for ffmpeg to encode);
 *  - sizes, short last blocks, stereo and 8-bit sources, loops carried over,
 *    the WAV it writes reads back, and what it refuses.
 *  hxci tests (hxtests.h). */
#define HXTESTS_IMPLEMENTATION
#define HXTESTS_SUITE "ima"
#include "hxtests.h"
#include "hxm_wav.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* a check with a message: hxci records the expression and its place, and the message as a note */
#define CHECK(c, ...) do { int ok_ = (c) ? 1 : 0; if (!ok_) hxtests_note(__VA_ARGS__); \
                           HXTESTS_CHECK_(hxtests_check_(0, ok_, #c, __FILE__, __LINE__)); } while (0)

#define SR 22050
#define N (SR * 2)
static int16_t src[N];

/* the format, plainly: a header sample and index, then codes low nibble first */
static void ref_decode(const uint8_t *d, uint32_t frames, uint32_t B, int16_t *out) {
    static const int step[89] = { 7, 8, 9, 10, 11, 12, 13, 14, 16, 17, 19, 21, 23, 25, 28, 31, 34, 37, 41, 45, 50, 55, 60,
        66, 73, 80, 88, 97, 107, 118, 130, 143, 157, 173, 190, 209, 230, 253, 279, 307, 337, 371, 408, 449, 494, 544, 598,
        658, 724, 796, 876, 963, 1060, 1166, 1282, 1411, 1552, 1707, 1878, 2066, 2272, 2499, 2749, 3024, 3327, 3660, 4026,
        4428, 4871, 5358, 5894, 6484, 7132, 7845, 8630, 9493, 10442, 11487, 12635, 13899, 15289, 16818, 18500, 20350,
        22385, 24623, 27086, 29794, 32767 };
    static const int adj[16] = { -1, -1, -1, -1, 2, 4, 6, 8, -1, -1, -1, -1, 2, 4, 6, 8 };
    uint32_t spb = (B - 4) * 2 + 1, o = 0;
    for (uint32_t blk = 0; o < frames; blk += B) {
        int pred = (int16_t)(d[blk] | d[blk + 1] << 8), idx = d[blk + 2];
        out[o++] = (int16_t)pred;
        for (uint32_t j = 0; j + 1 < spb && o < frames; j++) {
            int n = (d[blk + 4 + j / 2] >> ((j & 1) * 4)) & 15, s = step[idx];
            int diff = (s >> 3) + ((n & 4) ? s : 0) + ((n & 2) ? s >> 1 : 0) + ((n & 1) ? s >> 2 : 0);
            pred += (n & 8) ? -diff : diff;
            pred = pred > 32767 ? 32767 : pred < -32768 ? -32768 : pred;
            idx += adj[n];
            idx = idx < 0 ? 0 : idx > 88 ? 88 : idx;
            out[o++] = (int16_t)pred;
        }
    }
}

/* play s through a mixer at its own rate, centre, unity: frames out, left channel */
static void play(const hxm_sound *s, int16_t *out, uint32_t frames) {
    hxm_config c;
    hxm_config_default(&c, SR);
    c.reverb = 0; c.echo_max_frames = 0;
    hxmix *m = hxm_create(&c);
    hxm_play(m, hxm_sound_add(m, s), NULL);
    static int16_t st[2 * (N + 64)];
    hxm_render(m, st, frames);
    for (uint32_t i = 0; i < frames; i++) out[i] = st[2 * i];
    hxm_destroy(m);
}

/* the mixer's output lags its input by a few frames (the interpolator's taps) */
static int lag_of(const int16_t *a, const int16_t *b, uint32_t n) {
    int best = 0;
    long long be = -1;
    for (int L = 0; L < 8; L++) {
        long long e = 0;
        for (uint32_t i = 100; i < n - 8; i++) e += (long long)(a[i] - b[i + L]) * (a[i] - b[i + L]);
        if (be < 0 || e < be) { be = e; best = L; }
    }
    return best;
}

static double snr(const int16_t *ref, const int16_t *got, uint32_t n) {
    double s = 0, e = 0;
    for (uint32_t i = 0; i < n; i++) { s += (double)ref[i] * ref[i]; e += (double)(ref[i] - got[i]) * (ref[i] - got[i]); }
    return e > 0 ? 10 * log10(s / e) : 999;
}

/* the test signal: a sweep, then plucks, then noise bursts (the kinds of things effects are), as a sound */
static hxm_sound test_signal(void) {
    uint32_t r = 7;
    for (int i = 0; i < N; i++) {
        double t = (double)i / SR, v;
        if (i < N / 3) v = 0.6 * sin(2 * 3.14159265 * (100 + 3000 * t) * t);
        else if (i < 2 * N / 3) { double u = fmod(t, 0.25); v = 0.8 * exp(-u * 12) * sin(2 * 3.14159265 * 440 * u * (1 + (int)(t * 4) % 3)); }
        else { r = r * 1664525u + 1013904223u; double u = fmod(t, 0.2); v = (u < 0.05 ? 0.5 : 0.02) * ((double)(r >> 8) / (1 << 23) - 1); }
        src[i] = (int16_t)(v * 32767);
    }
    hxm_sound s = { .data = src, .frames = N, .format = HXM_S16, .channels = 1, .rate = SR, .volume = HXM_UNITY };
    return s;
}

/* the best quality's signal-to-noise over the whole signal */
static double best_snr(void) {
    hxm_sound s = test_signal(), p;
    size_t n = hxm_ima_size(N, 0);
    uint8_t *mem = malloc(n);
    static int16_t ref[N];
    hxm_ima_pack(&s, 0, 1, mem, n, &p);
    ref_decode(mem, N, 256, ref);
    free(mem);
    return snr(src, ref, N);
}

/* the test signal as a 16-bit WAV in this test's folder, for other encoders (ffmpeg) to compare with */
HXTEST(signal_wav, .outputs = 1) {
    test_signal();
    char path[1024];
    snprintf(path, sizeof path, "%s/signal.wav", hxtests_dir());
    FILE *f = fopen(path, "wb");
    HXREQUIRE(f);
    uint32_t d = N * 2, riff = 36 + d, rate = SR, bps = SR * 2, f16 = 16;
    uint16_t one = 1, two = 2, bits = 16;
    fwrite("RIFF", 1, 4, f); fwrite(&riff, 4, 1, f); fwrite("WAVEfmt ", 1, 8, f); fwrite(&f16, 4, 1, f);
    fwrite(&one, 2, 1, f); fwrite(&one, 2, 1, f); fwrite(&rate, 4, 1, f); fwrite(&bps, 4, 1, f);
    fwrite(&two, 2, 1, f); fwrite(&bits, 2, 1, f); fwrite("data", 1, 4, f); fwrite(&d, 4, 1, f);
    fwrite(src, 2, N, f);
    fclose(f);
    hxtests_note("%s", path);
}

/* best: the mixer plays a packed sound exactly as the format reads, and it sounds good enough */
HXTEST(best) {
    hxm_sound s = test_signal();
    size_t n = hxm_ima_size(N, 0);
    uint8_t *mem = malloc(n);
    hxm_sound p;
    CHECK(hxm_ima_pack(&s, 0, 1, mem, n, &p) == 0, "packs");
    CHECK(p.format == HXM_IMA && p.channels == 1 && p.block_align == 256 && p.frames == N && p.rate == SR,
          "a packed sound: format %d align %u frames %u", p.format, p.block_align, p.frames);
    hxtests_note("%u frames: %zu bytes packed, %u as 16-bit (%.2f to 1)", N, n, N * 2, N * 2.0 / n);

    /* the packed sound, and the plain decoder's samples as 16-bit, through the same mixer:
       the same output means the mixer decodes it exactly as the format reads */
    static int16_t ref[N], mixed[N + 64], via16[N + 64];
    ref_decode(mem, N, 256, ref);
    play(&p, mixed, N + 16);
    hxm_sound r16 = s;
    r16.data = ref;
    play(&r16, via16, N + 16);
    CHECK(!memcmp(mixed, via16, sizeof(int16_t) * (N + 16)), "the mixer plays it exactly as the format reads");
    (void)lag_of;
    double q = snr(src, ref, N), qs = snr(src, ref, N / 3), qp = snr(src + N / 3, ref + N / 3, N / 3),
           qn = snr(src + 2 * N / 3, ref + 2 * N / 3, N - 2 * N / 3);
    hxtests_note("best: %.1f dB (sweep %.1f, plucks %.1f, noise %.1f)", q, qs, qp, qn);
    CHECK(qs > 24 && qp > 31 && qn > 15, "best: good enough for effects");
    free(mem);
}

/* fast: less work, a little less quality; the mixer agrees with it too */
HXTEST(fast) {
    hxm_sound s = test_signal();
    size_t n = hxm_ima_size(N, 0);
    double q = best_snr();
    uint8_t *fm = malloc(n);
    hxm_sound fp;
    static int16_t fr[N], fmix[N + 64], f16[N + 64];
    CHECK(hxm_ima_pack(&s, 0, 0, fm, n, &fp) == 0, "fast packs");
    ref_decode(fm, N, 256, fr);
    play(&fp, fmix, N + 16);
    hxm_sound r = s;
    r.data = fr;
    play(&r, f16, N + 16);
    CHECK(!memcmp(fmix, f16, sizeof(int16_t) * (N + 16)), "the mixer plays fast's exactly as the format reads");
    double fq = snr(src, fr, N), fs = snr(src, fr, N / 3), fpq = snr(src + N / 3, fr + N / 3, N / 3);
    hxtests_note("fast: %.1f dB (sweep %.1f, plucks %.1f)", fq, fs, fpq);
    CHECK(fs > 23 && fpq > 27 && fq <= q + 0.01, "fast: a little below best");
    free(fm);
}

/* every block size, and lengths that leave a short last block */
HXTEST(block_sizes) {
    hxm_sound s = test_signal(), p;
    for (uint32_t B = 36; B <= 2048; B *= 2) {
        for (uint32_t len = 1; len < 3 * B; len += B / 3 + 1) {
            hxm_sound t = s;
            t.frames = len;
            size_t sz = hxm_ima_size(len, (uint16_t)B);
            uint8_t *buf = malloc(sz + 16);
            memset(buf, 0xAA, sz + 16);
            int ok = hxm_ima_pack(&t, (uint16_t)B, (int)(len & 1), buf, sz, &p) == 0;
            int clean = 1;
            for (int k = 0; k < 16; k++) clean &= buf[sz + k] == 0xAA;
            static int16_t a[3 * 2048 * 2];
            if (ok) ref_decode(buf, len, B, a);
            CHECK(ok && clean && fabs(snr(src, a, len)) > 0, "block %u, %u frames: packs within its size (%zu)", B, len, sz);
            free(buf);
        }
    }
}

/* stereo and 8-bit sources mix down; loops and settings carry over; the WAV it writes reads back */
HXTEST(sources_and_loops) {
    hxm_sound p;
    static int16_t st[2 * 1000];
    static uint8_t u8[1000];
    for (int i = 0; i < 1000; i++) { st[2 * i] = 8000; st[2 * i + 1] = 4000; u8[i] = 192; }
    hxm_sound t = { .data = st, .frames = 1000, .format = HXM_S16, .channels = 2, .rate = 44100, .volume = 300,
                    .pan = -20, .reverb = 5, .loop = 1, .loop_start = 100, .loop_end = 900, .repeats = 3 };
    uint8_t buf[2048];
    int16_t a[1000];
    CHECK(hxm_ima_pack(&t, 0, 1, buf, sizeof buf, &p) == 0, "stereo packs");
    ref_decode(buf, 1000, 256, a);
    CHECK(abs(a[500] - 6000) < 64, "stereo mixes to the middle: %d", a[500]);
    CHECK(p.loop && p.loop_start == 100 && p.loop_end == 900 && p.repeats == 3 && p.volume == 300 && p.pan == -20 &&
          p.reverb == 5 && p.rate == 44100, "the loop and settings carry over");
    t = (hxm_sound){ .data = u8, .frames = 1000, .format = HXM_U8, .channels = 1, .rate = 8000, .volume = HXM_UNITY };
    CHECK(hxm_ima_pack(&t, 0, 1, buf, sizeof buf, &p) == 0, "8-bit packs");
    ref_decode(buf, 1000, 256, a);
    CHECK(abs(a[500] - 16384) < 64, "8-bit 192 is +16384: %d", a[500]);

    /* the WAV it writes reads back as the same sound */
    t = (hxm_sound){ .data = st, .frames = 1000, .format = HXM_S16, .channels = 2, .rate = 44100, .volume = HXM_UNITY,
                     .loop = 1, .loop_start = 100, .loop_end = 900 };
    hxm_ima_pack(&t, 0, 1, buf, sizeof buf, &p);
    size_t need = hxm_ima_wav(&p, NULL, 0);
    uint8_t *w = malloc(need);
    CHECK(hxm_ima_wav(&p, w, need) == need, "a WAV of %zu bytes", need);
    hxm_sound back;
    CHECK(hxm_wav(w, need, &back) == HXM_WAV_OK && back.format == HXM_IMA && back.frames == 1000 && back.rate == 44100 &&
          back.block_align == 256 && back.loop && back.loop_start == 100 && back.loop_end == 900 && back.repeats == 0 &&
          !memcmp(back.data, buf, hxm_ima_size(1000, 0)), "it reads back the same: frames %u loop %u..%u",
          back.frames, back.loop_start, back.loop_end);
    free(w);
    CHECK(hxm_ima_pack(&t, 0, 1, buf, 10, &p) == -1, "too small a buffer is refused");
    t.format = HXM_IMA;
    CHECK(hxm_ima_pack(&t, 0, 1, buf, sizeof buf, &p) == -1, "an IMA sound isn't packed again");
}

/* against ffmpeg's encoder (HXMIX_IMA_FFMPEG: its IMA WAV of signal_wav's signal), both played the way hxmix plays them */
HXTEST(against_ffmpeg) {
    const char *path = getenv("HXMIX_IMA_FFMPEG");
    if (!path || !*path) { hxtests_note("no HXMIX_IMA_FFMPEG: nothing to compare with"); return; }
    test_signal();
    double q = best_snr();
    FILE *f = fopen(path, "rb");
    static uint8_t fb[1 << 20];
    size_t fn = f ? fread(fb, 1, sizeof fb, f) : 0;
    if (f) fclose(f);
    hxm_sound ff;
    if (hxm_wav(fb, fn, &ff) == HXM_WAV_OK && ff.format == HXM_IMA) {
        static int16_t fd[N];
        uint32_t m = ff.frames < N ? ff.frames : N;
        ref_decode(ff.data, m, ff.block_align, fd);
        double fq = snr(src, fd, m);
        hxtests_note("ffmpeg's IMA of the same signal (%s): %.1f dB; best: %.1f dB (%+.1f)", path, fq, q, q - fq);
        CHECK(q > fq - 0.5, "about as good as ffmpeg's for hxmix, or better");
    } else hxtests_note("%s isn't an IMA WAV: nothing compared", path);
}

HXTESTS_MAIN()
