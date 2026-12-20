/* tests/wav.c -- hxm_wav on WAVs built here: formats, chunk walking,
 * loops, what it refuses; and a 16-bit stereo one played through the mixer
 * comes out exactly. Files named in HXMIX_WAVS (paths, a space between) are
 * checked too (they must parse and play), e.g. ones ffmpeg wrote. hxci tests. */
#define HXTESTS_IMPLEMENTATION
#define HXTESTS_SUITE "wav"
#include "hxtests.h"
#include "hxm_wav.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* a check with a message: hxci records the expression and its place, and the message as a note */
#define CHECK(c, ...) do { int ok_ = (c) ? 1 : 0; if (!ok_) hxtests_note(__VA_ARGS__); \
                           HXTESTS_CHECK_(hxtests_check_(0, ok_, #c, __FILE__, __LINE__)); } while (0)

static uint8_t buf[1 << 16];
static size_t len;

static void put(const void *p, size_t n) { memcpy(buf + len, p, n); len += n; }
static void put16(uint32_t v) { uint8_t b[2] = { (uint8_t)v, (uint8_t)(v >> 8) }; put(b, 2); }
static void put32(uint32_t v) { put16(v & 0xFFFF); put16(v >> 16); }
static void chunk(const char *id, const void *p, uint32_t n) { put(id, 4); put32(n); put(p, n); if (n & 1) { uint8_t z = 0; put(&z, 1); } }
static void begin(void) { len = 0; put("RIFF", 4); put32(0); put("WAVE", 4); }
static void finish(void) { uint32_t n = (uint32_t)len - 8; memcpy(buf + 4, &n, 4); }   /* little-endian host */

static void fmt(uint32_t tag, uint32_t ch, uint32_t rate, uint32_t align, uint32_t bits) {
    uint8_t f[16];
    size_t save = len;
    len = 0;
    uint8_t tmp[64];
    memcpy(tmp, buf, sizeof tmp);
    put16(tag); put16(ch); put32(rate); put32(rate * align); put16(align); put16(bits);
    memcpy(f, buf, 16);
    memcpy(buf, tmp, sizeof tmp);
    len = save;
    chunk("fmt ", f, 16);
}

static void smpl(uint32_t start, uint32_t last, uint32_t plays) {
    uint32_t s[15] = { 0, 0, 0, 60, 0, 0, 0, 1, 0, 0, 0, start, last, 0, plays };
    chunk("smpl", s, sizeof s);
}

/* 16-bit stereo, 22050 Hz, with an odd-length chunk before the data */
HXTEST(pcm16_stereo) {
    hxm_sound s;
    static int16_t pcm[2 * 3000];
    for (int i = 0; i < 3000; i++) { pcm[2 * i] = 7000; pcm[2 * i + 1] = -5000; }
    begin();
    fmt(1, 2, 22050, 4, 16);
    chunk("LIST", "odd", 3);
    chunk("data", pcm, sizeof pcm);
    finish();
    CHECK(hxm_wav(buf, len, &s) == HXM_WAV_OK, "16-bit stereo parses");
    CHECK(s.format == HXM_S16 && s.channels == 2 && s.rate == 22050 && s.frames == 3000 && !s.loop &&
          s.volume == HXM_UNITY, "16-bit stereo: format %d ch %d rate %u frames %u", s.format, s.channels, s.rate, s.frames);
    hxm_config c;
    hxm_config_default(&c, 22050);
    hxmix *m = hxm_create(&c);
    int n = hxm_sound_add(m, &s);
    CHECK(n >= 0 && hxm_play(m, n, NULL), "it plays");
    static int16_t out[2 * 1000];
    hxm_render(m, out, 1000);
    CHECK(out[2 * 500] == 7000 && out[2 * 500 + 1] == -5000, "and comes out exactly: %d %d", out[1000], out[1001]);
    hxm_destroy(m);
}

/* 8-bit mono with a loop played 3 times in all */
HXTEST(pcm8_mono_loop) {
    hxm_sound s;
    static uint8_t pcm[1001];
    memset(pcm, 200, sizeof pcm);
    begin();
    fmt(1, 1, 8000, 1, 8);
    chunk("data", pcm, sizeof pcm);   /* odd: padded */
    smpl(100, 899, 3);
    finish();
    CHECK(hxm_wav(buf, len, &s) == HXM_WAV_OK, "8-bit parses");
    CHECK(s.format == HXM_U8 && s.channels == 1 && s.frames == 1001, "8-bit: format %d frames %u", s.format, s.frames);
    CHECK(s.loop && s.loop_start == 100 && s.loop_end == 900 && s.repeats == 2, "loop %d %u..%u, %d repeats",
          s.loop, s.loop_start, s.loop_end, s.repeats);
    begin(); fmt(1, 1, 8000, 1, 8); chunk("data", pcm, sizeof pcm); smpl(100, 899, 0); finish();
    CHECK(hxm_wav(buf, len, &s) == HXM_WAV_OK && s.loop && s.repeats == 0, "play count 0 loops for ever");
    begin(); fmt(1, 1, 8000, 1, 8); chunk("data", pcm, sizeof pcm); smpl(100, 899, 1); finish();
    CHECK(hxm_wav(buf, len, &s) == HXM_WAV_OK && !s.loop, "play count 1 doesn't loop");
    begin(); fmt(1, 1, 8000, 1, 8); chunk("data", pcm, sizeof pcm); smpl(900, 5000, 0); finish();
    CHECK(hxm_wav(buf, len, &s) == HXM_WAV_OK && !s.loop, "a loop past the end is ignored");
}

/* IMA ADPCM: 36-byte blocks of 65 samples; frames from fact, else from the blocks */
HXTEST(ima_adpcm) {
    hxm_sound s;
    static uint8_t ima[36 * 3 + 10];
    memset(ima, 0x11, sizeof ima);
    for (int b = 0; b < 3; b++) { ima[36 * b] = 0; ima[36 * b + 1] = 0; ima[36 * b + 2] = 10; ima[36 * b + 3] = 0; }
    begin();
    fmt(0x11, 1, 22050, 36, 4);
    chunk("data", ima, 36 * 3);
    finish();
    CHECK(hxm_wav(buf, len, &s) == HXM_WAV_OK && s.format == HXM_IMA && s.block_align == 36 && s.frames == 195,
          "IMA: format %d align %u frames %u", s.format, s.block_align, s.frames);
    begin();
    fmt(0x11, 1, 22050, 36, 4);
    uint32_t f = 150;
    chunk("fact", &f, 4);
    chunk("data", ima, 36 * 3);
    finish();
    CHECK(hxm_wav(buf, len, &s) == HXM_WAV_OK && s.frames == 150, "IMA frames from fact: %u", s.frames);
    begin();
    fmt(0x11, 1, 22050, 36, 4);
    chunk("data", ima, 36 * 3 + 10);
    finish();
    CHECK(hxm_wav(buf, len, &s) == HXM_WAV_OK && s.frames == 195 + 1 + 12, "a short last block: %u", s.frames);
    hxm_config c;
    hxm_config_default(&c, 22050);
    hxmix *m = hxm_create(&c);
    CHECK(hxm_sound_add(m, &s) >= 0, "the mixer takes it");
    hxm_destroy(m);
}

/* WAVE_FORMAT_EXTENSIBLE with a PCM sub-format */
HXTEST(extensible) {
    hxm_sound s;
    static int16_t pcm[100];
    uint8_t ext[40] = { 0xFE, 0xFF, 1, 0 };
    uint32_t rate = 44100;
    memcpy(ext + 4, &rate, 4);
    ext[12] = 2; ext[14] = 16; ext[16] = 22; ext[24] = 1;   /* block align, bits, cbSize, sub-format PCM */
    begin();
    chunk("fmt ", ext, 40);
    chunk("data", pcm, sizeof pcm);
    finish();
    CHECK(hxm_wav(buf, len, &s) == HXM_WAV_OK && s.format == HXM_S16 && s.rate == 44100 && s.frames == 100,
          "extensible PCM: format %d rate %u frames %u", s.format, s.rate, s.frames);
}

/* what it refuses */
HXTEST(refuses) {
    hxm_sound s;
    static int16_t pcm[100];
    CHECK(hxm_wav("RIFX....WAVE", 12, &s) == HXM_WAV_NOT_WAV, "not RIFF");
    CHECK(hxm_wav("RIFF", 4, &s) == HXM_WAV_NOT_WAV, "too short");
    begin(); fmt(3, 1, 48000, 4, 32); chunk("data", pcm, sizeof pcm); finish();
    CHECK(hxm_wav(buf, len, &s) == HXM_WAV_FORMAT, "float");
    begin(); fmt(1, 1, 48000, 3, 24); chunk("data", pcm, sizeof pcm); finish();
    CHECK(hxm_wav(buf, len, &s) == HXM_WAV_FORMAT, "24-bit");
    begin(); fmt(0x11, 2, 22050, 72, 4); chunk("data", pcm, sizeof pcm); finish();
    CHECK(hxm_wav(buf, len, &s) == HXM_WAV_FORMAT, "stereo ADPCM");
    begin(); fmt(1, 6, 48000, 12, 16); chunk("data", pcm, sizeof pcm); finish();
    CHECK(hxm_wav(buf, len, &s) == HXM_WAV_FORMAT, "5.1");
    begin(); fmt(1, 1, 48000, 2, 16); finish();
    CHECK(hxm_wav(buf, len, &s) == HXM_WAV_NO_DATA, "no data chunk");
    begin(); fmt(1, 1, 48000, 2, 16); chunk("data", pcm, 1); finish();
    CHECK(hxm_wav(buf, len, &s) == HXM_WAV_NO_DATA, "no whole frame");
    begin(); fmt(1, 1, 48000, 2, 16); chunk("data", pcm, sizeof pcm); finish();
    CHECK(hxm_wav(buf, len - 50, &s) == HXM_WAV_OK && s.frames == 75, "cut short: takes what's there (%u)", s.frames);
    for (size_t cut = 0; cut < len; cut++) hxm_wav(buf, cut, &s);    /* every truncation: no crash (ASan) */
}

/* files from elsewhere: they parse, and the mixer takes them */
HXTEST(files_given) {
    hxm_sound s;
    const char *list = getenv("HXMIX_WAVS");
    if (!list || !*list) { hxtests_note("no HXMIX_WAVS: no files of your own to check"); return; }
    char names[4096];
    snprintf(names, sizeof names, "%s", list);
    for (char *path = strtok(names, " "); path; path = strtok(NULL, " ")) {
        FILE *f = fopen(path, "rb");
        static uint8_t fb[1 << 24];
        size_t n = f ? fread(fb, 1, sizeof fb, f) : 0;
        if (f) fclose(f);
        int e = hxm_wav(fb, n, &s);
        CHECK(e == HXM_WAV_OK, "%s: %s", path, hxm_wav_error(e));
        if (e) continue;
        hxm_config c;
        hxm_config_default(&c, 48000);
        hxmix *m = hxm_create(&c);
        CHECK(hxm_sound_add(m, &s) >= 0, "%s: the mixer takes it", path);
        hxtests_note("%s: %s %d ch, %u Hz, %u frames", path, s.format == HXM_IMA ? "IMA" : s.format == HXM_S16 ? "16-bit" : "8-bit",
               s.channels, s.rate, s.frames);
        hxm_destroy(m);
    }
}

HXTESTS_MAIN()
