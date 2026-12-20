/* ============================================================
 *  output.c -- the output stage (hxm_config.output_stage): bus levels,
 *  voice clarity, loudness equalization and the limiter, each measured
 *  from rendered sound. Tones are looped single periods at 48 kHz. Each
 *  is an hxci test (hxtests.h), run in its own process.
 *
 *  Public domain (CC0). No warranty.
 * ============================================================ */
#define HXTESTS_IMPLEMENTATION
#define HXTESTS_SUITE "output"
#include "hxtests.h"
#include "hxmix.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* a check with a message: hxci records the expression and its place, and the message as a note */
#define CHECK(c, ...) do { int ok_ = (c) ? 1 : 0; if (!ok_) hxtests_note(__VA_ARGS__); \
                           HXTESTS_CHECK_(hxtests_check_(0, ok_, #c, __FILE__, __LINE__)); } while (0)

#define RATE 48000
static int16_t t2k[24], t200[240], t300[160];      /* one period each */
static int16_t buf[RATE * 2];

static void tone(int16_t *p, int n, double amp) {
    for (int i = 0; i < n; i++) p[i] = (int16_t)(amp * sin(2 * 3.14159265358979 * i / n));
}

static int add(hxmix *m, int16_t *p, int n) {
    hxm_sound s;
    memset(&s, 0, sizeof s);
    s.data = p; s.frames = (uint32_t)n; s.format = HXM_S16; s.channels = 1; s.rate = RATE;
    s.loop = 1; s.volume = HXM_UNITY;
    return hxm_sound_add(m, &s);
}

static hxm_id play(hxmix *m, int snd, int bus, uint16_t vol) {
    hxm_play_opts o;
    memset(&o, 0, sizeof o);
    o.set = HXM_SET_BUS | HXM_SET_VOLUME; o.bus = (uint8_t)bus; o.volume = vol;
    return hxm_play(m, snd, &o);
}

static hxmix *mixer(int stage) {
    hxm_config c;
    hxm_config_default(&c, RATE);
    c.echo_max_frames = 0; c.reverb = 0;
    c.output_stage = (uint8_t)stage;
    return hxm_create(&c);
}

/* the left side's RMS over n frames rendered now */
static double rms(hxmix *m, int n) {
    double s = 0;
    hxm_render(m, buf, (uint32_t)n);
    for (int i = 0; i < n; i++) s += (double)buf[2 * i] * buf[2 * i];
    return sqrt(s / n);
}

/* the left side's amplitude at one frequency (Goertzel) over n frames rendered now */
static double at(hxmix *m, int n, double hz) {
    double w = 2 * 3.14159265358979 * hz / RATE, cw = 2 * cos(w), s1 = 0, s2 = 0;
    hxm_render(m, buf, (uint32_t)n);
    for (int i = 0; i < n; i++) { double s0 = buf[2 * i] + cw * s1 - s2; s2 = s1; s1 = s0; }
    return 2 * sqrt(s1 * s1 + s2 * s2 - cw * s1 * s2) / n;
}

static double db(double a, double b) { return 20 * log10(a / b); }

static hxm_output unity(void) {
    hxm_output o;
    memset(&o, 0, sizeof o);
    for (int b = 0; b < HXM_BUSES; b++) o.level[b] = HXM_UNITY;
    return o;
}

static void tones(void) { tone(t2k, 24, 6000); tone(t200, 240, 6000); tone(t300, 160, 6000); }

/* the stage refused without one, transparent when off, and the bus levels */
HXTEST(bus_levels) {
    tones();
    hxmix *m = mixer(0);
    hxm_output o = unity();
    CHECK(m && hxm_output_set(m, &o) == -1, "a mixer made without an output stage refuses its settings");
    int a = add(m, t2k, 24);
    play(m, a, HXM_BUS_MUSIC, HXM_UNITY);
    double plain = (rms(m, 4800), rms(m, 4800));
    hxm_destroy(m);

    m = mixer(1);
    a = add(m, t2k, 24);
    int b = add(m, t200, 240);
    play(m, a, HXM_BUS_MUSIC, HXM_UNITY);
    double staged = (rms(m, 4800), rms(m, 4800));
    CHECK(fabs(db(staged, plain)) < 0.1, "with every stage off and unity levels it sounds as without one (%.3f dB)",
          db(staged, plain));
    o.level[HXM_BUS_MUSIC] = 128;
    hxm_output_set(m, &o);
    double half = (rms(m, 4800), rms(m, 4800));
    CHECK(fabs(db(half, staged) + 6.02) < 0.2, "the music bus at half its level: 6 dB down (%.2f)", db(half, staged));
    o.level[HXM_BUS_MUSIC] = 0;
    hxm_output_set(m, &o);
    CHECK((rms(m, 4800), rms(m, 4800)) == 0, "at none: silent");
    play(m, b, HXM_BUS_EFFECTS, HXM_UNITY);
    CHECK((rms(m, 4800), rms(m, 4800)) > 1000, "the effects bus still sounds");
    hxm_destroy(m);
}

/* voice clarity: a 2 kHz and a 200 Hz music tone, and a voice */
HXTEST(voice_clarity) {
    tones();
    for (int pass = 0; pass < 2; pass++) {
        double got[2][2];
        for (int clar = 0; clar < 2; clar++) {
            hxmix *m = mixer(1);
            int a = add(m, pass ? t200 : t2k, pass ? 240 : 24);
            int v = add(m, t300, 160);
            hxm_output o = unity();
            o.clarity_db = clar ? 12 : 0;
            hxm_output_set(m, &o);
            play(m, a, HXM_BUS_MUSIC, HXM_UNITY);
            rms(m, 9600);
            got[clar][0] = at(m, 4800, pass ? 200 : 2000);
            play(m, v, HXM_BUS_VOICE, HXM_UNITY);
            rms(m, 9600);
            got[clar][1] = at(m, 4800, pass ? 200 : 2000);
            hxm_destroy(m);
        }
        if (!pass) {
            CHECK(fabs(db(got[1][0], got[0][0])) < 0.2, "voice clarity does nothing while no voice sounds (%.2f dB)",
                  db(got[1][0], got[0][0]));
            CHECK(db(got[1][1], got[0][1]) < -9 && db(got[1][1], got[0][1]) > -14,
                  "with a voice, a 2 kHz music tone dips about 12 dB (%.1f)", db(got[1][1], got[0][1]));
        } else
            CHECK(db(got[1][1], got[0][1]) > -2.5, "a 200 Hz one hardly (%.1f dB)", db(got[1][1], got[0][1]));
    }
}

/* loudness: a quiet mix comes up, a loud one down */
HXTEST(loudness) {
    tones();
    hxmix *m = mixer(1);
    hxm_output o = unity(); o.loudness = 1;
    hxm_output_set(m, &o);
    int a = add(m, t200, 240);
    play(m, a, HXM_BUS_MUSIC, 16);              /* -24 dB: about -38 dBFS RMS */
    rms(m, 480);                                /* past the master's ramp in */
    double q0 = rms(m, 960);
    for (int i = 0; i < 8; i++) rms(m, RATE / 2);
    double q1 = rms(m, 4800);
    CHECK(db(q1, q0) > 10 && db(q1, q0) < 12.5, "loudness equalization brings a quiet mix up, at most 12 dB (%.1f)",
          db(q1, q0));
    hxm_destroy(m);
    m = mixer(1);
    hxm_output_set(m, &o);
    a = add(m, t200, 240);
    play(m, a, HXM_BUS_MUSIC, 400);             /* about -11 dBFS RMS */
    rms(m, 480);
    double l0 = rms(m, 960);
    for (int i = 0; i < 4; i++) rms(m, RATE / 2);
    double l1 = rms(m, 4800);
    CHECK(db(l1, l0) < -4 && db(l1, l0) > -6.5, "and a loud one down, at most 6 dB (%.1f)", db(l1, l0));
    hxm_destroy(m);
}

/* the limiter: three loud tones that clip without it */
HXTEST(limiter) {
    tones();
    for (int lim = 0; lim < 2; lim++) {
        hxmix *m = mixer(1);
        hxm_output o = unity(); o.limiter = (uint8_t)lim;
        hxm_output_set(m, &o);
        int a = add(m, t2k, 24), b = add(m, t200, 240), v = add(m, t300, 160);
        play(m, a, HXM_BUS_EFFECTS, 500); play(m, b, HXM_BUS_EFFECTS, 500); play(m, v, HXM_BUS_EFFECTS, 500);
        rms(m, 4800);
        hxm_render(m, buf, RATE);
        int clipped = 0, peak = 0;
        for (int i = 0; i < 2 * RATE; i++) {
            int x = abs(buf[i]);
            if (x > peak) peak = x;
            clipped += x >= 32767;
        }
        if (!lim) CHECK(clipped > 100, "three loud tones clip without the limiter (%d samples)", clipped);
        else CHECK(clipped == 0 && peak <= 30010, "with it, none do: the peak is %d", peak);
        hxm_destroy(m);
    }
}

HXTESTS_MAIN()
