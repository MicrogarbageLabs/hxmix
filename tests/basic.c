/* ============================================================
 *  basic.c -- what the cart model doesn't cover: stereo sounds, source
 *  rates, lane reuse after a close, and the queue under threads (run
 *  the threaded build with -fsanitize=thread). Each is an hxci test
 *  (hxtests.h), run in its own process.
 *
 *  Public domain (CC0). No warranty.
 * ============================================================ */
#define HXTESTS_IMPLEMENTATION
#define HXTESTS_SUITE "basic"
#include "hxtests.h"
#include "hxmix.h"

#define _DEFAULT_SOURCE
#include <pthread.h>
#include <sched.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* a check with a message: hxci records the expression and its place, and the message as a note */
#define CHECK(c, ...) do { int ok_ = (c) ? 1 : 0; if (!ok_) hxtests_note(__VA_ARGS__); \
                           HXTESTS_CHECK_(hxtests_check_(0, ok_, #c, __FILE__, __LINE__)); } while (0)

static hxmix *mk(uint32_t rate) {
    hxm_config c;
    hxm_config_default(&c, rate);
    hxmix *m = hxm_create(&c);
    if (!m) { printf("create failed\n"); exit(2); }
    return m;
}

/* a stereo sound comes out on its own sides, exactly (constant in, constant out) */
HXTEST(stereo) {
    static int16_t pcm[2 * 4000];
    for (int i = 0; i < 4000; i++) { pcm[2 * i] = 8000; pcm[2 * i + 1] = -6000; }
    hxmix *m = mk(48000);
    hxm_sound s = { .data = pcm, .frames = 4000, .format = HXM_S16, .channels = 2,
                    .rate = 48000, .volume = HXM_UNITY };
    int n = hxm_sound_add(m, &s);
    CHECK(n == 0, "sound %d", n);
    hxm_id id = hxm_play(m, n, NULL);
    CHECK(id != 0, "play");
    static int16_t out[2 * 1000];
    hxm_render(m, out, 1000);                    /* the master ramps 0 -> 256 over 256 frames */
    CHECK(out[2 * 900] == 8000 && out[2 * 900 + 1] == -6000, "stereo %d,%d", out[1800], out[1801]);
    CHECK(hxm_active_voices(m) == 2, "voices %u", hxm_active_voices(m));
    /* pan right: the left side goes, the right stays */
    hxm_steer(m, id, HXM_UNITY, 127, HXM_RATIO(1.0));
    hxm_render(m, out, 10);
    CHECK(out[2 * 5] == (8000 * 1) >> 7 && out[2 * 5 + 1] == -6000, "panned %d,%d", out[10], out[11]);
    hxm_destroy(m);
}

/* a 24 kHz sound at 48 kHz lasts twice its frames */
HXTEST(rates) {
    static uint8_t pcm[2400];
    memset(pcm, 0xC0, sizeof pcm);
    hxmix *m = mk(48000);
    hxm_sound s = { .data = pcm, .frames = 2400, .format = HXM_U8, .channels = 1,
                    .rate = 24000, .volume = HXM_UNITY };
    int n = hxm_sound_add(m, &s);
    hxm_play(m, n, NULL);
    int16_t out[2];
    uint32_t f = 0;
    hxm_render(m, out, 1);
    while (hxm_active_voices(m) && f < 100000) { hxm_render(m, out, 1); f++; }
    CHECK(f >= 4798 && f <= 4804, "24 kHz at 48 kHz played %u frames", f);

    /* pitch override 2.0 halves it again */
    hxm_play(m, n, &(hxm_play_opts){ .set = HXM_SET_RATIO, .ratio = HXM_RATIO(2.0) });
    hxm_render(m, out, 1);
    f = 0;
    while (hxm_active_voices(m) && f < 100000) { hxm_render(m, out, 1); f++; }
    CHECK(f >= 2398 && f <= 2404, "ratio 2 played %u frames", f);
    hxm_destroy(m);
}

/* a closed lane comes back only after the render that stops its voice */
HXTEST(lanes) {
    hxm_config c;
    hxm_config_default(&c, 48000);
    c.streams = 1;
    hxmix *m = hxm_create(&c);
    hxm_stream_desc d = { HXM_S16, 2, 48000, NULL, 0, NULL, 0 };
    int l = hxm_stream_open(m, &d);
    CHECK(l == 0, "open %d", l);
    CHECK(hxm_stream_open(m, &d) == -1, "second open of a one-lane mixer");
    CHECK(hxm_stream_space(m, l) == c.stream_ring_frames, "space %u", hxm_stream_space(m, l));
    static int16_t buf[2 * 1000];
    for (int i = 0; i < 1000; i++) { buf[2 * i] = 1000; buf[2 * i + 1] = 2000; }
    CHECK(hxm_stream_write(m, l, buf, 1000) == 1000, "write");
    hxm_stream_play(m, l, HXM_UNITY, 0, 0, 0);
    static int16_t out[2 * 600];
    hxm_render(m, out, 600);
    CHECK(out[2 * 500] == 1000 && out[2 * 500 + 1] == 2000, "stream %d,%d", out[1000], out[1001]);
    CHECK(hxm_stream_position(m, l) == 602, "position %u", hxm_stream_position(m, l));
    hxm_render(m, out, 600);
    CHECK(hxm_stream_underruns(m, l) > 0, "underruns after the data ran out");
    hxm_stream_close(m, l);
    CHECK(hxm_stream_open(m, &d) == -1, "reopened before a render");
    hxm_render(m, out, 10);
    CHECK(hxm_stream_open(m, &d) == -1, "reopened one render after");
    hxm_render(m, out, 10);
    l = hxm_stream_open(m, &d);
    CHECK(l == 0, "reopen after two renders: %d", l);
    CHECK(hxm_stream_underruns(m, l) == 0 && hxm_stream_space(m, l) == c.stream_ring_frames, "fresh lane");
    hxm_destroy(m);
}

/* threads: a producer streams, another thread plays and steers, the
 * "audio thread" renders. Checks the stream arrives intact. */
static hxmix *T;
static atomic_int stop_all;
static int16_t tsnd[512];

static void *producer(void *arg) {
    int l = *(int *)arg;
    int16_t buf[2 * 256];
    uint32_t f = 0;
    while (!atomic_load(&stop_all)) {
        uint32_t n = hxm_stream_space(T, l);
        if (n > 256) n = 256;
        for (uint32_t i = 0; i < n; i++) { buf[2 * i] = (int16_t)(f + i); buf[2 * i + 1] = (int16_t)~(f + i); }
        f += hxm_stream_write(T, l, buf, n);
    }
    return NULL;
}

static void *player(void *arg) {
    int s = *(int *)arg;
    while (!atomic_load(&stop_all)) {
        hxm_id id = hxm_play(T, s, NULL);
        hxm_steer(T, id, 100, -20, HXM_RATIO(1.5));
        hxm_stop(T, id);
    }
    return NULL;
}

HXTEST(threads, .timeout_ms = 120000) {
    hxm_config c;
    hxm_config_default(&c, 48000);
    c.stream_ring_frames = 2048;
    T = hxm_create(&c);
    hxm_sound s = { .data = tsnd, .frames = 512, .format = HXM_S16, .rate = 48000, .volume = 0 };
    int sn = hxm_sound_add(T, &s);
    hxm_stream_desc d = { HXM_S16, 2, 48000, NULL, 0, NULL, 0 };
    int l = hxm_stream_open(T, &d);
    hxm_stream_play(T, l, HXM_UNITY, 0, 0, 0);
    pthread_t a, b;
    pthread_create(&a, NULL, producer, &l);
    pthread_create(&b, NULL, player, &sn);
    static int16_t out[2 * 128];
    int16_t last = 0;
    int seen = 0, bad = 0, checked = 0;
    for (int k = 0; k < 4000; k++) {
        /* like a device period: give the producer a moment to fill the ring */
        for (int w = 0; w < 2000 && hxm_stream_space(T, l) > 512; w++) sched_yield();
        hxm_render(T, out, 128);
        /* The stream is a ramp. An underrun shifts a 0 in and holds the
         * place (as the cart does), so zeros are skipped; every other frame
         * must be the one after the last. (The ramp's own 0 shows as a step
         * of 2 from -1.) */
        for (int i = 0; i < 128; i++) {
            int16_t v = out[2 * i];
            if (hxm_frames(T) < 512 || v == 0) continue;
            if (seen && v != (int16_t)(last + 1) && !(last == -1 && v == 1)) bad++;
            last = v; seen = 1; checked++;
        }
    }
    atomic_store(&stop_all, 1);
    pthread_join(a, NULL);
    pthread_join(b, NULL);
    CHECK(!bad, "stream ramp broke %d times", bad);
    CHECK(checked > 400000, "only %d stream frames checked", checked);
    hxm_destroy(T);
}

/* ---- several primed heads ------------------------------------------------
 * The "file": stream frame f holds V(f) on the left, -V(f) on the right,
 * V never 0 (0 is what an underrun plays). At 1:1 the voice plays frame f
 * at output f (the three taps a key-on fetches), and a cut shows two old
 * frames then the head's first. */
#define V(f) ((int16_t)((f) % 30000u + 1u))

static void fill_frames(int16_t *buf, uint32_t from, uint32_t n) {
    for (uint32_t i = 0; i < n; i++) { buf[2 * i] = V(from + i); buf[2 * i + 1] = (int16_t)-V(from + i); }
}

/* write what fits, from where the mixer wants it */
static uint32_t produce(hxmix *m, int l, uint32_t max) {
    static int16_t buf[2 * 4096];
    uint32_t n = hxm_stream_space(m, l);
    if (n > max) n = max;
    if (n > 4096) n = 4096;
    fill_frames(buf, hxm_stream_next_frame(m, l), n);
    return hxm_stream_write(m, l, buf, n);
}

static int16_t hd[3][2 * 2000];

HXTEST(heads) {
    hxm_config c;
    hxm_config_default(&c, 48000);
    c.stream_ring_frames = 4096;
    c.streams = 2;
    hxmix *m = hxm_create(&c);
    hxm_master(m, HXM_UNITY);
    fill_frames(hd[0], 0, 2000);
    fill_frames(hd[1], 50000, 2000);
    hxm_head H[3] = { { hd[0], 2000, 0 }, { hd[1], 2000, 50000 }, { NULL, 0, 80000 } };
    hxm_stream_desc d = { HXM_S16, 2, 48000, NULL, 0, H, 3 };
    int l = hxm_stream_open(m, &d);
    CHECK(l == 0, "open %d", l);
    CHECK(hxm_stream_next_frame(m, l) == 2000, "next frame %u", hxm_stream_next_frame(m, l));
    produce(m, l, 100000);
    hxm_stream_play(m, l, HXM_UNITY, 0, 0, 0);

    static int16_t out[2 * 4000];
    hxm_render(m, out, 3000);                      /* head 0, then the ring */
    int bad = 0;
    for (uint32_t j = 300; j < 3000; j++)
        if (out[2 * j] != V(j) || out[2 * j + 1] != -V(j)) bad++;
    CHECK(!bad, "head 0 into the ring: %d frames wrong", bad);

    /* a warm jump: the head plays at once, the producer waits for the cut */
    CHECK(hxm_stream_jump(m, l, 1) == 0, "jump");
    CHECK(hxm_stream_jump_pending(m, l), "pending");
    CHECK(hxm_stream_space(m, l) == 0, "space while pending %u", hxm_stream_space(m, l));
    CHECK(hxm_stream_write(m, l, out, 10) == 0, "a write while pending went in");
    CHECK(hxm_stream_next_frame(m, l) == 52000, "seek to %u", hxm_stream_next_frame(m, l));
    hxm_render(m, out, 64);
    CHECK(!hxm_stream_jump_pending(m, l), "still pending after a render");
    CHECK(out[2 * 2] == V(50000) && out[2 * 63] == V(50061), "the cut: %d .. %d", out[4], out[126]);
    CHECK(hxm_stream_space(m, l) == 4096 && hxm_stream_next_frame(m, l) == 52000, "fresh segment");
    produce(m, l, 100000);
    hxm_render(m, out, 3000);                      /* through head 1's end into the ring */
    bad = 0;
    for (uint32_t j = 0; j < 3000; j++) if (out[2 * j] != V(50062 + j)) bad++;
    CHECK(!bad, "head 1 into the ring: %d frames wrong", bad);
    CHECK(hxm_stream_position(m, l) == 50000 + 64 + 3000, "position %u", hxm_stream_position(m, l));
    CHECK(hxm_stream_underruns(m, l) == 0, "underruns %u", hxm_stream_underruns(m, l));

    /* a cold jump: no head, so it waits on the ring (as a stalled card would) */
    hxm_stream_jump(m, l, 2);
    CHECK(hxm_stream_next_frame(m, l) == 80000, "cold seek %u", hxm_stream_next_frame(m, l));
    hxm_render(m, out, 100);
    CHECK(hxm_stream_underruns(m, l) > 0 && out[2 * 99] == 0, "a cold jump underruns until fed");
    produce(m, l, 100000);
    hxm_render(m, out, 100);
    CHECK(out[2 * 0] == 0 && out[2 * 1] == 0 && out[2 * 2] == V(80000) && out[2 * 99] == V(80097),
          "cold resume: %d %d %d .. %d", out[0], out[2], out[4], out[198]);

    /* a jump before play picks the starting head */
    int l2 = hxm_stream_open(m, &d);
    hxm_stream_jump(m, l2, 1);
    hxm_render(m, out, 1);
    produce(m, l2, 100000);
    hxm_stream_stop(m, l);
    hxm_stream_play(m, l2, HXM_UNITY, 0, 0, 0);
    hxm_render(m, out, 10);
    CHECK(out[2 * 9] == V(50009) && out[2 * 9 + 1] == -V(50009), "started on head 1: %d", out[18]);
    hxm_destroy(m);
}

/* threads: a producer that jumps at random. Every break in the output must
 * land on a head's first frame; a 0 is an underrun; the right side is
 * always the left's negative. */
static hxmix *J;
static int16_t jh[4][2 * 1500];
static const uint32_t JAT[4] = { 0, 7000, 15000, 22000 };

static void *jumper(void *arg) {
    int l = *(int *)arg;
    uint32_t r = 7;
    while (!atomic_load(&stop_all)) {
        r = r * 1664525u + 1013904223u;
        if ((r >> 24) < 3) hxm_stream_jump(J, l, (int)((r >> 16) & 3));
        produce(J, l, 512);
        sched_yield();
    }
    return NULL;
}

HXTEST(heads_threads, .timeout_ms = 120000) {
    hxm_config c;
    hxm_config_default(&c, 48000);
    c.stream_ring_frames = 2048;
    J = hxm_create(&c);
    hxm_master(J, HXM_UNITY);
    hxm_head H[4];
    for (int k = 0; k < 4; k++) {
        fill_frames(jh[k], JAT[k], 1500);
        H[k] = (hxm_head){ jh[k], 1500, JAT[k] };
    }
    hxm_stream_desc d = { HXM_S16, 2, 48000, NULL, 0, H, 4 };
    int l = hxm_stream_open(J, &d);
    hxm_stream_play(J, l, HXM_UNITY, 0, 0, 0);
    atomic_store(&stop_all, 0);
    pthread_t a;
    pthread_create(&a, NULL, jumper, &l);
    static int16_t out[2 * 128];
    int16_t last = 0;
    int seen = 0, bad = 0, lr = 0, cuts = 0;
    for (int k = 0; k < 6000; k++) {
        hxm_render(J, out, 128);
        for (int i = 0; i < 128; i++) {
            int16_t v = out[2 * i];
            if (hxm_frames(J) < 512) continue;
            if (out[2 * i + 1] != -v) lr++;
            if (v == 0) continue;
            if (seen && v != (int16_t)(last == 30000 ? 1 : last + 1)) {
                int head = 0;
                for (int h = 0; h < 4; h++) if (v == V(JAT[h])) head = 1;
                if (head) cuts++; else { bad++; printf("break: render %d frame %d: last %d then %d (prev outs %d %d %d)\n", k, i, last, v, i>2?out[2*i-6]:-1, i>1?out[2*i-4]:-1, i>0?out[2*i-2]:-1); }
            }
            last = v; seen = 1;
        }
    }
    atomic_store(&stop_all, 1);
    pthread_join(a, NULL);
    CHECK(!bad, "%d breaks not at a head", bad);
    CHECK(!lr, "left and right apart %d times", lr);
    CHECK(cuts > 50, "only %d cuts", cuts);
    hxtests_note("heads under threads: %d cuts, underruns %u", cuts, hxm_stream_underruns(J, l));
    hxm_destroy(J);
}

/* pause: the stream fades out in 32 frames, stays silent and holds its position,
 * then fades back in from where it stopped; and a lane paused before it plays */
HXTEST(pause) {
    hxm_config c;
    hxm_config_default(&c, 48000);
    c.streams = 1;
    c.stream_ring_frames = 8192;
    hxmix *m = hxm_create(&c);
    hxm_stream_desc d = { HXM_S16, 2, 48000, NULL, 0, NULL, 0 };
    int l = hxm_stream_open(m, &d);
    static int16_t buf[2 * 8000], out[2 * 600];
    for (int i = 0; i < 8000; i++) { buf[2 * i] = 1000; buf[2 * i + 1] = 2000; }
    hxm_stream_write(m, l, buf, 8000);
    hxm_stream_play(m, l, HXM_UNITY, 0, 0, 0);
    hxm_render(m, out, 500);
    CHECK(out[2 * 499] == 1000, "playing: %d", out[2 * 499]);
    hxm_stream_pause(m, l, 1);
    hxm_render(m, out, 100);
    int fading = out[2 * 10] > 0 && out[2 * 10] < 1000, quiet = out[2 * 40] == 0 && out[2 * 99] == 0;
    CHECK(fading && quiet, "fades out then silent: %d %d %d", out[2 * 10], out[2 * 40], out[2 * 99]);
    uint32_t at = hxm_stream_position(m, l);
    hxm_render(m, out, 600);
    int any = 0;
    for (int i = 0; i < 600; i++) any |= out[2 * i] | out[2 * i + 1];
    CHECK(!any && hxm_stream_position(m, l) == at, "paused: silent and still (%u then %u)", at, hxm_stream_position(m, l));
    CHECK(at > 500 && at < 540, "it stopped about the fade's length after the pause: %u", at);
    hxm_stream_pause(m, l, 0);
    hxm_render(m, out, 100);
    CHECK(out[2 * 10] > 0 && out[2 * 10] < 1000 && out[2 * 99] == 1000, "fades back in: %d %d", out[2 * 10], out[2 * 99]);
    CHECK(hxm_stream_position(m, l) == at + 100, "and goes on from where it was: %u", hxm_stream_position(m, l));
    hxm_stream_close(m, l);
    hxm_render(m, out, 10); hxm_render(m, out, 10);

    /* paused before it plays: it starts silent and in place; a close clears the pause */
    l = hxm_stream_open(m, &d);
    hxm_stream_write(m, l, buf, 4000);
    hxm_stream_pause(m, l, 1);
    hxm_stream_play(m, l, HXM_UNITY, 0, 0, 0);
    hxm_render(m, out, 200);
    CHECK(hxm_stream_position(m, l) < 40, "paused from the start: position %u", hxm_stream_position(m, l));
    hxm_stream_pause(m, l, 0);
    hxm_render(m, out, 200);
    CHECK(out[2 * 199] == 1000, "then plays: %d", out[2 * 199]);
    hxm_stream_close(m, l);
    hxm_render(m, out, 10); hxm_render(m, out, 10);
    l = hxm_stream_open(m, &d);
    hxm_stream_write(m, l, buf, 4000);
    hxm_stream_play(m, l, HXM_UNITY, 0, 0, 0);
    hxm_render(m, out, 100);
    CHECK(out[2 * 99] == 1000, "a reopened lane isn't paused: %d", out[2 * 99]);
    hxm_destroy(m);
}

HXTESTS_MAIN()
