/* ============================================================
 *  demo.c -- a few seconds of hxmix on the sound device: plucks with a
 *  volume envelope, a pitch-envelope sweep, a looping pad steered while
 *  it plays, and a stream fed from this thread, through the echo and the
 *  reverb.
 *
 *    demo            play it
 *    demo --silent   master at 0: open the device and run, no sound
 *                    (prints frames rendered against wall time)
 *
 *  Public domain (CC0). No warranty.
 * ============================================================ */
#define _POSIX_C_SOURCE 200809L
#include "hxmix_out.h"

#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#define SR 22050                       /* the sounds' own rate */
#define TAU 6.283185307179586

static int16_t pluck[SR / 2], pad[SR], sweep[SR];

static void make_sounds(void) {
    uint32_t r = 1;
    for (int i = 0; i < SR / 2; i++) {     /* a bright decaying saw-ish tone */
        r = r * 1664525u + 1013904223u;
        double t = (double)i / SR;
        pluck[i] = (int16_t)(9000 * (fmod(t * 220.0, 1.0) - 0.5) * 2 + ((int)(r >> 20) - 2048));
    }
    for (int i = 0; i < SR; i++) {         /* one second, loops cleanly: 110 Hz + 165 Hz */
        double t = (double)i / SR;
        pad[i] = (int16_t)(5000 * sin(TAU * 110 * t) + 3000 * sin(TAU * 165 * t));
        sweep[i] = (int16_t)(7000 * sin(TAU * 440 * t));
    }
}

static void sleep_ms(long ms) {
    struct timespec t = { ms / 1000, (ms % 1000) * 1000000L };
    nanosleep(&t, NULL);
}

static double now(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec + t.tv_nsec / 1e9;
}

int main(int argc, char **argv) {
    int silent = argc > 1 && !strcmp(argv[1], "--silent");
    make_sounds();

    hxm_config c;
    hxm_config_default(&c, hxm_out_native_rate());
    hxmix *m = hxm_create(&c);
    if (!m) { fprintf(stderr, "hxm_create failed\n"); return 1; }
    if (silent) hxm_master(m, 0);

    int s_pluck = hxm_sound_add(m, &(hxm_sound){
        .data = pluck, .frames = SR / 2, .format = HXM_S16, .rate = SR, .volume = 200,
        .echo = 8, .reverb = 6,
        .venv = { HXM_ENV_TIME, 120, 100, 40, 90 } });
    int s_pad = hxm_sound_add(m, &(hxm_sound){
        .data = pad, .frames = SR, .format = HXM_S16, .rate = SR, .volume = 120,
        .loop = 1, .reverb = 12 });
    int s_sweep = hxm_sound_add(m, &(hxm_sound){
        .data = sweep, .frames = SR, .format = HXM_S16, .rate = SR, .volume = 140, .echo = 10,
        .penv = { HXM_ENV_WHOLE, 127, -64, 64 } });     /* down an octave to up an octave */

    hxm_echo_set(m, &(hxm_echo){ .frames = (uint16_t)(hxm_rate(m) * 3 / 10), .feedback = 14000,
                                 .write = 1, .pingpong = 1, .known_clear = 1,
                                 .vol_l = 12000, .vol_r = 12000, .fir = { 127 } }, 1);
    hxm_reverb_set(m, &(hxm_reverb){ .on = 1, .known_clear = 1, .room = 27000, .damp = 9000,
                                     .input = 9000, .vol_l = 3500, .vol_r = 3500 }, 1);

    hxm_out *o = hxm_out_start(m, 0);
    if (!o) { fprintf(stderr, "no sound device\n"); hxm_destroy(m); return 1; }
    double t0 = now();
    uint32_t f0 = hxm_frames(m);

    /* a stream: a slow tremolo chord, fed from here */
    int lane = hxm_stream_open(m, &(hxm_stream_desc){ .format = HXM_S16, .channels = 2, .rate = SR });
    uint32_t sf = 0;
    hxm_id pad_id = hxm_play(m, s_pad, NULL);
    static const uint16_t notes[8] = { 0x4000, 0x4C1C, 0x55C5, 0x6000, 0x55C5, 0x4C1C, 0x4000, 0x3000 };
    for (int step = 0; step < 32; step++) {
        hxm_play(m, s_pluck, &(hxm_play_opts){ .set = HXM_SET_RATIO | HXM_SET_PAN,
                                               .ratio = notes[step & 7], .pan = (int8_t)((step & 7) * 30 - 105) });
        if (step == 8) hxm_play(m, s_sweep, NULL);
        if (step == 12) hxm_stream_play(m, lane, 90, 0, 0, 8);
        hxm_steer(m, pad_id, (uint16_t)(60 + step * 3), (int8_t)(step * 7 - 112), HXM_RATIO(1.0));
        for (int k = 0; k < 15; k++) {
            int16_t buf[2 * 256];
            uint32_t n = hxm_stream_space(m, lane);
            if (n > 256) n = 256;
            for (uint32_t i = 0; i < n; i++, sf++) {
                double t = (double)sf / SR, a = 2500 * (1 + sin(TAU * 3 * t));
                buf[2 * i] = (int16_t)(a * sin(TAU * 330 * t));
                buf[2 * i + 1] = (int16_t)(a * sin(TAU * 392 * t));
            }
            hxm_stream_write(m, lane, buf, n);
            sleep_ms(10);
        }
    }
    hxm_stop(m, pad_id);
    hxm_stream_close(m, lane);
    sleep_ms(1500);                        /* let the echo and reverb ring out */

    double dt = now() - t0;
    uint32_t df = hxm_frames(m) - f0;
    printf("rate %u: %u frames in %.2f s (%.0f/s), device underruns %u, stream underruns %u, dropped %u\n",
           hxm_rate(m), df, dt, df / dt, hxm_out_xruns(o), hxm_stream_underruns(m, lane), hxm_dropped(m));
    hxm_out_stop(o);
    hxm_destroy(m);
    return 0;
}
