/* ============================================================
 *  hxm_out_alsa.c -- Linux output through ALSA.
 *
 *  libasound is opened at run time (dlopen), so building needs no ALSA
 *  headers and the program starts even where there is no libasound.
 *  "default" goes through PipeWire or PulseAudio where they run, so the
 *  rate is whatever the mixer uses; plughw/hw devices work too
 *  (HXM_OUT_DEVICE=hw:0,0).
 *
 *  Link: -ldl -lpthread (both part of libc on glibc 2.34 and later).
 *
 *  Public domain (CC0). No warranty.
 * ============================================================ */
#include "hxmix_out.h"

#include <dlfcn.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdlib.h>
#include <stdio.h>

typedef struct snd_pcm snd_pcm_t;
enum { PCM_PLAYBACK = 0, FMT_S16_LE = 2, ACCESS_RW_INTERLEAVED = 3 };

static struct {
    void *lib;
    int  (*open)(snd_pcm_t **, const char *, int, int);
    int  (*set_params)(snd_pcm_t *, int, int, unsigned, unsigned, int, unsigned);
    long (*writei)(snd_pcm_t *, const void *, unsigned long);
    int  (*recover)(snd_pcm_t *, int, int);
    int  (*drop)(snd_pcm_t *);
    int  (*close)(snd_pcm_t *);
    const char *(*strerror)(int);
    int  (*delay)(snd_pcm_t *, long *);        /* optional */
} A;

struct hxm_out {
    hxmix     *m;
    snd_pcm_t *pcm;
    pthread_t  th;
    uint32_t   period;
    atomic_int run;
    atomic_uint xruns;
    atomic_uint delay;
    uint32_t   lat_frames;  /* the delay when the device can't say */
    int16_t   *buf;
};

static int load(void) {
    if (A.lib) return 0;
    void *l = dlopen("libasound.so.2", RTLD_NOW | RTLD_LOCAL);
    if (!l) return -1;
#define SYM(f, n) if (!(*(void **)&A.f = dlsym(l, n))) { dlclose(l); return -1; }
    SYM(open, "snd_pcm_open")
    SYM(set_params, "snd_pcm_set_params")
    SYM(writei, "snd_pcm_writei")
    SYM(recover, "snd_pcm_recover")
    SYM(drop, "snd_pcm_drop")
    SYM(close, "snd_pcm_close")
    SYM(strerror, "snd_strerror")
#undef SYM
    *(void **)&A.delay = dlsym(l, "snd_pcm_delay");
    A.lib = l;
    return 0;
}

uint32_t hxm_out_native_rate(void) { return 48000; }

static void *worker(void *arg) {
    hxm_out *o = arg;
    while (atomic_load(&o->run)) {
        hxm_render(o->m, o->buf, o->period);
        const int16_t *p = o->buf;
        long left = (long)o->period;
        while (left > 0 && atomic_load(&o->run)) {
            long n = A.writei(o->pcm, p, (unsigned long)left);
            if (n < 0) {
                atomic_fetch_add(&o->xruns, 1);
                if (A.recover(o->pcm, (int)n, 1) < 0) { atomic_store(&o->run, 0); break; }
                continue;
            }
            p += 2 * n;
            left -= n;
        }
        long d = 0;
        if (!A.delay || A.delay(o->pcm, &d) < 0 || d < 0) d = (long)o->lat_frames;
        atomic_store(&o->delay, (unsigned)d);
    }
    return NULL;
}

hxm_out *hxm_out_start(hxmix *m, uint32_t period) {
    if (!m || load()) return NULL;
    uint32_t rate = hxm_rate(m);
    if (!period) period = rate / 100;
    hxm_out *o = calloc(1, sizeof *o);
    if (!o) return NULL;
    o->m = m;
    o->period = period;
    o->buf = calloc((size_t)period * 2, sizeof(int16_t));
    const char *dev = getenv("HXM_OUT_DEVICE");
    if (!o->buf || A.open(&o->pcm, dev && *dev ? dev : "default", PCM_PLAYBACK, 0) < 0) goto fail;
    /* latency: four periods, at least 40 ms */
    unsigned lat = (unsigned)((uint64_t)period * 4 * 1000000 / rate);
    if (lat < 40000) lat = 40000;
    o->lat_frames = (uint32_t)((uint64_t)lat * rate / 1000000);
    int e = A.set_params(o->pcm, FMT_S16_LE, ACCESS_RW_INTERLEAVED, 2, rate, 1, lat);
    if (e < 0) { fprintf(stderr, "hxmix alsa: %s\n", A.strerror(e)); goto fail; }
    atomic_store(&o->run, 1);
    if (pthread_create(&o->th, NULL, worker, o)) goto fail;
    return o;
fail:
    if (o->pcm) A.close(o->pcm);
    free(o->buf);
    free(o);
    return NULL;
}

void hxm_out_stop(hxm_out *o) {
    if (!o) return;
    atomic_store(&o->run, 0);
    pthread_join(o->th, NULL);      /* a blocked write returns within a period */
    A.drop(o->pcm);
    A.close(o->pcm);
    free(o->buf);
    free(o);
}

uint32_t hxm_out_xruns(const hxm_out *o) { return o ? atomic_load(&((hxm_out *)o)->xruns) : 0; }
uint32_t hxm_out_delay(const hxm_out *o) { return o ? atomic_load(&((hxm_out *)o)->delay) : 0; }
