/* ============================================================
 *  hxm_out_null.c -- no device: a thread renders on a timer and throws
 *  the audio away. For headless runs and CI. POSIX (and MinGW's pthreads).
 *
 *  Public domain (CC0). No warranty.
 * ============================================================ */
#define _POSIX_C_SOURCE 200809L
#include "hxmix_out.h"

#include <pthread.h>
#include <stdatomic.h>
#include <stdlib.h>
#include <time.h>

struct hxm_out {
    hxmix     *m;
    pthread_t  th;
    uint32_t   period;
    atomic_int run;
    int16_t   *buf;
};

uint32_t hxm_out_native_rate(void) { return 48000; }

/* until t on the monotonic clock. MinGW's clock_nanosleep takes no absolute
   monotonic time (it fails at once): there, sleep for what's left of it */
static void sleep_until(const struct timespec *t) {
    if (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, t, NULL) == 0) return;
    struct timespec now, left;
    clock_gettime(CLOCK_MONOTONIC, &now);
    left.tv_sec = t->tv_sec - now.tv_sec;
    left.tv_nsec = t->tv_nsec - now.tv_nsec;
    if (left.tv_nsec < 0) { left.tv_nsec += 1000000000L; left.tv_sec--; }
    if (left.tv_sec >= 0) nanosleep(&left, NULL);
}

static void *worker(void *arg) {
    hxm_out *o = arg;
    struct timespec t;
    long ns = (long)((uint64_t)o->period * 1000000000u / hxm_rate(o->m));
    clock_gettime(CLOCK_MONOTONIC, &t);
    while (atomic_load(&o->run)) {
        hxm_render(o->m, o->buf, o->period);
        t.tv_nsec += ns;
        while (t.tv_nsec >= 1000000000L) { t.tv_nsec -= 1000000000L; t.tv_sec++; }
        sleep_until(&t);
    }
    return NULL;
}

hxm_out *hxm_out_start(hxmix *m, uint32_t period) {
    if (!m) return NULL;
    hxm_out *o = calloc(1, sizeof *o);
    if (!o) return NULL;
    o->m = m;
    o->period = period ? period : hxm_rate(m) / 100;
    o->buf = calloc((size_t)o->period * 2, sizeof(int16_t));
    atomic_store(&o->run, 1);
    if (!o->buf || pthread_create(&o->th, NULL, worker, o)) { free(o->buf); free(o); return NULL; }
    return o;
}

void hxm_out_stop(hxm_out *o) {
    if (!o) return;
    atomic_store(&o->run, 0);
    pthread_join(o->th, NULL);
    free(o->buf);
    free(o);
}

uint32_t hxm_out_xruns(const hxm_out *o) { (void)o; return 0; }
uint32_t hxm_out_delay(const hxm_out *o) { return o ? o->period : 0; }   /* a period "plays" while the next waits */
