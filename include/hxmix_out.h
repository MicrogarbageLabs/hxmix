/* ============================================================
 *  hxmix_out.h -- play a mixer on the system's sound device.
 *
 *  Compile exactly one of out/hxm_out_alsa.c (Linux), out/hxm_out_wasapi.c
 *  (Windows) or out/hxm_out_null.c (no device: renders on a timer, for
 *  headless runs). Each starts a thread that calls hxm_render, paced by
 *  the device.
 *
 *      uint32_t rate = hxm_out_native_rate();   // the device's own, or 48000
 *      hxm_config c; hxm_config_default(&c, rate);
 *      hxmix *m = hxm_create(&c);
 *      hxm_out *o = hxm_out_start(m, 0);
 *      ...
 *      hxm_out_stop(o); hxm_destroy(m);
 *
 *  Bare metal (Circle and the like) needs none of this: call hxm_render
 *  from the sound device's buffer callback.
 *
 *  Public domain (CC0). No warranty.
 * ============================================================ */
#ifndef HXMIX_OUT_H
#define HXMIX_OUT_H

#include "hxmix.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct hxm_out hxm_out;

/* The rate the device mixes at, so the mixer can match it and nothing
 * resamples. 48000 when it can't tell. */
uint32_t hxm_out_native_rate(void);

/* Start playing m at hxm_rate(m). period_frames 0 = about 10 ms. NULL on
 * failure (no device, no library). The environment variable
 * HXM_OUT_DEVICE picks a device where the backend has names (ALSA). */
hxm_out *hxm_out_start(hxmix *m, uint32_t period_frames);

/* Stop the thread and close the device. */
void hxm_out_stop(hxm_out *o);

/* Device-side underruns seen so far (where the backend can tell). */
uint32_t hxm_out_xruns(const hxm_out *o);

/* Output frames the mixer has rendered that haven't been heard yet: the
 * device's queue, as of the last period. For A/V sync, the frame being
 * heard now is about hxm_frames(m) - hxm_out_delay(o). Any thread. */
uint32_t hxm_out_delay(const hxm_out *o);

#ifdef __cplusplus
}
#endif
#endif
