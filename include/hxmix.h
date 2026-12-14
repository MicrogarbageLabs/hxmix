/* ============================================================
 *  hxmix.h -- a small fixed-point audio mixer.
 *
 *  The engine is the HX-422 cartridge mixer (SNES_HX422,
 *  fpga/hx422_lean/ref/mix_ref.c) turned into a library: cubic
 *  interpolation, pitch and volume envelopes, IMA ADPCM, counted loops,
 *  streams with a resident primed head, an echo and a reverb. At
 *  46,875 Hz with the cart's voice layout it is bit-exact with that
 *  model (tests/exact.c checks every sample).
 *
 *  Use:
 *      hxm_config cfg;  hxm_config_default(&cfg, 48000);
 *      hxmix *m = hxm_create(&cfg);
 *      int snd = hxm_sound_add(m, &(hxm_sound){ .data = pcm, .frames = n,
 *                                  .format = HXM_S16, .rate = 22050,
 *                                  .volume = HXM_UNITY });
 *      hxm_play(m, snd, NULL);
 *      ... the audio side calls hxm_render(m, out, frames) ...
 *
 *  Threads: every call except hxm_render, hxm_create and hxm_destroy may
 *  be made from any thread. Calls are queued and take effect at the start
 *  of the next hxm_render; hxm_render must only run on one thread at a
 *  time. Pushing takes a short spinlock that hxm_render never takes, so
 *  hxm_render can run from an interrupt or DMA callback on bare metal.
 *
 *  Units:
 *    volume  0..511, HXM_UNITY (256) = unity
 *    pan     -128 (left) .. 0 .. 127 (right)
 *    ratio   2.14 fixed: HXM_RATIO(1.0) = 0x4000; the step it makes is
 *            clamped under 4.0 (two octaves up from the sound's rate)
 *    sends   0..15 each to the echo and the reverb; 15 = unity
 *    step    4.16 fixed source frames per output frame
 *
 *  Public domain (CC0). No warranty.
 * ============================================================ */
#ifndef HXMIX_H
#define HXMIX_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define HXMIX_VERSION     0x000100   /* 0.1.0 */

#define HXM_UNITY         256
#define HXM_RATIO(f)      ((uint16_t)((f) * 16384.0 + 0.5))
#define HXM_CART_RATE     46875      /* the HX-422's output rate */

typedef struct hxmix hxmix;
typedef uint32_t hxm_id;             /* a play; 0 = none (queue full, bad sound) */

/* ---- sample formats --------------------------------------------------- */
enum {
    HXM_U8  = 0,    /* unsigned 8-bit, 128 = silence, as a WAV stores it */
    HXM_S16 = 1,    /* signed 16-bit little-endian */
    HXM_IMA = 2     /* IMA ADPCM, mono, WAV layout (format 0x11 data chunk) */
};

/* ---- envelopes -------------------------------------------------------- */
enum {
    HXM_ENV_OFF   = 0,
    HXM_ENV_TIME  = 1,  /* stages run on time codes */
    HXM_ENV_WHOLE = 2   /* stages are shares of the whole sound's length */
};

/* Time codes are 0..127. Each envelope voice is updated every 4 output
 * frames; a full-range stage at code c takes 2^19 / inc(c) updates with
 * r = 127 - c, inc = (8 + r % 8) << (r / 8): code 0 is one update, 127 is
 * 65,536 updates (5.6 s at 46,875 Hz). */
typedef struct {
    uint8_t mode;       /* HXM_ENV_* */
    uint8_t attack;     /* time code */
    uint8_t decay;      /* time code */
    uint8_t sustain;    /* level 0..255 */
    uint8_t release;    /* time code; a stop starts it */
} hxm_vol_env;

typedef struct {
    uint8_t mode;       /* HXM_ENV_* */
    uint8_t time;       /* time code for the sweep from start to end */
    int8_t  start;      /* 1/64 octave: -128..127 is -2..+2 octaves */
    int8_t  end;
} hxm_pitch_env;

/* ---- sounds ----------------------------------------------------------- */
typedef struct {
    const void *data;        /* must stay valid while the sound can play */
    uint32_t    frames;      /* frames (sample count for HXM_IMA) */
    uint8_t     format;      /* HXM_U8, HXM_S16, HXM_IMA */
    uint8_t     channels;    /* 1, or 2 (interleaved; not for HXM_IMA) */
    uint16_t    block_align; /* HXM_IMA: bytes per block, from the WAV */
    uint32_t    rate;        /* source Hz; 0 = use `step` as given */
    uint32_t    step;        /* raw 4.16 step, when rate == 0 */
    uint8_t     loop;        /* 1 = loop between loop_start and loop_end */
    uint8_t     repeats;     /* 0 = loop until stopped; n = n more times, then the tail */
    uint32_t    loop_start;  /* frame */
    uint32_t    loop_end;    /* frame; 0 = the end */
    uint16_t    volume;      /* default volume; 0 is silent */
    int8_t      pan;         /* default pan */
    uint8_t     echo;        /* default echo send 0..15 */
    uint8_t     reverb;      /* default reverb send 0..15 */
    hxm_vol_env   venv;
    hxm_pitch_env penv;
} hxm_sound;

/* ---- one play's overrides --------------------------------------------- */
enum {
    HXM_SET_VOLUME = 1,
    HXM_SET_PAN    = 2,
    HXM_SET_RATIO  = 4,
    HXM_SET_SENDS  = 8,
    HXM_SET_BUS    = 16     /* with an output stage: the play's bus */
};
typedef struct {
    uint32_t set;            /* HXM_SET_* bits: which fields below to use */
    uint16_t volume;
    int8_t   pan;
    uint16_t ratio;          /* 2.14 */
    uint8_t  echo, reverb;
    uint8_t  bus;            /* HXM_BUS_*; default effects (streams: music) */
} hxm_play_opts;

/* ---- the output stage (optional: hxm_config.output_stage) --------------
 *
 * Every play mixes into a bus, each bus has a level, and the sum goes
 * through three stages, each off until hxm_output_set turns it on:
 *  - voice clarity: while the voice bus sounds, the 1-4 kHz band of the
 *    effects and music buses dips (a band-pass at 2 kHz, Q 0.7, taken
 *    away in proportion to the voice bus's level), so speech isn't masked
 *    and the rest keeps its weight;
 *  - loudness equalization: a slow gain on the whole mix toward a steady
 *    level (-20 dBFS RMS), from -6 dB to +12 dB: quiet passages come up,
 *    loud ones down; near-silence is left alone;
 *  - a limiter, last: a peak over -0.8 dBFS turns the gain down at once,
 *    and it recovers over about 40 ms, so the sum never clips.
 * Without an output stage the mixer is exactly the HX-422's. */
enum { HXM_BUS_EFFECTS, HXM_BUS_VOICE, HXM_BUS_MUSIC, HXM_BUS_UI, HXM_BUSES };
typedef struct {
    uint16_t level[HXM_BUSES];   /* 0..511, HXM_UNITY = 256 */
    uint8_t  clarity_db;         /* 0 off; up to 12: the band's deepest dip, dB */
    uint8_t  loudness;           /* 1 = loudness equalization */
    uint8_t  limiter;            /* 1 = the limiter */
} hxm_output;

/* ---- streams: a resident head, then a ring someone keeps filling -----
 *
 * A head is a resident copy of the stream's frames at..at+frames-1. Playing
 * starts on head 0; hxm_stream_jump cuts to another head at the next
 * render. The head plays from memory while the producer seeks its file
 * (an SD card can stall for tens of milliseconds) and refills the ring
 * from at+frames on. */
typedef struct {
    const void *data;        /* frames in the stream's format; may be NULL if frames == 0 */
    uint32_t    frames;
    uint32_t    at;          /* the stream frame data[0] is */
} hxm_head;

typedef struct {
    uint8_t     format;      /* HXM_U8 or HXM_S16 */
    uint8_t     channels;    /* 1 or 2 */
    uint32_t    rate;        /* source Hz */
    const void *head;        /* one head at frame 0 (when nheads == 0); may be NULL */
    uint32_t    head_frames;
    const hxm_head *heads;   /* or a table of heads (copied; the data is not) */
    uint8_t     nheads;      /* up to hxm_config.stream_heads */
} hxm_stream_desc;

/* ---- effects ---------------------------------------------------------- */
typedef struct {
    uint16_t frames;         /* delay in output frames; 0 = echo off */
    int16_t  feedback;       /* Q15 */
    uint8_t  write;          /* 1 = write the delay line (0 freezes it) */
    uint8_t  pingpong;       /* 1 = feed each side back into the other */
    uint8_t  known_clear;    /* 1 = the line holds silence: don't wait for a fill */
    int16_t  vol_l, vol_r;   /* Q15 */
    int8_t   fir[8];         /* taps, s8, 128 = unity (sum >> 7) */
} hxm_echo;

typedef struct {
    uint8_t  on;
    uint8_t  known_clear;
    int16_t  room;           /* comb feedback, Q15 */
    uint16_t damp;           /* 0..32767, Q15 */
    int16_t  input;          /* input gain, Q15 */
    int16_t  vol_l, vol_r;   /* wet level, Q12 (4096 = unity) */
} hxm_reverb;

/* ---- creating ---------------------------------------------------------- */
typedef struct {
    void *(*alloc)(size_t size, void *ctx);
    void  (*free)(void *p, void *ctx);
    void   *ctx;
} hxm_allocator;

typedef struct {
    uint32_t rate;               /* output frames per second */
    uint16_t voices;             /* default 16 */
    uint16_t reserved;           /* lowest voices hxm_play never takes (streams can); default 0 */
    uint16_t sounds;             /* sound table entries, default 256 */
    uint16_t streams;            /* stream lanes, default 2 */
    uint32_t stream_ring_frames; /* ring per lane, default rate / 4 */
    uint8_t  stream_heads;       /* heads per lane, default 8 */
    uint16_t echo_max_frames;    /* delay line to allocate; 0 = no echo */
    uint8_t  reverb;             /* 1 = allocate the reverb (32 KB) */
    uint16_t queue;              /* command slots, a power of two; default 256 */
    hxm_allocator mem;           /* alloc NULL = malloc/free */
    uint8_t  output_stage;       /* 1 = buses and the output stage (see above); 0 = off */
} hxm_config;

void   hxm_config_default(hxm_config *c, uint32_t rate);
hxmix *hxm_create(const hxm_config *c);   /* NULL on a bad config or no memory */
void   hxm_destroy(hxmix *m);             /* not while hxm_render can run */

/* Mix `frames` stereo frames, interleaved L,R int16. Applies queued calls
 * first. On the audio thread / callback only. */
void   hxm_render(hxmix *m, int16_t *out, uint32_t frames);

uint32_t hxm_rate(const hxmix *m);

/* ---- sounds ------------------------------------------------------------ */
/* Returns the sound's number, or -1 (table full, bad description, queue
 * full). The description is copied; the data is not. */
int  hxm_sound_add(hxmix *m, const hxm_sound *s);
int  hxm_sound_set(hxmix *m, int sound, const hxm_sound *s);   /* replace; 0 or -1 */
void hxm_sound_remove(hxmix *m, int sound);                     /* stops its plays */

/* ---- playing ----------------------------------------------------------- */
/* Takes the lowest free voice (two for a stereo sound) at the next render;
 * none free: the play is dropped and counted (hxm_dropped). */
hxm_id hxm_play(hxmix *m, int sound, const hxm_play_opts *o);   /* o may be NULL */
/* A stop applied in the same render as the play's start is lost (the start
 * wins, as on the HX-422): stop a play only once a render has run since it
 * began (hxm_frames has moved). */
int    hxm_stop(hxmix *m, hxm_id play);         /* a volume envelope releases */
int    hxm_stop_sound(hxmix *m, int sound);     /* every play of the sound */
/* Change a playing sound's volume, pan and pitch ratio (on the sound's own step). */
int    hxm_steer(hxmix *m, hxm_id play, uint16_t volume, int8_t pan, uint16_t ratio);
int    hxm_master(hxmix *m, uint16_t level);    /* 0..511, ramps 1 per frame; starts at 256 */
int    hxm_echo_set(hxmix *m, const hxm_echo *e, int restart);
int    hxm_reverb_set(hxmix *m, const hxm_reverb *r, int restart);
/* The output stage's settings (bus levels unity and every stage off until
 * set). -1 for a mixer made without one. */
int    hxm_output_set(hxmix *m, const hxm_output *o);

/* ---- streams ------------------------------------------------------------ */
/* Returns a lane, or -1. The head must stay valid while the stream is open. */
int      hxm_stream_open(hxmix *m, const hxm_stream_desc *d);
/* Frames the ring can take now, and a copy of up to n frames into it. Call
 * from one producer thread per lane. The frames written are the stream's
 * frames from hxm_stream_next_frame on. */
uint32_t hxm_stream_space(hxmix *m, int lane);
uint32_t hxm_stream_write(hxmix *m, int lane, const void *frames, uint32_t n);
/* The stream frame the next write must start with: seek the file here. */
uint32_t hxm_stream_next_frame(const hxmix *m, int lane);
/* Cut to head `head` at the next render: the voice keeps its interpolation,
 * so it joins like a loop. Call from the producer thread. Until the mixer
 * has made the cut, hxm_stream_space is 0 and writes take nothing; after
 * it, write from hxm_stream_next_frame (the head's at + frames). Before
 * hxm_stream_play, it picks the head the stream starts on. */
int      hxm_stream_jump(hxmix *m, int lane, int head);
int      hxm_stream_jump_pending(const hxmix *m, int lane);
int      hxm_stream_play(hxmix *m, int lane, uint16_t volume, int8_t pan,
                         uint8_t echo, uint8_t reverb);           /* once per open */
/* Pause or resume: the stream fades out in under a millisecond and holds its
 * place (its position stops), then fades back in where it was. Any thread;
 * works before hxm_stream_play too. A stop or close clears it. */
int      hxm_stream_pause(hxmix *m, int lane, int paused);
int      hxm_stream_stop(hxmix *m, int lane);
void     hxm_stream_close(hxmix *m, int lane);
uint32_t hxm_stream_position(const hxmix *m, int lane);   /* next stream frame the mixer reads */
uint32_t hxm_stream_underruns(const hxmix *m, int lane);  /* saturates at 255 */

/* ---- status ----------------------------------------------------------- */
uint32_t hxm_frames(const hxmix *m);          /* frames rendered: the audio clock (wraps) */
uint32_t hxm_dropped(const hxmix *m);         /* plays with no free voice; saturates at 255 */
uint32_t hxm_active_voices(const hxmix *m);

#ifdef __cplusplus
}
#endif
#endif /* HXMIX_H */
