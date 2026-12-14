/* ============================================================
 *  hxmix.c -- the mixer. One pass per output frame:
 *
 *    queued calls -> for each voice: fetch (PCM / IMA ADPCM / stream
 *    head + ring), cubic (Catmull-Rom) interpolation, gains, sends ->
 *    envelope engine (a quarter of the voices per pass) -> echo, reverb
 *    -> master ramp -> int16 stereo.
 *
 *  The arithmetic is mix_ref.c's (HX-422, rev 0.60), line for line, so
 *  at 46,875 Hz with 16 voices it is bit-exact with the cart. What
 *  changed: one struct per voice instead of register words, pointers
 *  instead of 19-bit SRAM addresses, 32-bit frame counters instead of
 *  19/20-bit ones, any number of voices, sounds and lanes, and calls
 *  through a queue so they are safe from other threads.
 *
 *  Needs only memset/memcpy and C11 <stdatomic.h>. Define HXM_NO_MALLOC
 *  to drop the malloc/free default (then hxm_config.mem is required).
 *
 *  Public domain (CC0). No warranty.
 * ============================================================ */
#include "hxmix.h"

#include <string.h>
#include <stdatomic.h>
#ifndef HXM_NO_MALLOC
#include <stdlib.h>
#endif

#include "hxmix_tables.inc"

#define EFULL       0x80000u    /* envelope level full scale (2^19) */
#define STEP_MAX    0x3FFFFu    /* steps stay under 4.0 */
#define RVB_RING    8192u       /* one reverb tank's samples */

static const uint32_t RCOMB[8] = { 593, 631, 678, 720, 755, 792, 827, 859 };
static const uint32_t RAP[4]   = { 295, 234, 181, 119 };

/* ---- the state ---------------------------------------------------------- */

typedef struct {                /* a sound record (the cart's H0-H7) */
    const uint8_t *data;
    uint32_t len, ls, le, step, h6, h7;
    uint16_t balign, vol;
    int8_t   pan;
    uint8_t  sends, reps, w16, loop, adpcm, stereo, used;
} hsound;

typedef struct {                /* a voice (the cart's W0-W22) */
    /* set at play */
    const uint8_t *data;        /* samples, or a stream's head */
    uint32_t len, ls, le;       /* le 0 = len */
    uint32_t step, gains, sends;
    uint16_t balign;
    uint8_t  w16, st2, loop, adpcm, stream, lane, reps, chan;   /* chan 0 mono, 1 L, 2 R */
    uint32_t ring_off;          /* stream: byte offset of this voice's channel in a ring frame */
    /* playing */
    uint32_t frac, nf, rp;
    uint8_t  ph, left;
    int16_t  p[4];
    int32_t  a_pred, s_pred;    /* ADPCM: decoder, and its state at the loop start */
    uint32_t a_idx, a_pos, a_blk, s_idx, s_pos, s_blk;
    /* the envelope engine */
    uint32_t h6, h7, elevel, eq, etau, estep, egain;
    /* flags (the cart's masks) */
    uint8_t  active, pend_on, pend_off, envv, venv, relq, hand_ok;
    uint8_t  bus;               /* HXM_BUS_*, with an output stage */
    uint16_t sound;
    hxm_id   id;
} voice;

typedef struct {                /* a stream lane */
    uint8_t *ring;              /* stream_ring_frames * 4 bytes */
    uint32_t size;              /* ring frames */
    _Atomic uint32_t wr;        /* frames written (absolute), the producer's */
    _Atomic uint32_t rd;        /* next frame the mixer reads, the mixer's */
    _Atomic uint32_t under;
    /* mixer side: wr as of this render (every voice of the lane sees the
     * same), and rd as of this pass, published once all voices have read */
    uint32_t wr_snap, rd_pass;
    uint8_t  rd_dirty;
    /* pause, mixer side: the voices fade over PFADE frames, then hold their place */
    uint8_t  paused;
    uint16_t pgain;             /* 0..256 */
    /* Frames count from the start of the current head (a segment): below
     * head_len from the head, then from the ring. seg_at is the stream
     * frame the segment starts at. A jump: the producer posts req =
     * {generation, head}; the mixer cuts over at the next render, resets
     * wr/rd/head_len for the new segment, and posts ack = req. While
     * req != ack the producer writes nothing, so wr has one writer at a
     * time. */
    hxm_head *heads;
    uint8_t  nheads, cur;
    _Atomic uint32_t req, ack, seg_at;
    uint32_t head_len;          /* the current head's frames */
    /* producer side */
    uint32_t closed_at;
    uint8_t  open, fsize;       /* fsize: bytes per frame */
    /* the open's description, applied by the queue */
    hxm_stream_desc desc;
} lane;

enum { C_SOUND, C_UNSOUND, C_PLAY, C_STOP, C_STOPSND, C_STEER, C_MASTER,
       C_ECHO, C_REVERB, C_SPLAY, C_SSTOP, C_SPAUSE, C_OUTPUT };
#define PFADE_STEP 8            /* 256 / 8 = 32 frames, under a millisecond */

typedef struct {
    uint8_t op;
    union {
        struct { uint16_t n; hsound s; } sound;
        struct { uint16_t n; hxm_id id; hxm_play_opts o; } play;
        struct { hxm_id id; uint16_t n; } stop;
        struct { hxm_id id; uint16_t vol; int8_t pan; uint16_t ratio; } steer;
        struct { hxm_echo e; uint8_t restart; } echo;
        struct { hxm_reverb r; uint8_t restart; } reverb;
        struct { uint16_t lane, vol; int8_t pan; uint8_t echo, reverb; } splay;
        struct { uint16_t lane; uint8_t on; } spause;
        hxm_output output;
        uint16_t level;
        uint16_t lane;
    } u;
} cmd;

struct hxmix {
    hxm_config cfg;
    uint32_t nv, nsounds, nlanes;
    voice   *v;
    hsound  *snd;
    lane    *ln;

    int32_t  master, master_tgt;
    uint32_t npass, dropped;

    /* echo */
    int16_t *eb;                /* echo_max_frames stereo frames */
    uint32_t e_len, epos, efill;
    int32_t  e_fb, e_vl, e_vr;
    uint8_t  e_wr, e_pp, e_clear;
    int8_t   e_fir[8];
    int32_t  ehl[8], ehr[8];

    /* reverb */
    int16_t *rb;                /* 2 tanks * RVB_RING */
    uint8_t  r_on, r_clear;
    int32_t  r_room, r_damp, r_in, r_vl, r_vr;
    uint32_t rptr[2], rfill;
    int32_t  rcf[2][8], rwet[2], rprev;
    int      rphase;

    /* the output stage (cfg.output_stage): bus levels; voice clarity, a
     * band-pass (Q28, b1 0, b2 -b0) taken away by up to o_clar (Q15) as the
     * voice bus's level follower rises; loudness, a mean-square follower
     * and a slow gain (Q12); the limiter's gain (Q15) */
    int32_t  o_lv[HXM_BUSES];
    int32_t  o_clar;
    int64_t  o_b0, o_a1, o_a2, o_x1[2], o_x2[2], o_y1[2], o_y2[2];
    int64_t  o_venv;
    int32_t  o_vatk, o_vrel;
    uint8_t  o_loud, o_lim;
    int64_t  o_ms, o_want;
    int32_t  o_msa, o_msu, o_gain, o_gup, o_gdn, o_lgain;
    uint32_t o_tick;

    /* the queue: many producers (under qlock), one consumer (hxm_render) */
    cmd     *q;
    uint32_t qmask;
    _Atomic uint32_t qhead, qtail;
    atomic_flag qlock;
    /* producer side, under qlock */
    hxm_id   next_id;
    uint8_t *snd_used;

    _Atomic uint32_t renders, n_active, n_dropped, n_frames;
};

/* ---- small things -------------------------------------------------------- */

static int64_t sat(int64_t v, int bits) {
    int64_t hi = (1LL << (bits - 1)) - 1, lo = -(1LL << (bits - 1));
    return v > hi ? hi : v < lo ? lo : v;
}

/* the balance law: centre both sides vol; pan > 0 cuts the left, < 0 the right */
static uint32_t gains(uint32_t vol, int pan, int chan) {
    uint32_t gl = vol & 0x1FF, gr = gl;
    vol &= 0x1FF;
    if (pan > 0) gl = (vol * (uint32_t)(128 - pan)) >> 7;
    if (pan < 0) gr = (vol * (uint32_t)(128 + pan)) >> 7;
    if (chan == 1) gr = 0;
    if (chan == 2) gl = 0;
    return (gl & 0x1FF) | ((gr & 0x1FF) << 16);
}

static uint32_t ratio_step(uint32_t step, uint32_t ratio) {
    uint64_t s = ((uint64_t)(step & 0x3FFFF) * (ratio & 0xFFFF)) >> 14;
    return s > STEP_MAX ? STEP_MAX : (uint32_t)s;
}

static uint32_t rate_step(uint32_t src, uint32_t out) {
    uint64_t s = (((uint64_t)src << 16) + out / 2) / out;
    return s > STEP_MAX ? STEP_MAX : (uint32_t)s;
}

/* ---- fetching samples --------------------------------------------------- */

static int16_t rd_smp(const uint8_t *a, int w16) {
    return w16 ? (int16_t)(a[0] | (a[1] << 8)) : (int16_t)((a[0] ^ 0x80) << 8);
}

static int16_t fetch(const voice *v, uint32_t nf) {
    if (nf >= v->len) return 0;
    return rd_smp(v->data + ((size_t)nf << (v->w16 + v->st2)), v->w16);
}

static const int16_t ima_step[89] = {
    7, 8, 9, 10, 11, 12, 13, 14, 16, 17, 19, 21, 23, 25, 28, 31, 34, 37, 41, 45,
    50, 55, 60, 66, 73, 80, 88, 97, 107, 118, 130, 143, 157, 173, 190, 209, 230,
    253, 279, 307, 337, 371, 408, 449, 494, 544, 598, 658, 724, 796, 876, 963,
    1060, 1166, 1282, 1411, 1552, 1707, 1878, 2066, 2272, 2499, 2749, 3024, 3327,
    3660, 4026, 4428, 4871, 5358, 5894, 6484, 7132, 7845, 8630, 9493, 10442,
    11487, 12635, 13899, 15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794,
    32767 };
static const int ima_idx[8] = { -1, -1, -1, -1, 2, 4, 6, 8 };

static void ima_nib(int32_t *pred, int *idx, int n) {
    int32_t step = ima_step[*idx], diff = step >> 3;
    if (n & 4) diff += step;
    if (n & 2) diff += step >> 1;
    if (n & 1) diff += step >> 2;
    *pred += (n & 8) ? -diff : diff;
    if (*pred > 32767) *pred = 32767;
    if (*pred < -32768) *pred = -32768;
    *idx += ima_idx[n & 7];
    if (*idx < 0) *idx = 0;
    if (*idx > 88) *idx = 88;
}

static int16_t fetch_adpcm(voice *v) {
    uint32_t B = v->balign, spb = 2 * B - 7;
    int32_t pred = v->a_pred;
    int idx = (int)v->a_idx;
    uint32_t pos = v->a_pos, blk = v->a_blk;
    const uint8_t *d = v->data;
    if (pos == 0) {
        pred = (int16_t)(d[blk] | (d[blk + 1] << 8));
        idx = d[blk + 2];
        if (idx > 88) idx = 88;
    } else {
        uint32_t j = pos - 1;
        uint8_t b = d[blk + 4 + (j >> 1)];
        ima_nib(&pred, &idx, (j & 1) ? (b >> 4) : (b & 15));
    }
    pos++;
    if (pos == spb) { pos = 0; blk += B; }
    v->a_pred = pred; v->a_idx = (uint32_t)idx; v->a_pos = pos; v->a_blk = blk;
    return (int16_t)pred;
}

/* the head, else the guarded ring; 0 on an underrun (the voice holds its place) */
static int fetch_stream(hxmix *m, voice *v, int16_t *smp) {
    if (!v->ph && v->nf < v->len) { *smp = fetch(v, v->nf); return 1; }
    v->ph = 1;
    lane *L = &m->ln[v->lane];
    uint32_t d = L->wr_snap - v->nf;
    if (d == 0 || d > L->size) {
        uint32_t u = atomic_load_explicit(&L->under, memory_order_relaxed);
        if (u < 255) atomic_store_explicit(&L->under, u + 1, memory_order_relaxed);
        *smp = 0;
        return 0;
    }
    *smp = rd_smp(L->ring + (size_t)v->rp * L->fsize + v->ring_off, v->w16);
    v->rp = (v->rp + 1 == L->size) ? 0 : v->rp + 1;
    return 1;
}

/* ---- the effects -------------------------------------------------------- */

static void echo_restart(hxmix *m) {
    m->epos = 0; m->efill = 0;
    memset(m->ehl, 0, sizeof m->ehl); memset(m->ehr, 0, sizeof m->ehr);
}

static void reverb_restart(hxmix *m) {
    m->rptr[0] = m->rptr[1] = 0; m->rfill = 0; m->rphase = 0; m->rprev = 0;
    memset(m->rcf, 0, sizeof m->rcf); m->rwet[0] = m->rwet[1] = 0;
}

static void fx_echo(hxmix *m, int64_t el, int64_t er, int32_t *ol, int32_t *orr) {
    uint32_t len = m->e_len;
    *ol = *orr = 0;
    if (!len) return;
    int16_t *a = m->eb + 2 * m->epos;
    int live = m->e_clear || m->efill >= len;
    int32_t rl = live ? a[0] : 0, rr = live ? a[1] : 0;
    for (int k = 7; k > 0; k--) { m->ehl[k] = m->ehl[k - 1]; m->ehr[k] = m->ehr[k - 1]; }
    m->ehl[0] = rl; m->ehr[0] = rr;
    int64_t sl = 0, sr = 0;
    for (int k = 0; k < 8; k++) {
        sl += (int64_t)m->e_fir[k] * m->ehl[k];
        sr += (int64_t)m->e_fir[k] * m->ehr[k];
    }
    int32_t fl = (int32_t)sat(sl >> 7, 16), fr = (int32_t)sat(sr >> 7, 16);
    *ol = (fl * m->e_vl) >> 15;
    *orr = (fr * m->e_vr) >> 15;
    int32_t fb = m->e_fb;
    int pp = m->e_pp;
    int32_t wl = (int32_t)sat(sat(el, 16) + (((pp ? fr : fl) * fb) >> 15), 16);
    int32_t wr = (int32_t)sat(sat(er, 16) + (((pp ? fl : fr) * fb) >> 15), 16);
    if (m->e_wr) { a[0] = (int16_t)wl; a[1] = (int16_t)wr; }
    m->epos = (m->epos + 1 == len) ? 0 : m->epos + 1;
    if (m->efill < len) m->efill++;
}

/* Freeverb: two tanks taking turns, a pass each */
static void fx_reverb(hxmix *m, int64_t rsend) {
    int32_t rin = (int32_t)sat(rsend, 16);
    int32_t x = (rin + m->rprev) >> 1;
    m->rprev = rin;
    if (!m->r_on) return;
    int t = m->rphase;
    m->rphase ^= 1;
    int16_t *base = m->rb + RVB_RING * (uint32_t)t;
    uint32_t P = m->rptr[t], o = 0;
    int live = m->r_clear || m->rfill >= 16384;
    int32_t in = (int32_t)sat((x * m->r_in) >> 15, 16);
    int32_t room = m->r_room, damp = m->r_damp;
    int64_t acc = 0;
    for (int i = 0; i < 8; i++) {
        uint32_t n = RCOMB[i] + 12u * (uint32_t)t;
        int32_t y = live ? base[(P + o + n) & (RVB_RING - 1)] : 0;
        int32_t f = m->rcf[t][i];
        f = y + (((f - y) * damp) >> 15);
        m->rcf[t][i] = f;
        base[(P + o) & (RVB_RING - 1)] = (int16_t)sat(in + ((f * room) >> 15), 16);
        acc += y;
        o += n + 1;
    }
    int32_t aa = (int32_t)sat(acc >> 2, 16);
    for (int j = 0; j < 4; j++) {
        uint32_t n = RAP[j] + 12u * (uint32_t)t;
        int32_t b = live ? base[(P + o + n) & (RVB_RING - 1)] : 0;
        int32_t oo = b - aa;
        base[(P + o) & (RVB_RING - 1)] = (int16_t)sat(aa + (b >> 1), 16);
        aa = (int32_t)sat(oo, 16);
        o += n + 1;
    }
    m->rwet[t] = aa;
    m->rptr[t] = (P - 1) & (RVB_RING - 1);
    if (m->rfill < 16384) m->rfill++;
}

/* ---- the envelope engine ------------------------------------------------ */

static uint32_t env_inc(uint32_t code, uint32_t d) {
    uint32_t r = 127 - (code & 127);
    uint64_t x = (uint64_t)((8 + (r & 7)) * d) << (r >> 3);
    return x >= 0x100000 ? 0x100000 : (uint32_t)x;
}

static void env_update(voice *c) {
    uint32_t h6 = c->h6, h7 = c->h7;
    uint32_t vm = h6 >> 30, pm = h7 >> 30;
    uint32_t len = c->len, ls = c->ls, le = c->le;
    uint32_t reps = c->reps, left = c->left, nf = c->nf;
    int loop = c->loop, forever = loop && reps == 0;
    if (le == 0) le = len;
    uint64_t span = le - ls, total, done;
    if (!loop) { total = len; done = nf; }
    else if (forever) { total = le; done = nf; }
    else { total = len + reps * span; done = nf + (reps - left) * span; }
    uint32_t tau = done >= total ? 0xFFFF : (uint32_t)((done << 16) / total);
    uint32_t dw = (tau - (c->etau & 0xFFFF)) & 0xFFFF;
    c->etau = tau;
    int rel = c->relq;
    c->relq = 0;

    uint32_t e = 512;
    if (vm) {
        uint32_t d = (vm & 2) ? dw : 1;
        uint32_t level = c->elevel & 0xFFFFF, phase = (c->elevel >> 20) & 3;
        uint32_t A = (h6 >> 23) & 127, D = (h6 >> 16) & 127, S = (h6 >> 8) & 255, R = h6 & 127;
        if (rel) phase = 3;
        if (phase == 0) {
            level += env_inc(A, d);
            if (level >= EFULL) { level = EFULL; phase = 1; }
        } else if (phase == 1) {
            uint32_t sl = S << 11, dd = env_inc(D, d);
            if (level - sl <= dd) { level = sl; phase = 2; }
            else level -= dd;
        } else if (phase == 3) {
            uint32_t dd = env_inc(R, 1);
            if (level <= dd) { level = 0; c->active = 0; }
            else level -= dd;
        }
        c->elevel = level | (phase << 20);
        uint32_t used = level;
        if ((vm & 2) && !forever) {        /* the release, as a ramp on the level to the end */
            uint32_t ramp = env_inc(R, 0xFFFF - tau);
            if (ramp > EFULL) ramp = EFULL;
            used = (uint32_t)(((uint64_t)level * ramp) >> 19);
        }
        e = used >> 10;
    }
    uint32_t gl = c->gains & 0x1FF, gr = (c->gains >> 16) & 0x1FF;
    c->egain = vm ? (((gl * e) >> 9) | (((gr * e) >> 9) << 16)) : (c->gains & 0x01FF01FF);

    if (pm) {
        uint32_t d = (pm & 2) ? dw : 1;
        uint32_t q = (c->eq & 0xFFFFF) + env_inc((h7 >> 23) & 127, d);
        if (q > EFULL) q = EFULL;
        c->eq = q;
        int32_t f = (q == EFULL) ? 256 : (int32_t)(q >> 11);
        int32_t s0 = (int8_t)(h7 >> 8), s1 = (int8_t)h7;
        int32_t x = s0 * 256 + (s1 - s0) * f;
        int oct = ((x + 65536) >> 14) - 4;
        uint32_t ratio = (uint32_t)EXP2[((x + 65536) >> 6) & 255] >> (1 - oct);
        uint64_t st = ((uint64_t)(c->step & 0x3FFFF) * ratio) >> 14;
        c->estep = st > 0x3FFFF ? 0x3FFFF : (uint32_t)st;
    } else c->estep = c->step & 0xFFFFF;
}

/* ---- one output frame --------------------------------------------------- */

static void out_stage(hxmix *m, int64_t (*bl)[2], int16_t *outl, int16_t *outr);

static void pass(hxmix *m, int16_t *outl, int16_t *outr) {
    int64_t mixl = 0, mixr = 0, sel = 0, ser = 0, srv = 0;
    int64_t bus[HXM_BUSES][2] = { { 0 } };
    int os = m->cfg.output_stage;
    for (uint32_t i = 0; i < m->nlanes; i++) {       /* pause fades */
        lane *L = &m->ln[i];
        if (L->paused && L->pgain) L->pgain = (uint16_t)(L->pgain > PFADE_STEP ? L->pgain - PFADE_STEP : 0);
        else if (!L->paused && L->pgain < 256) L->pgain = (uint16_t)(L->pgain + PFADE_STEP);
    }
    for (uint32_t i = 0; i < m->nv; i++) {
        voice *c = &m->v[i];
        int n, keyon = c->pend_on;
        if (c->pend_off) c->active = 0;
        c->pend_on = c->pend_off = 0;
        if (!keyon && !c->active) continue;
        if (c->stream && !keyon && !m->ln[c->lane].pgain) continue;   /* paused: silent, holding its place */
        int ev = c->envv;
        uint32_t len = c->len, ls = c->ls, step = (ev ? c->estep : c->step) & 0xFFFFF;
        uint32_t le = c->le ? c->le : len, reps = c->reps;
        int loop = c->loop, stream = c->stream, adpcm = c->adpcm;
        int16_t *p = c->p;
        if (keyon) {
            c->active = 1;
            c->frac = 0; c->nf = 0; c->ph = 0; c->rp = 0; memset(c->p, 0, sizeof c->p);
            c->left = (uint8_t)reps;
            c->a_pred = 0; c->a_idx = 0; c->a_pos = 0; c->a_blk = 0;
            n = 3;
        } else {
            c->frac += step & 0xFFFF;
            n = (int)(step >> 16) + (int)(c->frac >> 16);
            c->frac &= 0xFFFF;
        }
        for (int k = 0; k < n; k++) {
            int16_t smp;
            p[0] = p[1]; p[1] = p[2]; p[2] = p[3];
            if (stream) {
                if (fetch_stream(m, c, &smp)) c->nf++;
                p[3] = smp;
                continue;
            }
            if (loop && c->nf >= le && (reps == 0 || c->left != 0)) {
                c->nf = ls;
                if (reps) c->left--;
                if (adpcm) {                 /* the loop start's decoder state */
                    c->a_pred = c->s_pred; c->a_idx = c->s_idx;
                    c->a_pos = c->s_pos;   c->a_blk = c->s_blk;
                }
            }
            if (adpcm) {
                if (loop && c->nf == ls) {
                    c->s_pred = c->a_pred; c->s_idx = c->a_idx;
                    c->s_pos = c->a_pos;   c->s_blk = c->a_blk;
                }
                p[3] = (c->nf >= len) ? 0 : fetch_adpcm(c);
            } else
                p[3] = fetch(c, c->nf);
            c->nf++;
        }
        if (!stream && (!loop || (reps && !c->left)) && c->nf >= len + 3) { c->active = 0; continue; }
        int t = (int)(c->frac >> 8);
        int64_t w0a = CR_W0[t], w1a = CR_W1[t];
        int64_t w0b = t ? CR_W0[256 - t] : 0, w1b = t ? CR_W1[256 - t] : 0;
        int64_t acc = p[0] * w0a + p[1] * w1a + p[2] * w1b + p[3] * w0b;
        int64_t vv = acc >> 14;
        if (stream && m->ln[c->lane].pgain != 256) vv = (vv * m->ln[c->lane].pgain) >> 8;
        uint32_t gw = ev ? c->egain : c->gains;
        int64_t gl = gw & 0x1FF, gr = (gw >> 16) & 0x1FF;
        int64_t cl = (vv * gl) >> 8, cr = (vv * gr) >> 8;
        if (os) { bus[c->bus][0] += cl; bus[c->bus][1] += cr; }
        else { mixl += cl; mixr += cr; }
        int64_t es = 17 * (c->sends & 15), rs = 17 * ((c->sends >> 4) & 15);
        sel += (cl * es) >> 8;
        ser += (cr * es) >> 8;
        srv += ((cl * rs) >> 9) + ((cr * rs) >> 9);
        if (stream) { m->ln[c->lane].rd_pass = c->nf; m->ln[c->lane].rd_dirty = 1; }
    }
    for (uint32_t i = 0; i < m->nlanes; i++)
        if (m->ln[i].rd_dirty) {
            m->ln[i].rd_dirty = 0;
            atomic_store_explicit(&m->ln[i].rd, m->ln[i].rd_pass, memory_order_release);
        }
    /* the engine: voices whose (index / 4) % 4 is this pass's group */
    for (uint32_t g = (m->npass & 3) * 4; g < m->nv; g += 16)
        for (uint32_t j = 0; j < 4 && g + j < m->nv; j++) {
            voice *c = &m->v[g + j];
            if (c->active && c->envv) env_update(c);
        }
    m->npass++;
    {
        int32_t eol, eor;
        fx_echo(m, sel, ser, &eol, &eor);
        fx_reverb(m, srv);
        int64_t wl = eol + ((m->rwet[0] * m->r_vl) >> 12), wr = eor + ((m->rwet[1] * m->r_vr) >> 12);
        if (os) {
            bus[HXM_BUS_EFFECTS][0] += wl; bus[HXM_BUS_EFFECTS][1] += wr;
            out_stage(m, bus, outl, outr);
            return;
        }
        mixl += wl;
        mixr += wr;
    }
    if (m->master < m->master_tgt) m->master++;
    else if (m->master > m->master_tgt) m->master--;
    *outl = (int16_t)sat((sat(mixl, 18) * m->master) >> 8, 16);
    *outr = (int16_t)sat((sat(mixr, 18) * m->master) >> 8, 16);
}

/* ---- the queued calls, applied between passes ---------------------------- */

static void stop_voice(voice *c) {
    if (c->venv) c->relq = 1;       /* its release */
    else c->pend_off = 1;
}

/* the lowest voice from `from` that is neither active nor keyed on */
static int free_voice(hxmix *m, uint32_t from) {
    for (uint32_t i = from; i < m->nv; i++)
        if (!m->v[i].active && !m->v[i].pend_on) return (int)i;
    return -1;
}

static void do_play(hxmix *m, uint16_t sn, hxm_id id, const hxm_play_opts *o) {
    const hsound *H = &m->snd[sn];
    int va = free_voice(m, m->cfg.reserved), vb = -1;
    if (va >= 0 && H->stereo) vb = free_voice(m, (uint32_t)va + 1);
    if (!H->used || va < 0 || (H->stereo && vb < 0)) {
        if (m->dropped < 255) m->dropped++;
        atomic_store_explicit(&m->n_dropped, m->dropped, memory_order_relaxed);
        return;
    }
    uint32_t vol = (o->set & HXM_SET_VOLUME) ? (o->volume & 0x1FF) : H->vol;
    int pan = (o->set & HXM_SET_PAN) ? o->pan : H->pan;
    uint32_t step = (o->set & HXM_SET_RATIO) ? ratio_step(H->step, o->ratio) : (H->step & 0xFFFFF);
    uint32_t sends = (o->set & HXM_SET_SENDS) ? ((o->echo & 15) | ((o->reverb & 15) << 4)) : H->sends;
    for (int k = 0; k < (H->stereo ? 2 : 1); k++) {
        voice *c = &m->v[k ? vb : va];
        int chan = H->stereo ? k + 1 : 0;
        c->data = H->data + (k ? (H->w16 ? 2 : 1) : 0);
        c->len = H->len; c->ls = H->ls; c->le = H->le;
        c->w16 = H->w16; c->st2 = H->stereo; c->loop = H->loop; c->adpcm = H->adpcm;
        c->stream = 0; c->lane = 0; c->ring_off = 0; c->reps = H->reps; c->chan = (uint8_t)chan;
        c->step = step;
        c->gains = gains(vol, pan, chan);
        c->balign = H->balign;
        c->sends = sends;
        c->h6 = H->h6; c->h7 = H->h7;
        c->elevel = c->eq = c->etau = 0;
        c->estep = c->step;
        c->egain = (H->h6 >> 30) ? 0 : c->gains;
        c->relq = 0;
        c->envv = (H->h6 >> 30) || (H->h7 >> 30);
        c->venv = (H->h6 >> 30) != 0;
        c->pend_on = 1;
        c->bus = (uint8_t)((o->set & HXM_SET_BUS) && o->bus < HXM_BUSES ? o->bus : HXM_BUS_EFFECTS);
        c->sound = sn;
        c->hand_ok = 1;
        c->id = id;
    }
}

static void do_steer(hxmix *m, hxm_id id, uint32_t vol, int pan, uint32_t ratio) {
    for (uint32_t i = 0; i < m->nv; i++) {
        voice *c = &m->v[i];
        if (!c->hand_ok || c->id != id) continue;
        c->step = ratio_step(m->snd[c->sound].step, ratio);
        c->gains = gains(vol, pan, c->chan);
    }
}

static void do_echo(hxmix *m, const hxm_echo *e, int restart) {
    uint32_t f = e->frames;
    if (f > m->cfg.echo_max_frames) f = m->cfg.echo_max_frames;
    m->e_len = f;
    m->e_fb = e->feedback; m->e_wr = e->write != 0; m->e_pp = e->pingpong != 0;
    m->e_clear = e->known_clear != 0;
    m->e_vl = e->vol_l; m->e_vr = e->vol_r;
    memcpy(m->e_fir, e->fir, 8);
    if (restart) echo_restart(m);
}

static void do_reverb(hxmix *m, const hxm_reverb *r, int restart) {
    m->r_on = r->on && m->rb; m->r_clear = r->known_clear != 0;
    m->r_room = r->room; m->r_damp = r->damp & 0x7FFF; m->r_in = r->input;
    m->r_vl = r->vol_l; m->r_vr = r->vol_r;
    if (restart) reverb_restart(m);
}

static void do_stream_play(hxmix *m, uint32_t ln, uint32_t vol, int pan, uint32_t sends) {
    lane *L = &m->ln[ln];
    const hxm_stream_desc *d = &L->desc;
    const hxm_head *h = &L->heads[L->cur];
    int st = d->channels == 2, w16 = d->format == HXM_S16;
    int va = free_voice(m, 0), vb = -1;
    if (va >= 0 && st) vb = free_voice(m, (uint32_t)va + 1);
    if (va < 0 || (st && vb < 0)) {
        if (m->dropped < 255) m->dropped++;
        atomic_store_explicit(&m->n_dropped, m->dropped, memory_order_relaxed);
        return;
    }
    for (int k = 0; k < (st ? 2 : 1); k++) {
        voice *c = &m->v[k ? vb : va];
        int chan = st ? k + 1 : 0;
        uint32_t off = k ? (w16 ? 2u : 1u) : 0u;
        memset(c, 0, sizeof *c);
        c->data = h->data ? (const uint8_t *)h->data + off : NULL;
        c->len = h->data ? h->frames : 0;
        c->w16 = (uint8_t)w16; c->st2 = (uint8_t)st; c->stream = 1; c->lane = (uint8_t)ln;
        c->ring_off = off; c->chan = (uint8_t)chan;
        c->step = rate_step(d->rate, m->cfg.rate);
        c->gains = gains(vol, pan, chan);
        c->sends = sends;
        c->bus = HXM_BUS_MUSIC;
        c->pend_on = 1;
    }
}

/* a posted jump: the lane's voices go on from the new head's first frame,
 * keeping their interpolation taps (a seamless cut, like a loop) */
static void do_jumps(hxmix *m) {
    for (uint32_t ln = 0; ln < m->nlanes; ln++) {
        lane *L = &m->ln[ln];
        uint32_t r = atomic_load_explicit(&L->req, memory_order_acquire);
        if (r == atomic_load_explicit(&L->ack, memory_order_relaxed)) continue;
        const hxm_head *h = &L->heads[r & 0xFF];
        L->cur = (uint8_t)(r & 0xFF);
        L->head_len = h->data ? h->frames : 0;
        for (uint32_t i = 0; i < m->nv; i++) {
            voice *c = &m->v[i];
            if (!c->stream || c->lane != ln || (!c->active && !c->pend_on)) continue;
            c->data = h->data ? (const uint8_t *)h->data + c->ring_off : NULL;
            c->len = L->head_len;
            c->nf = 0; c->ph = 0; c->rp = 0;
        }
        L->wr_snap = L->head_len;
        L->rd_dirty = 0;
        atomic_store_explicit(&L->seg_at, h->at, memory_order_relaxed);
        atomic_store_explicit(&L->rd, 0, memory_order_relaxed);
        atomic_store_explicit(&L->wr, L->head_len, memory_order_relaxed);
        atomic_store_explicit(&L->ack, r, memory_order_release);
    }
}

/* ---- the output stage ------------------------------------------------------ */

/* sin and cos without libm (a freestanding build has none): Taylor terms
 * about 0, for |x| <= pi; enough for the band-pass's coefficients */
static double taylor(double x, int odd) {
    double t = odd ? x : 1.0, sum = t;
    for (int k = odd ? 3 : 2; k < 30; k += 2) { t *= -x * x / (double)((k - 1) * k); sum += t; }
    return sum;
}

/* 10^(-db/20) for a whole number of dB, 0..12, Q15 */
static const int32_t DB_DOWN[13] = { 32768, 29205, 26029, 23198, 20675, 18427, 16423,
                                     14637, 13045, 11627, 10362,  9235,  8231 };

static void do_output(hxmix *m, const hxm_output *o) {
    double fs = (double)m->cfg.rate, w0 = 2.0 * 3.14159265358979 * 2000.0 / fs;
    if (w0 > 3.1) w0 = 3.1;                     /* a rate under 4 kHz: the band sits at the top */
    double alpha = taylor(w0, 1) / (2.0 * 0.7), a0 = 1.0 + alpha;
    for (int b = 0; b < HXM_BUSES; b++) m->o_lv[b] = o->level[b] & 0x1FF;
    m->o_clar = 32768 - DB_DOWN[o->clarity_db > 12 ? 12 : o->clarity_db];
    m->o_b0 = (int64_t)(alpha / a0 * 268435456.0);
    m->o_a1 = (int64_t)(-2.0 * taylor(w0, 0) / a0 * 268435456.0);
    m->o_a2 = (int64_t)((1.0 - alpha) / a0 * 268435456.0);
    m->o_vatk = (int32_t)(65536.0 / (fs * 0.005) + 1);     /* 5 ms up */
    m->o_vrel = (int32_t)(65536.0 / (fs * 0.250) + 1);     /* 250 ms down */
    m->o_msa = (int32_t)(65536.0 / (fs * 0.4) + 1);        /* the mean square falls over 400 ms */
    m->o_msu = (int32_t)(65536.0 / (fs * 0.05) + 1);       /* and rises in 50: loud starts are caught */
    m->o_gup = (int32_t)(65536.0 / (fs * 2.0) + 1);        /* the gain rises over seconds */
    m->o_gdn = (int32_t)(65536.0 / (fs * 0.05) + 1);       /* and falls in tens of ms */
    if (!o->loudness) m->o_gain = 4096;
    m->o_loud = o->loudness != 0;
    m->o_lim = o->limiter != 0;
}

static uint64_t isqrt64(uint64_t v) {
    uint64_t r = 0;
    for (int b = 31; b >= 0; b--) { uint64_t t = r | ((uint64_t)1 << b); if (t * t <= v) r = t; }
    return r;
}

/* the buses (this pass's sums, wet effects in the effects bus) to one
 * stereo frame: levels, clarity, loudness, master, the limiter */
static void out_stage(hxmix *m, int64_t (*bl)[2], int16_t *outl, int16_t *outr) {
    int64_t v[2], other[2], mix[2];
    for (int ch = 0; ch < 2; ch++) {
        for (int b = 0; b < HXM_BUSES; b++) bl[b][ch] = (sat(bl[b][ch], 18) * m->o_lv[b]) >> 8;
        v[ch] = bl[HXM_BUS_VOICE][ch];
        other[ch] = bl[HXM_BUS_EFFECTS][ch] + bl[HXM_BUS_MUSIC][ch];
    }
    if (m->o_clar) {                              /* the voice bus's level, then the dip */
        int64_t lvl = ((v[0] < 0 ? -v[0] : v[0]) + (v[1] < 0 ? -v[1] : v[1])) << 7;
        m->o_venv += ((lvl - m->o_venv) * (lvl > m->o_venv ? m->o_vatk : m->o_vrel)) >> 16;
        int64_t k = m->o_venv >= 2048 << 8 ? m->o_clar : (m->o_clar * m->o_venv) / (2048 << 8);
        for (int ch = 0; ch < 2; ch++) {
            int64_t x = other[ch];
            int64_t y = (m->o_b0 * (x - m->o_x2[ch]) - m->o_a1 * m->o_y1[ch] - m->o_a2 * m->o_y2[ch]) >> 28;
            m->o_x2[ch] = m->o_x1[ch]; m->o_x1[ch] = x;
            m->o_y2[ch] = m->o_y1[ch]; m->o_y1[ch] = y;
            other[ch] = x - ((y * k) >> 15);
        }
    }
    for (int ch = 0; ch < 2; ch++) mix[ch] = sat(v[ch] + other[ch] + bl[HXM_BUS_UI][ch], 18);
    if (m->o_loud) {                              /* toward -20 dBFS RMS: 3277 */
        int64_t sq = (mix[0] * mix[0] + mix[1] * mix[1]) >> 1;
        m->o_ms += ((sq - m->o_ms) * (sq > m->o_ms ? m->o_msu : m->o_msa)) >> 16;
        if ((m->o_tick++ & 31) == 0) {
            uint64_t rms = isqrt64((uint64_t)(m->o_ms > 0 ? m->o_ms : 0));
            if (rms > 3277 / 16) {                    /* not near-silence */
                int64_t want = (int64_t)3277 * 4096 / (int64_t)rms;
                m->o_want = want < 2048 ? 2048 : want > 16384 ? 16384 : want;
            } else if (!m->o_want) m->o_want = m->o_gain;
        }
        int64_t d = m->o_want - m->o_gain;
        m->o_gain += (int32_t)((d * (d > 0 ? m->o_gup : m->o_gdn)) >> 16) + (d > 0) - (d < 0);
        for (int ch = 0; ch < 2; ch++) mix[ch] = (mix[ch] * m->o_gain) >> 12;
    }
    if (m->master < m->master_tgt) m->master++;
    else if (m->master > m->master_tgt) m->master--;
    for (int ch = 0; ch < 2; ch++) mix[ch] = (sat(mix[ch], 18) * m->master) >> 8;
    if (m->o_lim) {                               /* -0.8 dBFS */
        int64_t pk = mix[0] < 0 ? -mix[0] : mix[0], pr = mix[1] < 0 ? -mix[1] : mix[1];
        if (pr > pk) pk = pr;
        if ((pk * m->o_lgain) >> 15 > 30000) m->o_lgain = (int32_t)(30000 * 32768 / pk);
        for (int ch = 0; ch < 2; ch++) mix[ch] = (mix[ch] * m->o_lgain) >> 15;
        m->o_lgain += (32768 - m->o_lgain) >> 11;
    }
    *outl = (int16_t)sat(mix[0], 16);
    *outr = (int16_t)sat(mix[1], 16);
}

static void apply(hxmix *m, const cmd *c) {
    switch (c->op) {
    case C_SOUND:   m->snd[c->u.sound.n] = c->u.sound.s; break;
    case C_UNSOUND:
        for (uint32_t i = 0; i < m->nv; i++)
            if (m->v[i].hand_ok && m->v[i].sound == c->u.stop.n) { m->v[i].pend_off = 1; m->v[i].hand_ok = 0; }
        m->snd[c->u.stop.n].used = 0;
        break;
    case C_PLAY:    do_play(m, c->u.play.n, c->u.play.id, &c->u.play.o); break;
    case C_STOP:
        for (uint32_t i = 0; i < m->nv; i++)
            if (m->v[i].hand_ok && m->v[i].id == c->u.stop.id) stop_voice(&m->v[i]);
        break;
    case C_STOPSND:
        for (uint32_t i = 0; i < m->nv; i++)
            if (m->v[i].hand_ok && m->v[i].sound == c->u.stop.n) stop_voice(&m->v[i]);
        break;
    case C_STEER:   do_steer(m, c->u.steer.id, c->u.steer.vol, c->u.steer.pan, c->u.steer.ratio); break;
    case C_MASTER:  m->master_tgt = c->u.level & 0x1FF; break;
    case C_ECHO:    do_echo(m, &c->u.echo.e, c->u.echo.restart); break;
    case C_REVERB:  do_reverb(m, &c->u.reverb.r, c->u.reverb.restart); break;
    case C_SPLAY:
        do_stream_play(m, c->u.splay.lane, c->u.splay.vol, c->u.splay.pan,
                       (c->u.splay.echo & 15u) | ((c->u.splay.reverb & 15u) << 4));
        break;
    case C_SSTOP:
        for (uint32_t i = 0; i < m->nv; i++)
            if (m->v[i].stream && m->v[i].lane == c->u.lane) m->v[i].pend_off = 1;
        m->ln[c->u.lane].paused = 0;            /* a stopped lane starts over unpaused */
        m->ln[c->u.lane].pgain = 256;
        break;
    case C_SPAUSE:
        m->ln[c->u.spause.lane].paused = c->u.spause.on;
        break;
    case C_OUTPUT:  do_output(m, &c->u.output); break;
    }
}

static void lock(hxmix *m)   { while (atomic_flag_test_and_set_explicit(&m->qlock, memory_order_acquire)) ; }
static void unlock(hxmix *m) { atomic_flag_clear_explicit(&m->qlock, memory_order_release); }

/* push under the lock (taken by the caller) */
static int push_locked(hxmix *m, const cmd *c) {
    uint32_t t = atomic_load_explicit(&m->qtail, memory_order_relaxed);
    uint32_t h = atomic_load_explicit(&m->qhead, memory_order_acquire);
    if (t - h > m->qmask) return -1;
    m->q[t & m->qmask] = *c;
    atomic_store_explicit(&m->qtail, t + 1, memory_order_release);
    return 0;
}

static int push(hxmix *m, const cmd *c) {
    lock(m);
    int r = push_locked(m, c);
    unlock(m);
    return r;
}

static void drain(hxmix *m) {
    uint32_t h = atomic_load_explicit(&m->qhead, memory_order_relaxed);
    uint32_t t = atomic_load_explicit(&m->qtail, memory_order_acquire);
    while (h != t) { apply(m, &m->q[h & m->qmask]); h++; }
    atomic_store_explicit(&m->qhead, h, memory_order_release);
}

/* ---- the public calls ----------------------------------------------------- */

void hxm_config_default(hxm_config *c, uint32_t rate) {
    memset(c, 0, sizeof *c);
    c->rate = rate ? rate : 48000;
    c->voices = 16;
    c->sounds = 256;
    c->streams = 2;
    c->stream_ring_frames = c->rate / 4;
    c->stream_heads = 8;
    c->echo_max_frames = 16384;
    c->reverb = 1;
    c->queue = 256;
}

#ifndef HXM_NO_MALLOC
static void *def_alloc(size_t n, void *ctx) { (void)ctx; return malloc(n); }
static void  def_free(void *p, void *ctx)   { (void)ctx; free(p); }
#endif

static void *zalloc(const hxm_allocator *a, size_t n) {
    void *p = a->alloc(n ? n : 1, a->ctx);
    if (p) memset(p, 0, n);
    return p;
}

hxmix *hxm_create(const hxm_config *cfg) {
    hxm_allocator a = cfg->mem;
#ifndef HXM_NO_MALLOC
    if (!a.alloc) { a.alloc = def_alloc; a.free = def_free; }
#endif
    if (!a.alloc || !a.free || !cfg->rate || !cfg->voices || cfg->reserved >= cfg->voices) return NULL;
    if (cfg->streams > 255) return NULL;
    uint32_t q = cfg->queue ? cfg->queue : 256;
    if (q & (q - 1)) return NULL;

    hxmix *m = zalloc(&a, sizeof *m);
    if (!m) return NULL;
    m->cfg = *cfg;
    m->cfg.mem = a;
    m->nv = cfg->voices;
    m->nsounds = cfg->sounds;
    m->nlanes = cfg->streams;
    m->v = zalloc(&a, sizeof(voice) * m->nv);
    m->snd = zalloc(&a, sizeof(hsound) * (m->nsounds ? m->nsounds : 1));
    m->snd_used = zalloc(&a, m->nsounds ? m->nsounds : 1);
    m->ln = zalloc(&a, sizeof(lane) * (m->nlanes ? m->nlanes : 1));
    m->q = zalloc(&a, sizeof(cmd) * q);
    m->qmask = q - 1;
    int ok = m->v && m->snd && m->snd_used && m->ln && m->q;
    for (uint32_t i = 0; ok && i < m->nlanes; i++) {
        m->ln[i].size = cfg->stream_ring_frames ? cfg->stream_ring_frames : cfg->rate / 4;
        m->ln[i].ring = zalloc(&a, (size_t)m->ln[i].size * 4);
        m->ln[i].closed_at = (uint32_t)-2;      /* free from the start */
        m->ln[i].pgain = 256;
        m->ln[i].heads = zalloc(&a, sizeof(hxm_head) * (cfg->stream_heads ? cfg->stream_heads : 8));
        ok = m->ln[i].ring != NULL && m->ln[i].heads != NULL;
    }
    if (ok && cfg->echo_max_frames) ok = (m->eb = zalloc(&a, (size_t)cfg->echo_max_frames * 4)) != NULL;
    if (ok && cfg->reverb) ok = (m->rb = zalloc(&a, 2 * RVB_RING * sizeof(int16_t))) != NULL;
    if (!ok) { hxm_destroy(m); return NULL; }

    m->master = 0;
    m->master_tgt = 256;
    for (int b = 0; b < HXM_BUSES; b++) m->o_lv[b] = 256;
    m->o_gain = 4096;
    m->o_lgain = 32768;
    m->next_id = 1;
    atomic_flag_clear(&m->qlock);
    return m;
}

void hxm_destroy(hxmix *m) {
    if (!m) return;
    hxm_allocator *a = &m->cfg.mem;
    if (m->ln) for (uint32_t i = 0; i < m->nlanes; i++) {
        if (m->ln[i].ring) a->free(m->ln[i].ring, a->ctx);
        if (m->ln[i].heads) a->free(m->ln[i].heads, a->ctx);
    }
    if (m->v) a->free(m->v, a->ctx);
    if (m->snd) a->free(m->snd, a->ctx);
    if (m->snd_used) a->free(m->snd_used, a->ctx);
    if (m->ln) a->free(m->ln, a->ctx);
    if (m->q) a->free(m->q, a->ctx);
    if (m->eb) a->free(m->eb, a->ctx);
    if (m->rb) a->free(m->rb, a->ctx);
    a->free(m, a->ctx);
}

void hxm_render(hxmix *m, int16_t *out, uint32_t frames) {
    drain(m);
    for (uint32_t i = 0; i < m->nlanes; i++)
        m->ln[i].wr_snap = atomic_load_explicit(&m->ln[i].wr, memory_order_acquire);
    do_jumps(m);
    for (uint32_t i = 0; i < frames; i++) pass(m, &out[2 * i], &out[2 * i + 1]);
    uint32_t n = 0;
    for (uint32_t i = 0; i < m->nv; i++) n += m->v[i].active;
    atomic_store_explicit(&m->n_active, n, memory_order_relaxed);
    atomic_fetch_add_explicit(&m->n_frames, frames, memory_order_relaxed);
    atomic_fetch_add_explicit(&m->renders, 1, memory_order_release);
}

uint32_t hxm_frames(const hxmix *m) {
    return atomic_load_explicit(&((hxmix *)m)->n_frames, memory_order_relaxed);
}

uint32_t hxm_rate(const hxmix *m) { return m->cfg.rate; }

int hxm_output_set(hxmix *m, const hxm_output *o) {
    cmd c;
    if (!m->cfg.output_stage || !o) return -1;
    c.op = C_OUTPUT;
    c.u.output = *o;
    return push(m, &c);
}

static int make_sound(const hxmix *m, const hxm_sound *s, hsound *h) {
    memset(h, 0, sizeof *h);
    if (!s->data || !s->frames || s->format > HXM_IMA) return -1;
    if (s->channels != 1 && s->channels != 2 && s->channels != 0) return -1;
    if (s->format == HXM_IMA && (s->channels == 2 || s->block_align < 5 || s->block_align > 0x1FFF)) return -1;
    if (s->loop && (s->loop_start >= s->frames || (s->loop_end && (s->loop_end <= s->loop_start || s->loop_end > s->frames))))
        return -1;
    h->data = s->data;
    h->len = s->frames;
    h->w16 = s->format == HXM_S16;
    h->adpcm = s->format == HXM_IMA;
    h->stereo = s->channels == 2;
    h->balign = s->block_align;
    h->step = s->rate ? rate_step(s->rate, m->cfg.rate) : (s->step & 0xFFFFF);
    h->loop = s->loop != 0;
    h->ls = s->loop_start;
    h->le = s->loop_end;
    h->reps = s->repeats;
    h->vol = s->volume & 0x1FF;
    h->pan = s->pan;
    h->sends = (uint8_t)((s->echo & 15) | ((s->reverb & 15) << 4));
    h->h6 = s->venv.mode ? ((uint32_t)(s->venv.mode & 3) << 30) | ((uint32_t)(s->venv.attack & 127) << 23) |
                           ((uint32_t)(s->venv.decay & 127) << 16) | ((uint32_t)s->venv.sustain << 8) |
                           (s->venv.release & 127u)
                         : 0;
    h->h7 = s->penv.mode ? ((uint32_t)(s->penv.mode & 3) << 30) | ((uint32_t)(s->penv.time & 127) << 23) |
                           ((uint32_t)(uint8_t)s->penv.start << 8) | (uint8_t)s->penv.end
                         : 0;
    h->used = 1;
    return 0;
}

int hxm_sound_add(hxmix *m, const hxm_sound *s) {
    cmd c;
    c.op = C_SOUND;
    if (make_sound(m, s, &c.u.sound.s)) return -1;
    lock(m);
    int n = -1;
    for (uint32_t i = 0; i < m->nsounds; i++) if (!m->snd_used[i]) { n = (int)i; break; }
    if (n >= 0) {
        c.u.sound.n = (uint16_t)n;
        if (push_locked(m, &c)) n = -1;
        else m->snd_used[n] = 1;
    }
    unlock(m);
    return n;
}

int hxm_sound_set(hxmix *m, int n, const hxm_sound *s) {
    cmd c;
    if (n < 0 || (uint32_t)n >= m->nsounds) return -1;
    c.op = C_SOUND;
    c.u.sound.n = (uint16_t)n;
    if (make_sound(m, s, &c.u.sound.s)) return -1;
    lock(m);
    int r = m->snd_used[n] ? push_locked(m, &c) : -1;
    unlock(m);
    return r;
}

void hxm_sound_remove(hxmix *m, int n) {
    cmd c;
    if (n < 0 || (uint32_t)n >= m->nsounds) return;
    c.op = C_UNSOUND;
    c.u.stop.n = (uint16_t)n;
    lock(m);
    if (m->snd_used[n] && !push_locked(m, &c)) m->snd_used[n] = 0;
    unlock(m);
}

hxm_id hxm_play(hxmix *m, int n, const hxm_play_opts *o) {
    cmd c;
    if (n < 0 || (uint32_t)n >= m->nsounds) return 0;
    c.op = C_PLAY;
    c.u.play.n = (uint16_t)n;
    if (o) c.u.play.o = *o; else memset(&c.u.play.o, 0, sizeof c.u.play.o);
    lock(m);
    hxm_id id = 0;
    if (m->snd_used[n]) {
        id = m->next_id++;
        if (!m->next_id) m->next_id = 1;
        c.u.play.id = id;
        if (push_locked(m, &c)) id = 0;
    }
    unlock(m);
    return id;
}

int hxm_stop(hxmix *m, hxm_id id) {
    cmd c; c.op = C_STOP; c.u.stop.id = id; c.u.stop.n = 0;
    return id ? push(m, &c) : -1;
}

int hxm_stop_sound(hxmix *m, int n) {
    cmd c;
    if (n < 0 || (uint32_t)n >= m->nsounds) return -1;
    c.op = C_STOPSND; c.u.stop.n = (uint16_t)n; c.u.stop.id = 0;
    return push(m, &c);
}

int hxm_steer(hxmix *m, hxm_id id, uint16_t vol, int8_t pan, uint16_t ratio) {
    cmd c; c.op = C_STEER;
    c.u.steer.id = id; c.u.steer.vol = vol; c.u.steer.pan = pan; c.u.steer.ratio = ratio;
    return id ? push(m, &c) : -1;
}

int hxm_master(hxmix *m, uint16_t level) {
    cmd c; c.op = C_MASTER; c.u.level = level;
    return push(m, &c);
}

int hxm_echo_set(hxmix *m, const hxm_echo *e, int restart) {
    cmd c; c.op = C_ECHO; c.u.echo.e = *e; c.u.echo.restart = restart != 0;
    return m->eb || !e->frames ? push(m, &c) : -1;
}

int hxm_reverb_set(hxmix *m, const hxm_reverb *r, int restart) {
    cmd c; c.op = C_REVERB; c.u.reverb.r = *r; c.u.reverb.restart = restart != 0;
    return m->rb || !r->on ? push(m, &c) : -1;
}

/* ---- streams -------------------------------------------------------------- */

int hxm_stream_open(hxmix *m, const hxm_stream_desc *d) {
    if (!d || (d->format != HXM_U8 && d->format != HXM_S16) || (d->channels != 1 && d->channels != 2) || !d->rate)
        return -1;
    if (d->head_frames && !d->head) return -1;
    uint32_t maxh = m->cfg.stream_heads ? m->cfg.stream_heads : 8;
    if (d->nheads > maxh || (d->nheads && !d->heads)) return -1;
    for (uint32_t k = 0; k < d->nheads; k++) if (d->heads[k].frames && !d->heads[k].data) return -1;
    uint32_t now = atomic_load_explicit(&m->renders, memory_order_acquire);
    lock(m);
    int n = -1;
    for (uint32_t i = 0; i < m->nlanes; i++) {
        lane *L = &m->ln[i];
        /* a closed lane's last voice is stopped by the render after the close */
        if (!L->open && (int32_t)(now - L->closed_at) >= 2) { n = (int)i; break; }
    }
    if (n >= 0) {
        lane *L = &m->ln[n];
        L->open = 1;
        L->desc = *d;
        if (d->nheads) {
            memcpy(L->heads, d->heads, sizeof(hxm_head) * d->nheads);
            L->nheads = d->nheads;
        } else {
            L->heads[0].data = d->head; L->heads[0].frames = d->head ? d->head_frames : 0; L->heads[0].at = 0;
            L->nheads = 1;
        }
        L->cur = 0;
        L->head_len = L->heads[0].data ? L->heads[0].frames : 0;
        L->fsize = (uint8_t)((d->format == HXM_S16 ? 2 : 1) * d->channels);
        atomic_store_explicit(&L->req, 0, memory_order_relaxed);
        atomic_store_explicit(&L->ack, 0, memory_order_relaxed);
        atomic_store_explicit(&L->seg_at, L->heads[0].at, memory_order_relaxed);
        atomic_store_explicit(&L->rd, 0, memory_order_relaxed);
        atomic_store_explicit(&L->under, 0, memory_order_relaxed);
        atomic_store_explicit(&L->wr, L->head_len, memory_order_release);
    }
    unlock(m);
    return n;
}

static lane *lane_of(const hxmix *m, int n) {
    return (n >= 0 && (uint32_t)n < m->nlanes && m->ln[n].open) ? &m->ln[n] : NULL;
}

static int jump_pending(lane *L) {
    return atomic_load_explicit(&L->req, memory_order_relaxed) !=
           atomic_load_explicit(&L->ack, memory_order_acquire);
}

int hxm_stream_jump(hxmix *m, int n, int head) {
    lane *L = lane_of(m, n);
    if (!L || head < 0 || head >= L->nheads) return -1;
    uint32_t gen = (atomic_load_explicit(&L->req, memory_order_relaxed) >> 8) + 1;
    atomic_store_explicit(&L->req, (gen << 8) | (uint32_t)head, memory_order_release);
    return 0;
}

int hxm_stream_jump_pending(const hxmix *m, int n) {
    lane *L = lane_of(m, n);
    return L ? jump_pending(L) : 0;
}

uint32_t hxm_stream_next_frame(const hxmix *m, int n) {
    lane *L = lane_of(m, n);
    if (!L) return 0;
    uint32_t r = atomic_load_explicit(&L->req, memory_order_relaxed);
    if (r != atomic_load_explicit(&L->ack, memory_order_acquire)) {   /* where the jump will need data */
        const hxm_head *h = &L->heads[r & 0xFF];
        return h->at + (h->data ? h->frames : 0);
    }
    return atomic_load_explicit(&L->seg_at, memory_order_relaxed) +
           atomic_load_explicit(&L->wr, memory_order_relaxed);
}

uint32_t hxm_stream_space(hxmix *m, int n) {
    lane *L = lane_of(m, n);
    if (!L || jump_pending(L)) return 0;
    uint32_t wr = atomic_load_explicit(&L->wr, memory_order_relaxed);
    uint32_t rd = atomic_load_explicit(&L->rd, memory_order_acquire);
    if ((int32_t)(rd - L->head_len) < 0) rd = L->head_len;
    uint32_t used = wr - rd;
    return used >= L->size ? 0 : L->size - used;
}

uint32_t hxm_stream_write(hxmix *m, int n, const void *frames, uint32_t count) {
    lane *L = lane_of(m, n);
    if (!L || !frames) return 0;
    uint32_t space = hxm_stream_space(m, n);
    if (count > space) count = space;
    /* Nothing to write: touch nothing. (With a jump pending, space is 0 and
     * the mixer may be resetting wr right now; a load-and-store-back here
     * would undo that reset.) */
    if (!count) return 0;
    uint32_t wr = atomic_load_explicit(&L->wr, memory_order_relaxed);
    const uint8_t *src = frames;
    uint32_t slot = (wr - L->head_len) % L->size, done = 0;
    while (done < count) {
        uint32_t k = L->size - slot;
        if (k > count - done) k = count - done;
        memcpy(L->ring + (size_t)slot * L->fsize, src + (size_t)done * L->fsize, (size_t)k * L->fsize);
        done += k;
        slot = 0;
    }
    atomic_store_explicit(&L->wr, wr + count, memory_order_release);
    return count;
}

int hxm_stream_play(hxmix *m, int n, uint16_t vol, int8_t pan, uint8_t echo, uint8_t reverb) {
    if (!lane_of(m, n)) return -1;
    cmd c; c.op = C_SPLAY;
    c.u.splay.lane = (uint16_t)n; c.u.splay.vol = vol; c.u.splay.pan = pan;
    c.u.splay.echo = echo; c.u.splay.reverb = reverb;
    return push(m, &c);
}

int hxm_stream_pause(hxmix *m, int n, int paused) {
    if (!lane_of(m, n)) return -1;
    cmd c; c.op = C_SPAUSE;
    c.u.spause.lane = (uint16_t)n; c.u.spause.on = paused != 0;
    return push(m, &c);
}

int hxm_stream_stop(hxmix *m, int n) {
    if (!lane_of(m, n)) return -1;
    cmd c; c.op = C_SSTOP; c.u.lane = (uint16_t)n;
    return push(m, &c);
}

void hxm_stream_close(hxmix *m, int n) {
    lane *L = lane_of(m, n);
    if (!L) return;
    cmd c; c.op = C_SSTOP; c.u.lane = (uint16_t)n;
    lock(m);
    while (push_locked(m, &c)) { unlock(m); lock(m); }   /* the stop must get in */
    L->open = 0;
    L->closed_at = atomic_load_explicit(&m->renders, memory_order_acquire);
    unlock(m);
}

uint32_t hxm_stream_position(const hxmix *m, int n) {
    if (n < 0 || (uint32_t)n >= m->nlanes) return 0;
    lane *L = &((hxmix *)m)->ln[n];
    return atomic_load_explicit(&L->seg_at, memory_order_relaxed) +
           atomic_load_explicit(&L->rd, memory_order_acquire);
}

uint32_t hxm_stream_underruns(const hxmix *m, int n) {
    if (n < 0 || (uint32_t)n >= m->nlanes) return 0;
    return atomic_load_explicit(&((hxmix *)m)->ln[n].under, memory_order_relaxed);
}

uint32_t hxm_dropped(const hxmix *m) {
    return atomic_load_explicit(&((hxmix *)m)->n_dropped, memory_order_relaxed);
}

uint32_t hxm_active_voices(const hxmix *m) {
    return atomic_load_explicit(&((hxmix *)m)->n_active, memory_order_relaxed);
}
