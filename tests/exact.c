/* ============================================================
 *  exact.c -- hxmix against the HX-422 model, sample for sample.
 *
 *  tests/ref/mix_ref.c is the cart's golden model (the Verilog is
 *  co-simulated against it). Built with MIX_REF_LIB it is just the
 *  model. This test drives it and hxmix with the same random sounds
 *  (8-bit, 16-bit, IMA ADPCM; loops, counted loops, envelopes), plays
 *  with overrides, stops, steers, master moves, echo and reverb
 *  settings, and two streams (mono 16-bit, stereo 8-bit) fed in random
 *  bursts so they also underrun, and compares every output frame.
 *
 *  Each seed is an hxci test (hxtests.h): seed_1, seed_2 and seed_3, 3
 *  million frames each. The model's state is global, so each seed resets
 *  it first: they pass in one process as well as in one each.
 *
 *  Public domain (CC0). No warranty.
 * ============================================================ */
#define MIX_REF_LIB
#include "ref/mix_ref.c"

#define HXTESTS_IMPLEMENTATION
#define HXTESTS_SUITE "exact"
#include "hxtests.h"

#include "hxmix.h"

#define RATE        46875
#define RING        3000
#define ECHO_BASE   0x60000
#define RVB_BASE    0x70000
#define RING0       0x78000
#define RING1       0x7A000
#define NSOUNDS     24

static uint32_t seed = 1;
static uint32_t rn(void) { seed = seed * 1664525u + 1013904223u; return seed >> 8; }
static uint32_t rr(uint32_t n) { return n ? rn() % n : 0; }

static hxmix *M;
static uint32_t data_at = 0;

/* the model's side of the per-play bookkeeping */
static hxm_id mirror[NV];          /* the play each voice last got */
static int id_sound[1 << 16];      /* play id -> sound (ids stay small here) */
static hxm_id ids[64]; static int nids;

/* ---- sounds ------------------------------------------------------------ */
static void make_sound(int h) {
    int kind = (int)rr(3);                       /* 0 u8, 1 s16, 2 ima */
    hxm_sound s;
    memset(&s, 0, sizeof s);
    uint32_t base = data_at, len, balign = 0;
    if (kind == 2) {
        static const uint32_t B[4] = { 36, 256, 512, 1024 };
        balign = B[rr(4)];
        uint32_t spb = 2 * balign - 7, nb = 1 + rr(12);
        len = nb * spb - rr(spb);
        for (uint32_t b = 0; b < nb; b++)
            for (uint32_t k = 0; k < balign; k++) sram[base + b * balign + k] = (uint8_t)rn();
        data_at += nb * balign;
    } else {
        len = 64 + rr(9000);
        uint32_t bytes = len << kind;
        double f = 0.001 + rr(1000) / 4000.0;
        for (uint32_t i = 0; i < len; i++) {
            int v = (int)(sin(i * f) * 12000.0) + (int)rr(4000) - 2000;
            if (kind) { sram[base + 2 * i] = (uint8_t)v; sram[base + 2 * i + 1] = (uint8_t)(v >> 8); }
            else sram[base + i] = (uint8_t)((v >> 8) ^ 0x80);
        }
        data_at += bytes;
    }
    data_at = (data_at + 3) & ~3u;
    if (data_at > ECHO_BASE) { fprintf(stderr, "sample space full\n"); exit(2); }

    int loop = rr(2), reps = rr(3) ? 0 : (int)rr(4);
    uint32_t ls = 0, le = 0;
    if (loop) {
        ls = rr(len / 2);
        le = rr(2) ? 0 : ls + 1 + rr(len - ls - 1);
    }
    uint32_t vol = rr(512), sends = rr(256), step = 0x2000 + rr(0x3E000);
    int pan = (int)rr(256) - 128;
    uint32_t h6 = 0, h7 = 0;
    if (rr(2)) h6 = (rr(4) << 30) | (rr(128) << 23) | (rr(128) << 16) | (rr(256) << 8) | rr(128);
    if (rr(3) == 0) h7 = (rr(4) << 30) | (rr(128) << 23) | (rr(256) << 8) | rr(256);

    /* the model's record */
    htab[h][0] = base | ((uint32_t)(kind == 1) << 24) | ((uint32_t)loop << 26) | ((uint32_t)(kind == 2) << 29);
    htab[h][1] = len | (balign << 19);
    htab[h][2] = (vol << 20) | sends;
    htab[h][3] = step | ((uint32_t)(uint8_t)pan << 20);
    htab[h][4] = ls | ((uint32_t)reps << 24);
    htab[h][5] = le;
    htab[h][6] = h6;
    htab[h][7] = h7;

    /* hxmix's */
    s.data = &sram[base]; s.frames = len; s.channels = 1;
    s.format = kind == 0 ? HXM_U8 : kind == 1 ? HXM_S16 : HXM_IMA;
    s.block_align = (uint16_t)balign;
    s.step = step;
    s.loop = (uint8_t)loop; s.repeats = (uint8_t)reps; s.loop_start = ls; s.loop_end = le;
    s.volume = (uint16_t)vol; s.pan = (int8_t)pan;
    s.echo = sends & 15; s.reverb = sends >> 4;
    s.venv.mode = h6 >> 30; s.venv.attack = (h6 >> 23) & 127; s.venv.decay = (h6 >> 16) & 127;
    s.venv.sustain = (h6 >> 8) & 255; s.venv.release = h6 & 127;
    s.penv.mode = h7 >> 30; s.penv.time = (h7 >> 23) & 127;
    s.penv.start = (int8_t)(h7 >> 8); s.penv.end = (int8_t)h7;
    int n = hxm_sound_add(M, &s);
    if (n != h) { fprintf(stderr, "sound %d added as %d\n", h, n); exit(2); }
}

/* ---- streams ------------------------------------------------------------ */
typedef struct { int w16, st, lane; uint32_t head_base, head_len, ring_base, wr; } strm;
static strm S[2];

static uint8_t stream_byte(int l, uint32_t frame, uint32_t b) {
    uint32_t x = frame * 2654435761u ^ (b + 1) * 40503u ^ (uint32_t)l * 977u;
    return (uint8_t)((x >> 13) ^ (frame >> 3));
}

static void open_stream(int l, int w16, int st, uint32_t head_len, uint32_t ring_base) {
    strm *s = &S[l];
    uint32_t fs = (uint32_t)((w16 ? 2 : 1) * (st ? 2 : 1));
    s->w16 = w16; s->st = st; s->head_len = head_len; s->ring_base = ring_base;
    s->head_base = data_at;
    for (uint32_t f = 0; f < head_len; f++)
        for (uint32_t b = 0; b < fs; b++) sram[data_at + f * fs + b] = stream_byte(l, f, b);
    data_at = (data_at + head_len * fs + 3) & ~3u;
    hxm_stream_desc d = { w16 ? HXM_S16 : HXM_U8, (uint8_t)(st ? 2 : 1), 22050 + 11025u * (uint32_t)l,
                          &sram[s->head_base], head_len };
    s->lane = hxm_stream_open(M, &d);
    if (s->lane != l) { fprintf(stderr, "stream lane %d opened as %d\n", l, s->lane); exit(2); }
    s->wr = head_len;
    lane_wr[l] = head_len;
}

static void play_stream(int l, int first_voice, uint32_t vol, int pan, uint32_t sends) {
    strm *s = &S[l];
    uint32_t rate = 22050 + 11025u * (uint32_t)l;
    uint32_t step = (uint32_t)((((uint64_t)rate << 16) + RATE / 2) / RATE);
    for (int k = 0; k < (s->st ? 2 : 1); k++) {
        int v = first_voice + k;
        uint32_t off = k ? (s->w16 ? 2u : 1u) : 0u;
        uint32_t gl = vol, gr = vol;
        if (pan > 0) gl = (vol * (uint32_t)(128 - pan)) >> 7;
        if (pan < 0) gr = (vol * (uint32_t)(128 + pan)) >> 7;
        if (s->st && k == 0) gr = 0;
        if (s->st && k == 1) gl = 0;
        memset(cfg[v], 0, sizeof cfg[v]);
        cfg[v][0] = (s->head_base + off) | ((uint32_t)s->w16 << 24) | ((uint32_t)s->st << 25) |
                    (1u << 27) | ((uint32_t)l << 28);
        cfg[v][1] = s->head_len;
        cfg[v][3] = step;
        cfg[v][4] = (gl & 0x1FF) | ((gr & 0x1FF) << 16);
        cfg[v][5] = s->ring_base + off;
        cfg[v][6] = RING;
        cfg[v][7] = sends;
        uint16_t m = (uint16_t)(1u << v);           /* the 65816's key-on */
        pend_on |= m; vhand_ok &= (uint16_t)~m;
        envv &= (uint16_t)~m; venv &= (uint16_t)~m; relq &= (uint16_t)~m;
        mirror[v] = 0;
    }
    hxm_stream_play(M, l, (uint16_t)vol, (int8_t)pan, sends & 15, sends >> 4);
}

static void feed(int l) {
    strm *s = &S[l];
    uint32_t fs = (uint32_t)((s->w16 ? 2 : 1) * (s->st ? 2 : 1));
    uint32_t space = hxm_stream_space(M, l);
    uint32_t n = rr(4) == 0 ? 0 : rr(space + 1);
    static uint8_t buf[RING * 4];
    for (uint32_t i = 0; i < n; i++) {
        uint32_t f = s->wr + i, slot = (f - s->head_len) % RING;
        for (uint32_t b = 0; b < fs; b++) {
            buf[i * fs + b] = stream_byte(l, f, b);
            sram[s->ring_base + slot * fs + b] = buf[i * fs + b];
        }
    }
    if (hxm_stream_write(M, l, buf, n) != n) { fprintf(stderr, "stream write short\n"); exit(2); }
    s->wr += n;
    lane_wr[l] = s->wr & 0xFFFFF;
}

/* ---- events -------------------------------------------------------------- */
static void ev_play(void) {
    int h = (int)rr(NSOUNDS);
    hxm_play_opts o;
    memset(&o, 0, sizeof o);
    if (rr(3) == 0) { o.set |= HXM_SET_VOLUME; o.volume = (uint16_t)rr(512); tg_volo = o.volume; tg_volo_on = 1; }
    if (rr(3) == 0) { o.set |= HXM_SET_PAN; o.pan = (int8_t)((int)rr(256) - 128); tg_pano = o.pan; tg_pano_on = 1; }
    if (rr(3) == 0) { o.set |= HXM_SET_RATIO; o.ratio = (uint16_t)(0x1000 + rr(0xC000)); tg_pito = o.ratio; tg_pito_on = 1; }
    if (rr(4) == 0) {
        o.set |= HXM_SET_SENDS; o.echo = (uint8_t)rr(16); o.reverb = (uint8_t)rr(16);
        tg_sendo = (uint32_t)(o.echo | (o.reverb << 4)); tg_sendo_on = 1;
    }
    hxm_id id = hxm_play(M, h, &o);
    if (!id) { fprintf(stderr, "play refused\n"); exit(2); }
    trigger(h);
    if (tg_last != 0xFF) mirror[tg_last] = id;
    id_sound[id & 0xFFFF] = h;
    ids[nids++ & 63] = id;
}

static void ev_stop_sound(void) {
    int h = (int)rr(NSOUNDS);
    for (int v = 0; v < NV; v++)
        if (((vhand_ok >> v) & 1) && vhand[v] == h) {
            if ((venv >> v) & 1) relq |= (uint16_t)(1u << v);
            else pend_off |= (uint16_t)(1u << v);
        }
    hxm_stop_sound(M, h);
}

static void ev_stop(void) {
    if (!nids) return;
    hxm_id id = ids[rr(nids < 64 ? nids : 64)];
    for (int v = 0; v < NV; v++)
        if (((vhand_ok >> v) & 1) && mirror[v] == id) {
            if ((venv >> v) & 1) relq |= (uint16_t)(1u << v);
            else pend_off |= (uint16_t)(1u << v);
        }
    hxm_stop(M, id);
}

static void ev_steer(void) {
    if (!nids) return;
    hxm_id id = ids[rr(nids < 64 ? nids : 64)];
    uint32_t vol = rr(512), rat = 0x1000 + rr(0xC000);
    int pan = (int)rr(256) - 128;
    for (int v = 0; v < NV; v++)
        if (((vhand_ok >> v) & 1) && mirror[v] == id) {
            st_h = id_sound[id & 0xFFFF]; st_vol = vol; st_pan = pan; st_rat = rat;
            steer(v);
        }
    hxm_steer(M, id, (uint16_t)vol, (int8_t)pan, (uint16_t)rat);
}

static void ev_master(void) {
    uint32_t t = rr(4) ? 256 : rr(512);
    master_tgt = (int32_t)t;
    hxm_master(M, (uint16_t)t);
}

static void ev_echo(void) {
    hxm_echo e;
    memset(&e, 0, sizeof e);
    int restart = rr(2) || !(fxp[1] & 0xFFFF);
    e.frames = (uint16_t)(rr(5) == 0 ? 0 : 1 + rr(12000));
    if (!restart) e.frames = (uint16_t)(fxp[1] & 0xFFFF);
    e.feedback = (int16_t)((int)rr(60000) - 30000);
    e.write = rr(6) != 0; e.pingpong = rr(2); e.known_clear = rr(4) == 0;
    e.vol_l = (int16_t)((int)rr(65536) - 32768); e.vol_r = (int16_t)((int)rr(65536) - 32768);
    for (int k = 0; k < 8; k++) e.fir[k] = (int8_t)(k == 0 ? 64 + rr(64) : (int)rr(64) - 32);
    uint32_t p4 = 0, p5 = 0;
    for (int k = 0; k < 4; k++) { p4 |= (uint32_t)(uint8_t)e.fir[k] << (8 * k); p5 |= (uint32_t)(uint8_t)e.fir[4 + k] << (8 * k); }
    fx_param(0, ECHO_BASE);
    fx_param(2, (uint16_t)e.feedback | ((uint32_t)e.write << 16) | ((uint32_t)e.pingpong << 17) |
                ((uint32_t)e.known_clear << 18));
    fx_param(3, (uint16_t)e.vol_l | ((uint32_t)(uint16_t)e.vol_r << 16));
    fx_param(4, p4); fx_param(5, p5);
    if (restart) fx_param(1, e.frames);
    hxm_echo_set(M, &e, restart);
}

static void ev_reverb(void) {
    hxm_reverb r;
    memset(&r, 0, sizeof r);
    int restart = rr(2);
    r.on = rr(4) != 0; r.known_clear = rr(4) == 0;
    r.room = (int16_t)rr(32000); r.damp = (uint16_t)rr(32768); r.input = (int16_t)rr(32768);
    r.vol_l = (int16_t)((int)rr(16384) - 4096); r.vol_r = (int16_t)((int)rr(16384) - 4096);
    fx_param(7, (uint16_t)r.room | ((uint32_t)r.damp << 16));
    fx_param(8, (uint16_t)r.input);
    fx_param(9, (uint16_t)r.vol_l | ((uint32_t)(uint16_t)r.vol_r << 16));
    uint32_t p6 = RVB_BASE | ((uint32_t)r.on << 24) | ((uint32_t)r.known_clear << 25);
    if (restart) fx_param(6, p6);
    else {   /* the on/clear bits without a restart: the model holds them in P6 too */
        fxp[6] = p6;
    }
    hxm_reverb_set(M, &r, restart);
}

/* one seed's run: 0 if every frame matched the model */
/* every seed from the state a fresh process starts in, so seeds can share one (as
   the test program does when run by itself): the model's state (mix_ref.c's
   "the model" block, which stays verbatim) and this file's */
#define ZERO(x) memset(&(x), 0, sizeof (x))
static void reset(void) {
    ZERO(sram); ZERO(cfg); ZERO(active); ZERO(pend_on); ZERO(pend_off);
    ZERO(lane_wr); ZERO(lane_rd); ZERO(lane_wlat); ZERO(lane_under); ZERO(htab);
    ZERO(vhand); tg_last = 0xFF; ZERO(vhand_ok);
    ZERO(dropped); ZERO(tg_volo_on); ZERO(tg_pano_on); ZERO(tg_pito_on); ZERO(tg_h); ZERO(tg_w);
    ZERO(tg_volo); ZERO(tg_pito); ZERO(tg_lat); ZERO(tg_pano);
    master = 0; master_tgt = 256;
    ZERO(envv); ZERO(venv); ZERO(relq); ZERO(npass);
    ZERO(fxp); ZERO(fx_n); ZERO(fx_lat); ZERO(tg_sendo); ZERO(tg_sendo_on);
    ZERO(st_vol); ZERO(st_rat); ZERO(st_h); ZERO(st_pan); ZERO(st_last);
    ZERO(epos); ZERO(efill); ZERO(ehl); ZERO(ehr); ZERO(rptr); ZERO(rfill);
    ZERO(rcf); ZERO(rwet); ZERO(rprev); ZERO(rphase);
    M = NULL; data_at = 0; ZERO(mirror); ZERO(id_sound); ZERO(ids); ZERO(nids); ZERO(S);
}

static int run(uint32_t seed0, uint32_t total) {
    reset();
    seed = seed0;
    make_rom();
    make_exp();

    hxm_config c;
    hxm_config_default(&c, RATE);
    c.voices = NV; c.reserved = 3; c.sounds = 256; c.streams = 2;
    c.stream_ring_frames = RING; c.echo_max_frames = 16384; c.reverb = 1; c.queue = 1024;
    M = hxm_create(&c);
    if (!M) { fprintf(stderr, "create failed\n"); return 2; }

    for (int h = 0; h < NSOUNDS; h++) make_sound(h);
    open_stream(0, 1, 0, 1500, RING0);
    open_stream(1, 0, 1, 400, RING1);

    static int16_t out[2 * 4096];
    uint32_t done = 0, events = 0, streams_on = 0;
    uint32_t stream_at = 5000 + rr(20000);
    while (done < total) {
        if (!streams_on && done >= stream_at) {
            play_stream(0, 0, 200 + rr(300), (int)rr(256) - 128, rr(256));
            play_stream(1, 1, 200 + rr(300), (int)rr(256) - 128, rr(256));
            streams_on = 1;
        }
        int nev = (int)rr(4);
        for (int e = 0; e < nev; e++, events++) {
            uint32_t k = rr(100);
            if (k < 45) ev_play();
            else if (k < 55) ev_stop_sound();
            else if (k < 68) ev_stop();
            else if (k < 82) ev_steer();
            else if (k < 86) ev_master();
            else if (k < 93) ev_echo();
            else ev_reverb();
        }
        if (streams_on) { feed(0); feed(1); }
        uint32_t n = 1 + rr(rr(8) ? 600 : 4000);
        if (n > total - done) n = total - done;
        hxm_render(M, out, n);
        for (uint32_t i = 0; i < n; i++) {
            int16_t l, r;
            pass(&l, &r);
            if (l != out[2 * i] || r != out[2 * i + 1]) {
                fprintf(stderr, "seed %u: frame %u differs: model %d,%d hxmix %d,%d (after %u events)\n",
                        (unsigned)seed0, done + i, l, r,
                        out[2 * i], out[2 * i + 1], events);
                return 1;
            }
        }
        done += n;
        for (int l = 0; l < 2; l++) {
            if (hxm_stream_underruns(M, l) != (uint32_t)lane_under[l]) {
                fprintf(stderr, "frame %u: lane %d underruns model %d hxmix %u\n", done, l,
                        lane_under[l], hxm_stream_underruns(M, l));
                return 1;
            }
        }
        if (hxm_dropped(M) != (uint32_t)dropped) {
            fprintf(stderr, "frame %u: dropped model %d hxmix %u\n", done, dropped, hxm_dropped(M));
            return 1;
        }
    }
    hxtests_note("seed %u: %u frames, %u events, bit-exact (dropped %d, underruns %d/%d, stream positions %u/%u)",
           (unsigned)seed0, total, events, dropped,
           lane_under[0], lane_under[1], hxm_stream_position(M, 0), hxm_stream_position(M, 1));
    hxm_destroy(M);
    return 0;
}

HXTEST(seed_1, .timeout_ms = 600000) { HXCHECK(run(1, 3000000) == 0); }
HXTEST(seed_2, .timeout_ms = 600000) { HXCHECK(run(2, 3000000) == 0); }
HXTEST(seed_3, .timeout_ms = 600000) { HXCHECK(run(3, 3000000) == 0); }

HXTESTS_MAIN()
