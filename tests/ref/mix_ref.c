/* ============================================================
 *  mix_ref.c -- golden model of hx_mix.v, the lean-audio serial mixer (G2).
 *
 *    mix_ref rom  <file>          write the Catmull-Rom weight table (hex)
 *    mix_ref exp  <file>          write the envelopes' pitch table (hex, rev 0.46)
 *    mix_ref scene <n> <dir>      write <dir>/sram.hex, cmds.txt, expected.txt
 *
 *  The RTL is co-simulated bit-exact against this. Everything below is the
 *  specification; hx_mix.v's header says the same thing in fewer words.
 *
 *  Per voice (16), config words written by the 65816:
 *    W0  base[18:0] byte address; bit 24 16-bit; bit 25 stereo frame (the
 *        voice reads every other sample: the left voice at base, the right
 *        at base + sample size); bit 26 loop
 *    W1  length in frames      W2  loop start frame
 *    W3  step[19:0], 4.16 fixed, under 4.0
 *    W4  gain left [8:0], gain right [24:16]; 256 = unity
 *    W6  (a looping voice, rev 0.44) loop end frame[18:0], 0 = the length;
 *        repeats[31:24]: 0 = loop until stopped, n = n more times through
 *        the loop, then on past the loop end to the length (the tail)
 *  State words the mixer keeps:
 *    W8  frac[15:0]; [31:24] the repeats left (keyon: W6's)
 *        W9 next frame to fetch, nf[19:0]
 *    W10 {p1, p0}     W11 {p3, p2}       (taps, signed 16-bit)
 *
 *  One pass per output frame (46.875 kHz). For each voice in order:
 *    keyon:  active; frac = nf = taps = 0; fetch 3 (no phase step)
 *    else if active: {c, frac} = frac + step.frac; fetch step.int + c
 *    a fetch: if loop and nf >= loop end and (repeats == 0 or left != 0),
 *      nf = loop start, and left-- if repeats != 0. Sample = 0 if nf >= len,
 *      else the byte(s) at base + (nf << (w16 + stereo)): 16-bit is
 *      {byte+1, byte}, signed; 8-bit is {byte ^ $80, $00} -- UNSIGNED, as a
 *      WAV stores it (rev 0.30; signed before). Shift it in at p3; nf++.
 *
 *  IMA ADPCM voices (rev 0.30): W0 bit 29, mono only (bits 24/25 clear),
 *  stored exactly as a WAV (format $11) holds its data chunk. W5[12:0] is
 *  the block align B in bytes; a block is a 4-byte header (predictor,
 *  signed 16-bit LE; step index; a reserved byte) and B - 4 bytes of
 *  nibbles, low nibble first: 2B - 7 samples, the header's predictor being
 *  the first. State: W13 = {index[22:16], predictor[15:0]}, W14 = {position
 *  in the block[31:19], the block's address[18:0]}; keyon sets them to
 *  {0, 0} and {0, base}. A sample at position 0 loads the header (index
 *  clamped to 88) and is the predictor; any other decodes nibble
 *  (pos - 1) of byte 4 + (pos - 1) / 2 the standard way:
 *      diff = step/8 (+ step if n&4) (+ step/2 if n&2) (+ step/4 if n&1)
 *      pred -= diff if n&8, else += diff; clamp to 16 bits
 *      index += {-1,-1,-1,-1,2,4,6,8}[n&7]; clamp to 0..88
 *  then pos++, and at 2B - 7, pos = 0 and the block address steps by B.
 *  A loop can start at any sample: a looping voice saves W13/W14 to W12/W15
 *  each time it is about to decode sample `loop start` (the first time is
 *  the one that matters), and its loop jump restores them.
 *    if (not loop, or repeats != 0 and left == 0) and nf >= len + 3: the
 *      voice has ended -- inactive, no mix.
 *    t = frac >> 8; wa = ROM[t], wb = (t == 0) ? 0 : ROM[256 - t]
 *    v = (p0*wa.w0 + p1*wa.w1 + p2*wb.w1 + p3*wb.w0) >> 14
 *    mixL += (v * gl) >> 8;  mixR += (v * gr) >> 8   (24 bits; 16 voices at
 *    full scale and gain 511 reach ~1.3 M, so no saturation is needed here)
 *  Then: master steps by 1 toward its target; out = sat16((sat18(mix) *
 *  master) >> 8). Keyon/keyoff masks written during a pass apply to the next.
 *
 *  STREAM voices (G3): W0 bit 27 stream, bit 28 lane (0/1); W0 base is the
 *  resident HEAD and W1 its length in frames; W5 = ring base[18:0], W6 =
 *  ring size in frames[18:0], ANY size (lean-audio rev 0.29; it was a power
 *  of two). Frame i comes from the head while i < head_len and the head has
 *  not been left (W8 bit 16, "past head", set the first time it is), else
 *  from ring_base + (rp << sh), where rp (W12, state) is the voice's ring
 *  position: 0 at keyon, +1 after each frame read from the ring, back to 0
 *  at the ring's size. So the ring's slot 0 holds the first frame after the
 *  head (frame 0 for a stream with no head), and the ARM writes frame i at
 *  slot (i - head_len) mod size. The ring is guarded by the lane's write
 *  index wr (20-bit, published by the ARM or the 65816): d = (wr - i) mod
 *  2^20; d == 0 or d > ring size is an UNDERRUN: shift in 0, do NOT advance
 *  i or rp (the voice holds its place), count it (8-bit, saturating, per
 *  lane). Streams never end and never loop: the ARM
 *  writes the loop into the ring. Each lane's read index rd is the stored i
 *  of the last stream voice on that lane. A ring's 8-bit samples are
 *  UNSIGNED, as the head's are (the RTL always read them so; this model
 *  said signed until 2026-10-23, untested: every stream scene was 16-bit).
 *
 *  HANDLES (rev 0.41; resident sounds only from rev 0.43, $3C60-$3C6F): 256
 *  sound records the 65816 writes once; a play is one write of the handle's
 *  number. Record words:
 *    H0  base[18:0]; bit 24 16-bit; bit 26 loop; bit 29 IMA ADPCM
 *    H1  length in frames[18:0]; block align[31:19] (ADPCM)
 *    H2  default volume[28:20]; sends[7:0] (rev 0.49: echo [3:0], reverb [7:4])
 *    H3  step[19:0]; default pan[27:20], signed
 *    H4  loop start[18:0]; repeats[31:24] (W6's: 0 = until stopped) (rev 0.44)
 *    H5  loop end[18:0], 0 = the length (rev 0.44)
 *    H6  volume envelope (rev 0.46): [31:30] mode, [29:23] attack,
 *        [22:16] decay, [15:8] sustain level, [6:0] release
 *    H7  pitch envelope (rev 0.46): [31:30] mode, [29:23] time, [15:8]
 *        start, [7:0] end (signed, 1/64 octave: -2 .. +2 octaves)
 *  A play takes the lowest voice of 3-15 that is neither active nor keyed
 *  on yet; none free: the play is dropped (counted, saturating) and the
 *  result is $FF. The volume and pan are the record's, or the overrides
 *  written since the last play (each its own, used once). The step is the
 *  record's, or with a pitch override r (2.14, $4000 = as recorded, rev
 *  0.45) step[17:0] * r >> 14, clamped to $3FFFF (under 4.0). Gains, the balance
 *  law of hx_gains: centre both sides vol; pan > 0 left = vol * (128 - pan)
 *  >> 7; pan < 0 right = vol * (128 + pan) >> 7. Then the voice's words:
 *  W0 = base | fmt | loop; W1 = length; W2 = loop start; W3 = step; W4 =
 *  gains; W5 = block align; W6 = {repeats, loop end}; W7 = the sends (the
 *  override's, or H2[7:0]; rev 0.49); and the
 *  voice is keyed on (the next pass) and its handle recorded (a key-on the
 *  65816 writes forgets it). (Revs 0.40-0.42 also played sounds from PSRAM: own-guard
 *  stream voices and a feed pass. Removed in rev 0.43.)
 *    +0  W play handle d; R the voice the last play got, $FF if dropped
 *    +1/+2  W volume override, low then bit 8 (the second write arms it)
 *    +3  W pan override (arms it)
 *    +4  W stop handle d: every voice a play of d started (and nothing has
 *        keyed on since) is keyed off, as a keyoff mask (rev 0.44)
 *    +5/+6  W pitch override, a 2.14 ratio, low then high (the second write
 *        arms it) (rev 0.45)
 *    +7  R plays dropped; W clears
 *    +8  W handle, +9 W word (0-7), +A..+C W data bytes 0-2, +D W byte 3:
 *        writes the word, then the next (word 7 -> the next handle's 0)
 *    +E  W a voice; +F R the handle it last started with
 *  (The 65816 reads the active mask back as active | keyed-on-pending, so
 *  its own voice search never takes a voice a play has just started.)
 *
 *  ENVELOPES (rev 0.46). Each voice has 32 words; the 65816 sees W0-W15.
 *  A play also writes W16 = H6, W17 = H7, W18-W20 = 0 (the state), W21 =
 *  the step it wrote to W3, W22 = 0 if H6 has a mode, else W4's gains. If
 *  H6 or H7 has a mode the voice is an envelope voice (until the 65816
 *  keys it on itself): its pass takes the step from W21 and the gains from
 *  W22 instead of W3/W4. A mode is 0 off, 1 time, 2 or 3 the whole effect.
 *  After every pass the engine updates the envelope voices of group
 *  (pass number mod 4): voices 4g..4g+3 that are active, in order. So each
 *  is updated every 4 passes (85.3 us); a time-mode tick is one update.
 *    A time code c (7 bits) is a rate: r = 127 - c, inc(c, d) = min(2^20,
 *    ((8 + r[2:0]) * d) << r[6:3]). Levels run to FULL = 2^19, so a time
 *    mode stage takes 2^19 / inc(c, 1) updates (c = 0: one, 85 us; c = 127:
 *    65,536, 5.6 s); in whole mode it is 8 / inc(c, 1) of the effect (127:
 *    all of it).
 *    The effect's progress, tau (16 bits): len, ls, le (0 = len), reps,
 *    left, nf as the pass has them; span = (le - ls) mod 2^19. No loop:
 *    total = len, done = nf. A loop until stopped: total = le, done = nf.
 *    A counted loop: total = len + reps * span, done = nf + (reps - left)
 *    * span. tau = done >= total ? $FFFF : (done << 16) / total. W20 holds
 *    the last tau; dw = (tau - W20) mod 2^16; W20 = tau.
 *    Volume (H6 mode m, W18 = {phase[21:20], level[19:0]}): d = 1 (time)
 *    or dw (whole). A release asked for (below) sets phase 3 first. Phase
 *    0 attack: level += inc(A, d), at FULL or over: FULL, phase 1. Phase 1
 *    decay to s = S << 11: if level - s <= inc(D, d), level = s, phase 2;
 *    else level -= it. Phase 2 holds. Phase 3 release, always by time: if
 *    level <= inc(R, 1), level = 0 and the voice ends (inactive); else
 *    level -= it. The level used: whole mode, unless the loop is until
 *    stopped, (level * min(FULL, inc(R, $FFFF - tau))) >> 19, a ramp from
 *    1 down to 0 at the end over the release's share; else level. e = used >> 10 (0..512); W22 = {(gr * e) >> 9,
 *    (gl * e) >> 9} of W4's gains. No mode: W22 = W4's gains (& $01FF01FF).
 *    Pitch (H7 mode, W19 = q[19:0]): q = min(FULL, q + inc(T, d)); f = q
 *    == FULL ? 256 : q >> 11; x = start * 256 + (end - start) * f (1/16384
 *    octave); oct = floor(x / 16384), i = (x >> 6) mod 256; ratio (2.14) =
 *    EXP[i] >> (1 - oct), EXP[i] = round(32768 * 2^(i/256)); W21 =
 *    min($3FFFF, (W3[17:0] * ratio) >> 14). No mode: W21 = W3[19:0].
 *    A stop by handle of an envelope voice whose H6 has a mode asks for its
 *    release (served at its next update) instead of keying it off.
 *
 *  EFFECTS (rev 0.49): an echo and a reverb, one each for the whole mix,
 *  their delay lines in the second bus.
 *  Sends: W7[3:0] echo, W7[7:4] reverb, 0-15 (a play writes W7 from H2[7:0],
 *  or the send override). In the pass, with cl = (v gl) >> 8 and cr the
 *  voice's dry contributions: E_L += (cl * 17e) >> 8, E_R += (cr * 17e) >> 8,
 *  R += ((cl * 17r) >> 9) + ((cr * 17r) >> 9) (17 x 15 = 255: send 15 is
 *  unity, less 0.4%).
 *  Parameters (P0-P9, written at $3CE0): P0 echo base[18:2] (bytes, a multiple
 *  of 4); P1 echo
 *  length in frames[15:0], 0 = no echo; P2 feedback[15:0] (s16, Q15), [16]
 *  write enable, [17] ping-pong, [18] the ring is known clear; P3 volume L
 *  [15:0], R [31:16] (s16, Q15); P4, P5 the FIR's c0-c3, c4-c7 (s8, a byte
 *  each, low first); P6 reverb base[18:15] (a multiple of 32 KB), [24] on,
 *  [25] known clear; P7 room feedback[15:0] (s16, Q15), damping[30:15] (Q15,
 *  0 to just under 1; bit 31 is ignored); P8 input gain[15:0]
 *  (Q15); P9 volume L[15:0], R[31:16] (s16, Q12). Writing P1 restarts the
 *  echo (position 0, history 0, the fill below), P6 the reverb (pointers,
 *  comb states, outputs, input history, phase 0, the fill).
 *  After the voices, each pass:
 *  ECHO, when P1 != 0. A ring of P1 stereo frames at P0, frame k at P0 + 4k
 *  ({L, R}, s16 LE). rd = frame epos (0 while the ring hasn't been written
 *  through once since P1 was written, unless known clear); the history h
 *  (8 a side) shifts in rd at h[0]; fir = sat16((sum c_k h[k]) >> 7);
 *  out = (fir * vol) >> 15; w = sat16(sat16(E) + ((fb_src * P2) >> 15)),
 *  fb_src the same side's fir, or the other's in ping-pong;
 *  frame epos = w if write-enabled; epos steps, wrapping at P1.
 *  REVERB, when P6 bit 24 is set: Freeverb, two tanks (left, right) taking
 *  turns, a pass each (so each runs at 23.4 kHz). rin = sat16(R); x = (rin +
 *  the previous pass's rin) >> 1; in = sat16((x * P8) >> 15). A tank's lines live
 *  in one 8,192-sample ring (16 KB, tank t at P6 + 16,384 t): line i of
 *  length n_i at offset o_i writes sample (P_t + o_i) mod 8192 and reads
 *  (P_t + o_i + n_i) mod 8192, and P_t steps DOWN by 1 after the tank's
 *  turn. Combs n = 593 631 678 720 755 792 827 859, allpasses 295 234 181
 *  119; the right tank's are 12 longer; o_0 = 0, o_(i+1) = o_i + n_i + 1.
 *  Comb i: y = rd; f_i = y + (((f_i - y) * damp) >> 15); write sat16(in +
 *  ((f_i * room) >> 15)); acc += y. Then a = sat16(acc >> 2), and each
 *  allpass: b = rd; o = b - a; write sat16(a + (b >> 1)); a = sat16(o). The
 *  tank's output is a, held until its next turn. Reads are 0 until 16,384
 *  passes after P6 (each slot written once), unless known clear.
 *  The mix: mixL += eo_L + ((wet_L * vol_L) >> 12), the same right; then the
 *  master volume and sat16 as before.
 *
 *  STEERING (rev 0.50), on the effects page: a playing sound's volume, pan
 *  and pitch, changed while it plays, by the play machine.
 *    +8  W the handle the voice must be playing
 *    +9  W pan (s8)
 *    +A/+B  W volume, low then bit 8
 *    +C/+D  W ratio (2.14), low then high
 *    +F  W voice v: steer it; R $00 the last steer was made, $FF ignored
 *  The values stay: a steer uses all of them. If v's handle is a play's
 *  (vhand_ok) and is +8's, W4 = the gains of (volume, pan), the balance
 *  law above, and W3 = (H3[17:0] * ratio) >> 14 clamped to $3FFFF (the
 *  pitch override's rule, on the record's own step), H3 the handle's
 *  record; nothing else changes (an envelope voice's engine works from
 *  W3/W4). Otherwise nothing is written and the result is $FF. A steer
 *  written while a play is under way waits for it.
 *
 *  Public domain (CC0). No warranty.
 * ============================================================ */
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <math.h>

#define NV 16
#define SRAM_SIZE 0x80000
#define HT_BASE   0x7E000           /* the sound records (rev 0.59) */
#define SCENE_SPAN 0x20000      /* the part of SRAM2 a scene uses and dumps */

static int16_t rom_w0[256], rom_w1[256];

static int16_t q14(double w) {
    double r = w * 16384.0;
    return (int16_t)(r < 0 ? -floor(-r + 0.5) : floor(r + 0.5));
}

static uint16_t exp_t[256];             /* the pitch table: 32768 * 2^(i/256) (rev 0.46) */
static void make_exp(void) {
    for (int i = 0; i < 256; i++) exp_t[i] = (uint16_t)floor(32768.0 * pow(2.0, i / 256.0) + 0.5);
}

static void make_rom(void) {
    for (int i = 0; i < 256; i++) {
        double t = i / 256.0, t2 = t * t, t3 = t2 * t;
        rom_w0[i] = q14((-t3 + 2 * t2 - t) / 2);
        rom_w1[i] = q14((3 * t3 - 5 * t2 + 2) / 2);
    }
}

/* ---- the model ---------------------------------------------------------- */
static uint8_t sram[SRAM_SIZE];
static uint32_t cfg[NV][32];
static uint16_t active, pend_on, pend_off;
static uint32_t lane_wr[2], lane_rd[2], lane_wlat[2];
static int lane_under[2];
static uint32_t htab[256][8];
static uint8_t vhand[16], tg_last = 0xFF;
static uint16_t vhand_ok;               /* voices whose vhand is a play's (rev 0.44) */
static int dropped, tg_volo_on, tg_pano_on, tg_pito_on, tg_h, tg_w;
static uint32_t tg_volo, tg_pito, tg_lat[3];
static int8_t tg_pano;
static int32_t master = 0, master_tgt = 256;
static uint16_t envv, venv, relq;      /* envelope voices; with a volume envelope; releases asked (rev 0.46) */
static uint32_t npass;                 /* passes made: the engine's group */
/* the effects (rev 0.49) */
static uint32_t fxp[16];
static int fx_n;
static uint32_t fx_lat[3];
static uint32_t tg_sendo; static int tg_sendo_on;
static uint32_t st_vol, st_rat; static int st_h, st_pan, st_last = 0;   /* steering (rev 0.50) */
static uint32_t epos, efill;
static int32_t ehl[8], ehr[8];
static uint32_t rptr[2], rfill;
static int32_t rcf[2][8], rwet[2], rprev;
static int rphase;
static const uint32_t RCOMB[8] = { 593, 631, 678, 720, 755, 792, 827, 859 };
static const uint32_t RAP[4] = { 295, 234, 181, 119 };

#define EFULL 0x80000u

static int64_t sat(int64_t v, int bits) {
    int64_t hi = (1LL << (bits - 1)) - 1, lo = -(1LL << (bits - 1));
    return v > hi ? hi : v < lo ? lo : v;
}

static int16_t fetch(uint32_t *c, uint32_t nf) {
    uint32_t base = c[0] & 0x7FFFF, len = c[1] & 0x7FFFF;
    int w16 = (c[0] >> 24) & 1, st2 = (c[0] >> 25) & 1;
    if (nf >= len) return 0;
    uint32_t a = (base + (nf << (w16 + st2))) & 0x7FFFF;
    if (w16) return (int16_t)(sram[a] | (sram[(a + 1) & 0x7FFFF] << 8));
    return (int16_t)((sram[a] ^ 0x80) << 8);
}

/* ---- IMA ADPCM --------------------------------------------------------- */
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

/* one sample of an ADPCM voice; state in c[13] / c[14] */
static int16_t fetch_adpcm(uint32_t *c) {
    uint32_t B = c[5] & 0x1FFF, spb = 2 * B - 7;
    int32_t pred = (int16_t)c[13];
    int idx = (c[13] >> 16) & 0x7F;
    uint32_t pos = c[14] >> 19, blk = c[14] & 0x7FFFF;
    if (pos == 0) {
        pred = (int16_t)(sram[blk] | (sram[(blk + 1) & 0x7FFFF] << 8));
        idx = sram[(blk + 2) & 0x7FFFF];
        if (idx > 88) idx = 88;
    } else {
        uint32_t j = pos - 1;
        uint8_t b = sram[(blk + 4 + (j >> 1)) & 0x7FFFF];
        ima_nib(&pred, &idx, (j & 1) ? (b >> 4) : (b & 15));
    }
    pos++;
    if (pos == spb) { pos = 0; blk = (blk + B) & 0x7FFFF; }
    c[13] = (uint16_t)pred | ((uint32_t)idx << 16);
    c[14] = blk | (pos << 19);
    return (int16_t)pred;
}

/* a stream fetch: the head, else the guarded ring. Returns 0 on underrun. */
static int fetch_stream(uint32_t *c, uint32_t *nf, int *ph, uint32_t *rp, int16_t *smp) {
    uint32_t head_len = c[1] & 0x7FFFF;
    int w16 = (c[0] >> 24) & 1, st2 = (c[0] >> 25) & 1, lane = (c[0] >> 28) & 1;
    if (!*ph && *nf < head_len) { *smp = fetch(c, *nf); return 1; }
    *ph = 1;
    uint32_t ring = c[6] & 0x7FFFF;
    uint32_t d = (lane_wr[lane] - *nf) & 0xFFFFF;
    if (d == 0 || d > ring) {
        if (lane_under[lane] < 255) lane_under[lane]++;
        *smp = 0;
        return 0;
    }
    uint32_t a = ((c[5] & 0x7FFFF) + (*rp << (w16 + st2))) & 0x7FFFF;
    *smp = w16 ? (int16_t)(sram[a] | (sram[(a + 1) & 0x7FFFF] << 8)) : (int16_t)((sram[a] ^ 0x80) << 8);
    *rp = (*rp + 1 == ring) ? 0 : ((*rp + 1) & 0x7FFFF);
    return 1;
}

/* ---- the effects (rev 0.49) ------------------------------------------------ */
static int32_t rd16(uint32_t a) {
    a &= 0x7FFFF;
    return (int16_t)(sram[a] | (sram[(a + 1) & 0x7FFFF] << 8));
}
static void wr16(uint32_t a, int32_t v) {
    a &= 0x7FFFF;
    sram[a] = (uint8_t)v;
    sram[(a + 1) & 0x7FFFF] = (uint8_t)(v >> 8);
}

static void fx_param(int n, uint32_t v) {
    fxp[n & 15] = v;
    if (n == 1) { epos = 0; efill = 0; memset(ehl, 0, sizeof ehl); memset(ehr, 0, sizeof ehr); }
    if (n == 6) {
        rptr[0] = rptr[1] = 0; rfill = 0; rphase = 0; rprev = 0;
        memset(rcf, 0, sizeof rcf); rwet[0] = rwet[1] = 0;
    }
}

static void fx_echo(int64_t el, int64_t er, int32_t *ol, int32_t *orr) {
    uint32_t len = fxp[1] & 0xFFFF;
    *ol = *orr = 0;
    if (!len) return;
    uint32_t a = (fxp[0] & 0x7FFFC) + 4 * epos;
    int known = (fxp[2] >> 18) & 1, live = known || efill >= len;
    int32_t rl = live ? rd16(a) : 0, rr = live ? rd16(a + 2) : 0;
    for (int k = 7; k > 0; k--) { ehl[k] = ehl[k - 1]; ehr[k] = ehr[k - 1]; }
    ehl[0] = rl; ehr[0] = rr;
    int64_t sl = 0, sr = 0;
    for (int k = 0; k < 8; k++) {
        int32_t c = (int8_t)(fxp[4 + (k >> 2)] >> (8 * (k & 3)));
        sl += (int64_t)c * ehl[k];
        sr += (int64_t)c * ehr[k];
    }
    int32_t fl = (int32_t)sat(sl >> 7, 16), fr = (int32_t)sat(sr >> 7, 16);
    *ol = (fl * (int16_t)fxp[3]) >> 15;
    *orr = (fr * (int16_t)(fxp[3] >> 16)) >> 15;
    int32_t fb = (int16_t)fxp[2];
    int pp = (fxp[2] >> 17) & 1;
    int32_t wl = (int32_t)sat(sat(el, 16) + (((pp ? fr : fl) * fb) >> 15), 16);
    int32_t wr = (int32_t)sat(sat(er, 16) + (((pp ? fl : fr) * fb) >> 15), 16);
    if ((fxp[2] >> 16) & 1) { wr16(a, wl); wr16(a + 2, wr); }
    epos = (epos + 1 == len) ? 0 : epos + 1;
    if (efill < len) efill++;
}

static void fx_reverb(int64_t rsend) {
    int32_t rin = (int32_t)sat(rsend, 16);
    int32_t x = (rin + rprev) >> 1;
    rprev = rin;
    if (!((fxp[6] >> 24) & 1)) return;
    int t = rphase;
    rphase ^= 1;
    uint32_t base = (fxp[6] & 0x78000) + 16384u * (uint32_t)t, P = rptr[t], o = 0;
    int live = ((fxp[6] >> 25) & 1) || rfill >= 16384;
    int32_t in = (int32_t)sat((x * (int16_t)fxp[8]) >> 15, 16);
    int32_t room = (int16_t)fxp[7], damp = (int32_t)((fxp[7] >> 16) & 0x7FFF);
    int64_t acc = 0;
    for (int i = 0; i < 8; i++) {
        uint32_t n = RCOMB[i] + 12u * (uint32_t)t;
        int32_t y = live ? rd16(base + 2 * ((P + o + n) & 8191)) : 0;
        int32_t f = rcf[t][i];
        f = y + (((f - y) * damp) >> 15);
        rcf[t][i] = f;
        wr16(base + 2 * ((P + o) & 8191), (int32_t)sat(in + ((f * room) >> 15), 16));
        acc += y;
        o += n + 1;
    }
    int32_t aa = (int32_t)sat(acc >> 2, 16);
    for (int j = 0; j < 4; j++) {
        uint32_t n = RAP[j] + 12u * (uint32_t)t;
        int32_t b = live ? rd16(base + 2 * ((P + o + n) & 8191)) : 0;
        int32_t oo = b - aa;
        wr16(base + 2 * ((P + o) & 8191), (int32_t)sat(aa + (b >> 1), 16));
        aa = (int32_t)sat(oo, 16);
        o += n + 1;
    }
    rwet[t] = aa;
    rptr[t] = (P - 1) & 8191;
    if (rfill < 16384) rfill++;
}

/* ---- the envelope engine (rev 0.46) --------------------------------------- */
static uint32_t env_inc(uint32_t code, uint32_t d) {
    uint32_t r = 127 - (code & 127);
    uint64_t x = (uint64_t)((8 + (r & 7)) * d) << (r >> 3);
    return x >= 0x100000 ? 0x100000 : (uint32_t)x;
}

static void env_update(int v) {
    uint32_t *c = cfg[v], bit = 1u << v;
    uint32_t h6 = c[16], h7 = c[17];
    uint32_t vm = h6 >> 30, pm = h7 >> 30;
    uint32_t len = c[1] & 0x7FFFF, ls = c[2] & 0x7FFFF, le = c[6] & 0x7FFFF;
    uint32_t reps = c[6] >> 24, left = c[8] >> 24, nf = c[9] & 0xFFFFF;
    int loop = (c[0] >> 26) & 1, forever = loop && reps == 0;
    if (le == 0) le = len;
    uint32_t span = (le - ls) & 0x7FFFF, total, done;
    if (!loop) { total = len; done = nf; }
    else if (forever) { total = le; done = nf; }
    else { total = len + reps * span; done = nf + (reps - left) * span; }
    uint32_t tau = done >= total ? 0xFFFF : (uint32_t)(((uint64_t)done << 16) / total);
    uint32_t dw = (tau - (c[20] & 0xFFFF)) & 0xFFFF;
    c[20] = tau;
    int rel = (relq >> v) & 1;
    relq &= (uint16_t)~bit;

    uint32_t e = 512;
    if (vm) {
        uint32_t d = (vm & 2) ? dw : 1;
        uint32_t level = c[18] & 0xFFFFF, phase = (c[18] >> 20) & 3;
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
            if (level <= dd) { level = 0; active &= (uint16_t)~bit; }
            else level -= dd;
        }
        c[18] = level | (phase << 20);
        uint32_t used = level;
        if ((vm & 2) && !forever) {        /* the release, as a ramp on the level to the end */
            uint32_t ramp = env_inc(R, 0xFFFF - tau);
            if (ramp > EFULL) ramp = EFULL;
            used = (uint32_t)(((uint64_t)level * ramp) >> 19);
        }
        e = used >> 10;
    }
    uint32_t gl = c[4] & 0x1FF, gr = (c[4] >> 16) & 0x1FF;
    c[22] = vm ? (((gl * e) >> 9) | (((gr * e) >> 9) << 16)) : (c[4] & 0x01FF01FF);

    if (pm) {
        uint32_t d = (pm & 2) ? dw : 1;
        uint32_t q = (c[19] & 0xFFFFF) + env_inc((h7 >> 23) & 127, d);
        if (q > EFULL) q = EFULL;
        c[19] = q;
        int32_t f = (q == EFULL) ? 256 : (int32_t)(q >> 11);
        int32_t s0 = (int8_t)(h7 >> 8), s1 = (int8_t)h7;
        int32_t x = s0 * 256 + (s1 - s0) * f;
        int oct = ((x + 65536) >> 14) - 4;
        uint32_t ratio = (uint32_t)exp_t[((x + 65536) >> 6) & 255] >> (1 - oct);
        uint64_t st = ((uint64_t)(c[3] & 0x3FFFF) * ratio) >> 14;
        c[21] = st > 0x3FFFF ? 0x3FFFF : (uint32_t)st;
    } else c[21] = c[3] & 0xFFFFF;
}

static void pass(int16_t *outl, int16_t *outr) {
    int64_t mixl = 0, mixr = 0, sel = 0, ser = 0, srv = 0;
    uint16_t on = pend_on, off = pend_off;
    pend_on = pend_off = 0;
    active &= ~off;
    for (int v = 0; v < NV; v++) {
        uint32_t *c = cfg[v];
        int n, keyon = (on >> v) & 1;
        if (!keyon && !((active >> v) & 1)) continue;
        int ev = (envv >> v) & 1;     /* an envelope voice: the engine's step and gains */
        uint32_t len = c[1] & 0x7FFFF, ls = c[2] & 0x7FFFF, step = (ev ? c[21] : c[3]) & 0xFFFFF;
        int loop = (c[0] >> 26) & 1, stream = (c[0] >> 27) & 1, adpcm = (c[0] >> 29) & 1;
        uint32_t frac = c[8] & 0xFFFF, nf = c[9] & 0xFFFFF;
        uint32_t le = c[6] & 0x7FFFF, reps = (c[6] >> 24) & 0xFF, left = (c[8] >> 24) & 0xFF;
        if (le == 0) le = len;
        int ph = (c[8] >> 16) & 1;
        uint32_t rp = c[12] & 0x7FFFF;
        int16_t p[4] = { (int16_t)c[10], (int16_t)(c[10] >> 16), (int16_t)c[11], (int16_t)(c[11] >> 16) };
        if (keyon) {
            active |= 1u << v;
            frac = 0; nf = 0; ph = 0; rp = 0; memset(p, 0, sizeof p);
            left = reps;
            c[13] = 0; c[14] = c[0] & 0x7FFFF;
            n = 3;
        } else {
            frac += step & 0xFFFF;
            n = (int)(step >> 16) + (int)(frac >> 16);
            frac &= 0xFFFF;
        }
        for (int k = 0; k < n; k++) {
            int16_t smp;
            p[0] = p[1]; p[1] = p[2]; p[2] = p[3];
            if (stream) {
                if (fetch_stream(c, &nf, &ph, &rp, &smp)) nf = (nf + 1) & 0xFFFFF;
                p[3] = smp;
                continue;
            }
            if (loop && nf >= le && (reps == 0 || left != 0)) {
                nf = ls;
                if (reps) left--;
                if (adpcm) { c[13] = c[12]; c[14] = c[15]; }   /* the loop start's decoder state */
            }
            if (adpcm) {
                if (loop && nf == ls) { c[12] = c[13]; c[15] = c[14]; }
                p[3] = (nf >= len) ? 0 : fetch_adpcm(c);
            } else
                p[3] = fetch(c, nf);
            nf = (nf + 1) & 0xFFFFF;
        }
        if (!stream && (!loop || (reps && !left)) && nf >= len + 3) { active &= ~(1u << v); continue; }
        int t = frac >> 8;
        int64_t w0a = rom_w0[t], w1a = rom_w1[t];
        int64_t w0b = t ? rom_w0[256 - t] : 0, w1b = t ? rom_w1[256 - t] : 0;
        int64_t acc = p[0] * w0a + p[1] * w1a + p[2] * w1b + p[3] * w0b;
        int64_t vv = acc >> 14;
        uint32_t gw = ev ? c[22] : c[4];
        int64_t gl = gw & 0x1FF, gr = (gw >> 16) & 0x1FF;
        int64_t cl = (vv * gl) >> 8, cr = (vv * gr) >> 8;
        mixl += cl;
        mixr += cr;
        int64_t es = 17 * (c[7] & 15), rs = 17 * ((c[7] >> 4) & 15);   /* the sends (rev 0.49) */
        sel += (cl * es) >> 8;
        ser += (cr * es) >> 8;
        srv += ((cl * rs) >> 9) + ((cr * rs) >> 9);
        c[8] = frac | ((uint32_t)ph << 16) | (left << 24);
        c[9] = nf;
        if (stream) c[12] = rp;
        if (stream) lane_rd[(c[0] >> 28) & 1] = nf;
        c[10] = (uint16_t)p[0] | ((uint32_t)(uint16_t)p[1] << 16);
        c[11] = (uint16_t)p[2] | ((uint32_t)(uint16_t)p[3] << 16);
    }
    for (int j = 0; j < 4; j++) {     /* the engine: this pass's group */
        int ev = (int)(npass & 3) * 4 + j;
        if (((active & envv) >> ev) & 1) env_update(ev);
    }
    npass++;
    {                                 /* the effects (rev 0.49) */
        int32_t eol, eor;
        fx_echo(sel, ser, &eol, &eor);
        fx_reverb(srv);
        mixl += eol + ((rwet[0] * (int16_t)fxp[9]) >> 12);
        mixr += eor + ((rwet[1] * (int16_t)(fxp[9] >> 16)) >> 12);
    }
    if (master < master_tgt) master++;
    else if (master > master_tgt) master--;
    *outl = (int16_t)sat((sat(mixl, 18) * master) >> 8, 16);
    *outr = (int16_t)sat((sat(mixr, 18) * master) >> 8, 16);
}

/* ---- the handle trigger ------------------------------------------------- */
static void trigger(int h) {
    uint32_t *H = htab[h & 0xFF];
    int v;
    uint16_t busy = active | pend_on;
    for (v = 3; v < NV; v++) if (!((busy >> v) & 1)) break;
    int vo = tg_volo_on, po = tg_pano_on, pio = tg_pito_on, so = tg_sendo_on;
    tg_volo_on = tg_pano_on = tg_pito_on = tg_sendo_on = 0;
    if (v == NV) { if (dropped < 255) dropped++; tg_last = 0xFF; return; }
    uint32_t vol = vo ? (tg_volo & 0x1FF) : ((H[2] >> 20) & 0x1FF);
    int pan = po ? tg_pano : (int8_t)((H[3] >> 20) & 0xFF);
    uint32_t gl = vol, gr = vol;
    if (pan > 0) gl = (vol * (uint32_t)(128 - pan)) >> 7;
    if (pan < 0) gr = (vol * (uint32_t)(128 + pan)) >> 7;
    uint32_t *c = cfg[v];
    c[0] = (H[0] & 0x7FFFF) | (H[0] & ((1u << 24) | (1u << 26) | (1u << 29)));
    c[1] = H[1] & 0x7FFFF;
    c[2] = H[4] & 0x7FFFF;
    if (pio) {                        /* the pitch override: a ratio on the record's step */
        uint64_t s = ((uint64_t)(H[3] & 0x3FFFF) * tg_pito) >> 14;
        c[3] = s > 0x3FFFF ? 0x3FFFF : (uint32_t)s;
    } else c[3] = H[3] & 0xFFFFF;
    c[4] = (gl & 0x1FF) | ((gr & 0x1FF) << 16);
    c[5] = H[1] >> 19;
    c[6] = (H[5] & 0x7FFFF) | (H[4] & 0xFF000000u);
    c[7] = so ? (tg_sendo & 0xFF) : (H[2] & 0xFF);   /* the sends (rev 0.49) */
    c[16] = H[6]; c[17] = H[7];        /* the envelopes (rev 0.46) */
    c[18] = c[19] = c[20] = 0;
    c[21] = c[3];
    c[22] = (H[6] >> 30) ? 0 : c[4];
    {
        uint16_t b = (uint16_t)(1u << v);
        relq &= (uint16_t)~b;
        if ((H[6] >> 30) || (H[7] >> 30)) envv |= b; else envv &= (uint16_t)~b;
        if (H[6] >> 30) venv |= b; else venv &= (uint16_t)~b;
    }
    pend_on |= (uint16_t)(1u << v);
    vhand[v] = (uint8_t)h;
    vhand_ok |= (uint16_t)(1u << v);
    tg_last = (uint8_t)v;
}

/* ---- steering (rev 0.50) -------------------------------------------------- */
static void steer(int v) {
    v &= 15;
    if (!((vhand_ok >> v) & 1) || vhand[v] != (uint8_t)st_h) { st_last = 0xFF; return; }
    uint32_t *H = htab[st_h & 0xFF];
    uint32_t vol = st_vol & 0x1FF, gl = vol, gr = vol;
    if (st_pan > 0) gl = (vol * (uint32_t)(128 - st_pan)) >> 7;
    if (st_pan < 0) gr = (vol * (uint32_t)(128 + st_pan)) >> 7;
    uint64_t sp = ((uint64_t)(H[3] & 0x3FFFF) * (st_rat & 0xFFFF)) >> 14;
    cfg[v][3] = sp > 0x3FFFF ? 0x3FFFF : (uint32_t)sp;
    cfg[v][4] = (gl & 0x1FF) | ((gr & 0x1FF) << 16);
    st_last = 0;
}

/* MIX_REF_LIB: the model above, without the scenes and main below. The PC
 * emulator (emu/mixer.c) includes this file so its mixer IS the spec. */
#ifndef MIX_REF_LIB
/* ---- scenes: register writes at frame boundaries --------------------------
 * Every write here goes through the same register file the 65816 uses, and
 * cmds.txt replays them into the RTL at the same frame. */
static FILE *cmds;
static int cur_frame;

static void reg(int a, int d) {
    fprintf(cmds, "%d W %02X %02X\n", cur_frame, a, d & 0xFF);
    switch (a) {                      /* the model's side of the same write */
    case 0x10: case 0x18: lane_wlat[(a >> 3) & 1] = (lane_wlat[(a >> 3) & 1] & 0xFF00) | (d & 0xFF); break;
    case 0x11: case 0x19: lane_wlat[(a >> 3) & 1] = (lane_wlat[(a >> 3) & 1] & 0x00FF) | ((d & 0xFF) << 8); break;
    case 0x12: case 0x1A: lane_wr[(a >> 3) & 1] = (lane_wlat[(a >> 3) & 1] & 0xFFFF) | ((uint32_t)(d & 0xF) << 16); break;
    case 0xA: master_tgt = (master_tgt & 0x100) | (d & 0xFF); break;
    case 0xB: master_tgt = (master_tgt & 0xFF) | ((d & 1) << 8); break;
    default: break;
    }
}
static int lat_on, lat_off;
/* a write to the handle page, $3C60 + a */
static void treg_w(int a, int d, int nowait) {
    fprintf(cmds, "%d %c %04X %02X\n", cur_frame, nowait ? 'B' : 'A', 0x3C60 + a, d & 0xFF);
    d &= 0xFF;
    switch (a) {
    case 0x0: trigger(d); break;
    case 0x1: tg_volo = (tg_volo & 0x100) | (uint32_t)d; break;
    case 0x2: tg_volo = (tg_volo & 0xFF) | ((uint32_t)(d & 1) << 8); tg_volo_on = 1; break;
    case 0x3: tg_pano = (int8_t)d; tg_pano_on = 1; break;
    case 0x5: tg_pito = (tg_pito & 0xFF00) | (uint32_t)d; break;
    case 0x6: tg_pito = (tg_pito & 0x00FF) | ((uint32_t)d << 8); tg_pito_on = 1; break;
    case 0x4:                         /* stop by handle */
        for (int v = 0; v < NV; v++)
            if (((vhand_ok >> v) & 1) && vhand[v] == d) {
                if ((venv >> v) & 1) relq |= (uint16_t)(1u << v);   /* its release (rev 0.46) */
                else pend_off |= (uint16_t)(1u << v);
            }
        break;
    case 0x7: dropped = 0; break;
    case 0x8: tg_h = d; break;
    case 0x9: tg_w = d & 7; break;
    /* rev 0.59: the records live on the second bus at $7E000, {handle, word,
       byte}; each byte the 65816 writes lands there, so the SRAM sees it */
    case 0xA: case 0xB: case 0xC:
        tg_lat[a - 0xA] = (uint32_t)d;
        sram[HT_BASE + tg_h * 32 + tg_w * 4 + (a - 0xA)] = (uint8_t)d;
        break;
    case 0xD:
        sram[HT_BASE + tg_h * 32 + tg_w * 4 + 3] = (uint8_t)d;
        htab[tg_h][tg_w] = tg_lat[0] | (tg_lat[1] << 8) | (tg_lat[2] << 16) | ((uint32_t)d << 24);
        if (++tg_w == 8) { tg_w = 0; tg_h = (tg_h + 1) & 0xFF; }
        break;
    default: break;
    }
}
static void treg(int a, int d) { treg_w(a, d, 0); }
/* a write to the effects page, $3CE0 + a (rev 0.49); steering at +8 (rev 0.50).
 * nowait: the bench writes it without waiting for the play machine, as
 * the 65816 may (a steer then waits inside for a play under way) */
static void freg_w(int a, int d, int nowait) {
    fprintf(cmds, "%d %c %04X %02X\n", cur_frame, nowait ? 'B' : 'A', 0x3CE0 + a, d & 0xFF);
    d &= 0xFF;
    switch (a) {
    case 0x0: fx_n = d & 15; break;
    case 0x1: case 0x2: case 0x3: fx_lat[a - 1] = (uint32_t)d; break;
    case 0x4:
        fx_param(fx_n, fx_lat[0] | (fx_lat[1] << 8) | (fx_lat[2] << 16) | ((uint32_t)d << 24));
        fx_n = (fx_n + 1) & 15;
        break;
    case 0x5: tg_sendo = (uint32_t)d; tg_sendo_on = 1; break;
    case 0x8: st_h = d; break;
    case 0x9: st_pan = (int8_t)d; break;
    case 0xA: st_vol = (st_vol & 0x100) | (uint32_t)d; break;
    case 0xB: st_vol = (st_vol & 0xFF) | ((uint32_t)(d & 1) << 8); break;
    case 0xC: st_rat = (st_rat & 0xFF00) | (uint32_t)d; break;
    case 0xD: st_rat = (st_rat & 0x00FF) | ((uint32_t)d << 8); break;
    case 0xF: steer(d); break;
    default: break;
    }
}
static void freg(int a, int d) { freg_w(a, d, 0); }
/* a steer's values: handle, volume, pan, ratio */
static void steer_vals(int h, uint32_t vol, int pan, uint32_t rat) {
    freg(0x8, h); freg(0x9, (uint8_t)pan);
    freg(0xA, vol & 0xFF); freg(0xB, (vol >> 8) & 1);
    freg(0xC, rat & 0xFF); freg(0xD, (rat >> 8) & 0xFF);
}
/* a whole steer: the values, then the voice */
static void steer_w(int v, int h, uint32_t vol, int pan, uint32_t rat, int nowait) {
    steer_vals(h, vol, pan, rat);
    freg_w(0xF, v, nowait);
}
static void fxset(int n, uint32_t v) {
    freg(0x0, n);
    freg(0x1, v & 0xFF); freg(0x2, (v >> 8) & 0xFF); freg(0x3, (v >> 16) & 0xFF); freg(0x4, (v >> 24) & 0xFF);
}

static void hwrite_e(int h, uint32_t w0, uint32_t w1, uint32_t w2, uint32_t w3, uint32_t w4, uint32_t w5,
                     uint32_t w6, uint32_t w7) {
    uint32_t w[8] = { w0, w1, w2, w3, w4, w5, w6, w7 };
    treg(0x8, h); treg(0x9, 0);
    for (int k = 0; k < 8; k++) {
        treg(0xA, w[k] & 0xFF); treg(0xB, (w[k] >> 8) & 0xFF); treg(0xC, (w[k] >> 16) & 0xFF);
        treg(0xD, (w[k] >> 24) & 0xFF);
    }
}
static void hwrite_l(int h, uint32_t w0, uint32_t w1, uint32_t w2, uint32_t w3, uint32_t w4, uint32_t w5) {
    hwrite_e(h, w0, w1, w2, w3, w4, w5, 0, 0);
}
static void hwrite(int h, uint32_t w0, uint32_t w1, uint32_t w2, uint32_t w3) {
    hwrite_l(h, w0, w1, w2, w3, 0, 0);
}
static void keyon(uint16_t m) {
    reg(0x5, m & 0xFF); lat_on = m & 0xFF;
    fprintf(cmds, "%d W %02X %02X\n", cur_frame, 0x6, (m >> 8) & 0xFF);
    pend_on |= m;
    vhand_ok &= (uint16_t)~m;          /* the 65816's own: no handle's any more */
    envv &= (uint16_t)~m; venv &= (uint16_t)~m; relq &= (uint16_t)~m;   /* nor an envelope */
}
static void keyoff(uint16_t m) {
    reg(0x7, m & 0xFF); lat_off = m & 0xFF;
    fprintf(cmds, "%d W %02X %02X\n", cur_frame, 0x8, (m >> 8) & 0xFF);
    pend_off |= m;
}
static void cfgw(int v, int w, uint32_t val) {
    fprintf(cmds, "%d W %02X %02X\n", cur_frame, 0x0, (v << 4) | w);
    fprintf(cmds, "%d W %02X %02X\n", cur_frame, 0x1, val & 0xFF);
    fprintf(cmds, "%d W %02X %02X\n", cur_frame, 0x2, (val >> 8) & 0xFF);
    fprintf(cmds, "%d W %02X %02X\n", cur_frame, 0x3, (val >> 16) & 0xFF);
    fprintf(cmds, "%d W %02X %02X\n", cur_frame, 0x4, (val >> 24) & 0xFF);
    cfg[v][w] = val;
}
static void voice(int v, uint32_t base, int w16, int st2, int loop, uint32_t len,
                  uint32_t ls, uint32_t step, int gl, int gr) {
    cfgw(v, 0, base | (w16 << 24) | (st2 << 25) | (loop << 26));
    cfgw(v, 1, len);
    cfgw(v, 2, ls);
    cfgw(v, 3, step);
    cfgw(v, 4, (uint32_t)gl | ((uint32_t)gr << 16));
}

static uint32_t rng = 12345;
static uint32_t rnd(void) { rng = rng * 1103515245u + 12345u; return rng >> 8; }

static double test_wave(int kind, int i) {
    if (kind == 0) return sin(i * 0.087) * 30000 * exp(-i / 2500.0) + sin(i * 0.31) * 2000;
    if (kind == 2) return sin(i * 0.4) * 3;          /* near silence: the index sits at 0 */
    if (i < 1200) return sin(i * 0.05) * 9000;
    return ((i / 40) & 1) ? 32000 : -32000;          /* a square: big steps, then none */
}

static void ima_encode(uint32_t at, uint32_t B, int n, int kind) {
    int spb = 2 * B - 7, idx = 0;
    int32_t pred = 0;
    for (int s0 = 0; s0 < n; s0 += spb) {
        uint32_t blk = at + (uint32_t)(s0 / spb) * B;
        pred = (int32_t)round(test_wave(kind, s0));
        sram[blk] = (uint8_t)pred; sram[blk + 1] = (uint8_t)(pred >> 8);
        sram[blk + 2] = (uint8_t)idx; sram[blk + 3] = 0;
        for (int j = 0; j < spb - 1; j++) {
            int32_t want = (int32_t)round(test_wave(kind, s0 + 1 + j)), d = want - pred;
            int32_t step = ima_step[idx];
            int nib = 0;
            if (d < 0) { nib = 8; d = -d; }
            if (d >= step) { nib |= 4; d -= step; }
            if (d >= step / 2) { nib |= 2; d -= step / 2; }
            if (d >= step / 4) { nib |= 1; }
            ima_nib(&pred, &idx, nib);
            uint8_t *b = &sram[blk + 4 + (j >> 1)];
            *b = (j & 1) ? (uint8_t)((*b & 0x0F) | (nib << 4)) : (uint8_t)((*b & 0xF0) | nib);
        }
    }
}

static void fill_audio(void) {
    /* $00000: 16-bit sine-ish ramp table; $08000: 8-bit noise-ish;
     * $10000: 16-bit stereo interleaved; the rest pseudo-random */
    for (int i = 0; i < SCENE_SPAN; i++) sram[i] = (uint8_t)rnd();
    for (int i = 0; i < 4096; i++) {
        int16_t s = (int16_t)(sin(i * 2 * M_PI / 97.0) * 30000);
        sram[2 * i] = (uint8_t)s; sram[2 * i + 1] = (uint8_t)(s >> 8);
    }
    for (int i = 0; i < 2048; i++) {
        int16_t l = (int16_t)(sin(i * 2 * M_PI / 50.0) * 20000);
        int16_t r = (int16_t)(((i * 523) % 65536) - 32768) / 2;
        sram[0x10000 + 4 * i] = (uint8_t)l; sram[0x10000 + 4 * i + 1] = (uint8_t)(l >> 8);
        sram[0x10000 + 4 * i + 2] = (uint8_t)r; sram[0x10000 + 4 * i + 3] = (uint8_t)(r >> 8);
    }
    /* scene 3: lane 0's file at $16000, 800 stereo frames: a 220 Hz sine left,
     * a sawtooth right. Its first 300 frames are also the resident head at
     * $15000. Lane 1's file is the sine table at $00000. Rings: lane 0 at
     * $14000 (500 frames), lane 1 at $1C000 (300 frames) -- not powers of
     * two, so the wrap at the ring's size is exercised. */
    for (int i = 0; i < 800; i++) {
        int16_t l = (int16_t)(sin(i * 2 * M_PI / 213.0) * 22000);
        int16_t r = (int16_t)((i % 61) * 900 - 27000);
        sram[0x16000 + 4 * i] = (uint8_t)l; sram[0x16000 + 4 * i + 1] = (uint8_t)(l >> 8);
        sram[0x16000 + 4 * i + 2] = (uint8_t)r; sram[0x16000 + 4 * i + 3] = (uint8_t)(r >> 8);
    }
    memcpy(&sram[0x15000], &sram[0x16000], 300 * 4);
    memset(&sram[0x14000], 0xA5, 512 * 4);           /* stale ring: must never be heard */
    memset(&sram[0x1C000], 0x5A, 1024 * 2);
    /* scene 4: IMA ADPCM, encoded here the standard way. A: block align 256
     * (505 samples), 3000 samples of a decaying 600-ish Hz tone at $1D000.
     * B: block align 512 (1017 samples), 2100 samples that end in a square
     * wave, to drive the step index to both of its clamps, at $1E000; its
     * second block's header carries index 100, which must clamp to 88. */
    ima_encode(0x1D000, 256, 3000, 0);
    ima_encode(0x1E000, 512, 2100, 1);
    sram[0x1E000 + 512 + 2] = 100;
    sram[0x1E000 + 512 + 4] = 0x00;    /* its first four nibbles lower the index (87, 86, ... */
    sram[0x1E000 + 512 + 5] = 0x00;    /* ... not 88, 87, ...) with small steps up, off the rails */
    ima_encode(0x1F000, 256, 1000, 2);  /* C: near silence, to hold the index at its 0 clamp */
    for (int i = 0; i < 300; i++) sram[0x1F800 + i] = (uint8_t)(128 + 100 * sin(i * 0.21));   /* 8-bit unsigned */
    /* the extremes, so saturation and the interpolator's overshoot get exercised */
    for (int i = 0; i < 64; i++) {
        int16_t s = (i & 1) ? 32767 : -32768;
        sram[0x18000 + 2 * i] = (uint8_t)s; sram[0x18000 + 2 * i + 1] = (uint8_t)(s >> 8);
    }
}

/* ---- scene 3's ARM: what the firmware's stream service does, frame by frame.
 * It reads the lane's rd, and while a chunk fits it copies file frames into
 * the ring at slot (wr - start) mod size, wrapping at the file's end to its
 * loop point,
 * then publishes the new wr: lane 0 through the 65816's registers, lane 1
 * through the MCU port, so both paths are covered. */
struct lane_arm { int open, stalled; uint32_t file, frames, loop, fb, ring_base, ring, wr, fpos, chunk, start; };
static struct lane_arm arm[2];

static void blkcopy(uint32_t src, uint32_t dst, uint32_t len) {
    fprintf(cmds, "%d C %05X %05X %X\n", cur_frame, src, dst, len);
    memmove(&sram[dst], &sram[src], len);
}

static void publish(int lane, uint32_t wr) {
    if (lane == 0) {
        reg(0x10, wr & 0xFF); reg(0x11, (wr >> 8) & 0xFF); reg(0x12, (wr >> 16) & 0xF);
    } else {
        fprintf(cmds, "%d M %X %05X\n", cur_frame, lane, wr & 0xFFFFF);
        lane_wr[lane] = wr & 0xFFFFF;
    }
}

static void arm_service(void) {
    for (int ln = 0; ln < 2; ln++) {
        struct lane_arm *a = &arm[ln];
        if (!a->open || a->stalled) continue;
        uint32_t ring = a->ring;
        for (;;) {
            uint32_t used = (a->wr - lane_rd[ln]) & 0xFFFFF;
            if (ring - used < a->chunk) break;
            uint32_t left = a->chunk;
            while (left) {
                uint32_t slot = ((a->wr - a->start) & 0xFFFFF) % ring;
                uint32_t n = left;
                if (n > ring - slot) n = ring - slot;          /* split at the ring's end */
                if (n > a->frames - a->fpos) n = a->frames - a->fpos;   /* and at the file's */
                blkcopy(a->file + a->fpos * a->fb, a->ring_base + slot * a->fb, n * a->fb);
                a->wr = (a->wr + n) & 0xFFFFF;
                a->fpos += n;
                if (a->fpos == a->frames) a->fpos = a->loop;   /* the seam */
                left -= n;
            }
            publish(ln, a->wr);
        }
    }
}

#define ENV_V(m, a, d, s_, r) (((uint32_t)(m) << 30) | ((uint32_t)(a) << 23) | ((uint32_t)(d) << 16) | ((uint32_t)(s_) << 8) | (uint32_t)(r))
#define ENV_P(m, t, s0, s1)    (((uint32_t)(m) << 30) | ((uint32_t)(t) << 23) | ((uint32_t)(uint8_t)(s0) << 8) | (uint32_t)(uint8_t)(s1))

#define Q15(x) ((uint32_t)(uint16_t)(int16_t)((x) * 32768.0))
#define FIR4(a, b, c, d) ((uint32_t)(uint8_t)(a) | ((uint32_t)(uint8_t)(b) << 8) | ((uint32_t)(uint8_t)(c) << 16) | ((uint32_t)(uint8_t)(d) << 24))

static void scene_writes(int scene, int f) {
    cur_frame = f;
    if (scene == 9) {                 /* a listening demo (mix_ref wav 9): dry, echo, reverb, 3 s each */
        static const uint32_t step[8] = { 0x9999, 0xACCC, 0xC000, 0xE666, 0x10000, 0x13333, 0x15999, 0x19999 };
        static const int tune[16] = { 0, 2, 4, 7, 4, 2, 5, 3, 1, 4, 6, 7, 5, 3, 2, 0 };
        if (f == 0) {
            reg(0xA, 0x00); reg(0xB, 0x01);
            /* a plucked sine: 6 whole-period loops then off, 5 ms in, 400 ms down */
            for (int k = 0; k < 8; k++)
                hwrite_e(k, 0x00000 | (1u << 24) | (1u << 26), 4074, (110u << 20),
                         step[k] | ((uint32_t)(uint8_t)(k * 24 - 84) << 20), 0x06000000u, 4074,
                         ENV_V(1, 46, 98, 0, 60), 0);
            fxset(0, 0x30000);              /* echo: 8,000 frames (171 ms) */
            fxset(2, Q15(0.55) | (1u << 16) | (1u << 17));
            fxset(3, Q15(0.7) | (Q15(0.7) << 16));
            fxset(4, FIR4(80, 30, 10, 4));
            fxset(5, FIR4(2, 1, 1, 0));
            fxset(1, 8000);
            fxset(7, Q15(0.86) | (Q15(0.25) << 16));
            fxset(8, Q15(0.06));
            fxset(9, 0x1C00 | (0x1C00u << 16));
            fxset(6, 0x20000 | (1u << 24) | (1u << 25));
        }
        if (f % 11719 == 0 && f < 9 * 46875 - 23438) {
            int n = (f / 11719) & 15;
            int sec = f / 46875;
            freg(0x5, sec < 3 ? 0x00 : sec < 6 ? 0x0D : 0xF0);
            treg(0x0, tune[n]);
        }
        return;
    }
    if (scene == 11) {                /* steering (rev 0.50) */
        if (f == 0) {
            reg(0xA, 0x00); reg(0xB, 0x01);
            /* h0: 16-bit sine at $00000, looping 0-3000 until stopped, vol 40, centre, 1.0 */
            hwrite_l(0, 0x00000 | (1u << 24) | (1u << 26), 3000, 40u << 20, 0x10000, 0, 0);
            /* h1: 8-bit unsigned at $08000, looping until stopped, vol 50, pan -40, 1.5 */
            hwrite_l(1, 0x08000 | (1u << 26), 3501, 50u << 20, 0x18000 | ((uint32_t)(uint8_t)-40 << 20), 0, 0);
            /* h2: IMA ADPCM (scene 4's A), looping from 700 until stopped, vol 40, 2.0 */
            hwrite_l(2, 0x1D000 | (1u << 29) | (1u << 26), 1400 | (256u << 19), 40u << 20,
                     0x20000, 700, 0);
            /* h3: the sine looping, with a time ADSR and a time sweep (rev 0.46):
             *     the engine works from the steered W3/W4 */
            hwrite_e(3, 0x00000 | (1u << 24) | (1u << 26), 3000, 40u << 20, 0x0C000, 0, 0,
                     (1u << 30) | (60u << 23) | (80u << 16) | (160u << 8) | 70u,
                     (1u << 30) | (90u << 23) | ((uint32_t)(uint8_t)-20 << 8) | 30u);
            /* h4: a short 8-bit one-shot, for plays the steers race */
            hwrite(4, 0x1F800, 300, 60u << 20, 0x0C000 | (30u << 20));
            treg(0x0, 0); treg(0x0, 1); treg(0x0, 2); treg(0x0, 3);   /* voices 3, 4, 5, 6 */
        }
        if (f >= 10 && f < 900) {         /* every frame: voice 3 swept through everything */
            uint32_t vol = (uint32_t)(f * 7) % 512;
            int pan = (int)((f * 5) % 256) - 128;
            uint32_t rat = 0x1000 + (uint32_t)(f * 151) % 0xF000;
            steer_w(3, 0, vol, pan, rat, 0);
        }
        if (f >= 20 && f < 900 && f % 3 == 0)   /* voices 4 and 5, slower */
            steer_w(4, 1, 20 + (uint32_t)(f % 300), 127 - (f % 256), 0x2000 + (uint32_t)(f * 37) % 0x6000, 0);
        if (f >= 20 && f < 900 && f % 5 == 1)
            steer_w(5, 2, 300 - (uint32_t)(f % 250), -(f % 129), 0x8000 + (uint32_t)(f * 11) % 0x7FFF, 0);
        if (f >= 30 && f < 900 && f % 7 == 2)   /* the envelope voice */
            steer_w(6, 3, 100 + (uint32_t)(f % 400), (f % 200) - 100, 0x3000 + (uint32_t)(f * 13) % 0x3000, 0);
        if (f == 100) steer_w(3, 0, 511, 127, 0xFFFF, 0);      /* the ends: the clamp, the far side */
        if (f == 101) steer_w(3, 0, 0, -128, 0x0001, 0);
        if (f == 300) steer_w(7, 0, 200, 0, 0x4000, 0);        /* no play on voice 7: ignored */
        if (f == 310) steer_w(3, 1, 200, 0, 0x4000, 0);        /* the wrong handle: ignored */
        if (f == 400) {                                        /* the 65816 keys voice 4 on itself: */
            voice(4, 0x00000, 1, 0, 1, 500, 0, 0x10000, 30, 30);
            keyon(0x0010);                                     /* no handle's any more, steers ignored */
        }
        /* a play and a steer right behind it: the values first, then the
         * play and the voice back to back, so the steer arrives while the
         * play machine is still busy and must wait for it */
        /* (rev 0.59: the bench writes this page at the 65816's pace, and the
         * engine takes a play from the queue before the next write lands, so
         * a stop of a handle nothing plays goes between: the steer then waits
         * behind it in the queue, as it would behind a second play) */
        if (f == 500) { steer_vals(4, 90, -60, 0x6000); treg_w(0x0, 4, 1); treg_w(0x4, 199, 1); freg_w(0xF, 7, 1); }    /* h4: voice 7 */
        if (f == 520) { steer_vals(4, 200, 100, 0x5000); treg_w(0x0, 4, 1); freg_w(0xF, 8, 1); }   /* voice 8 */
        if (f == 600) treg(0x4, 1);                             /* nothing plays h1 now */
        if (f == 610) { steer_vals(1, 150, 50, 0x3000); treg_w(0x0, 1, 1); freg_w(0xF, 9, 1); }    /* h1 again: voice 9 */
        if (f == 950) steer_w(3, 0, 256, 0, 0x4000, 0);        /* as recorded */
        if (f == 960) steer_w(15, 0, 100, 0, 0x4000, 0);       /* the last: ignored, so $FF */
        return;
    }
    if (scene == 10) {                /* the reverb's fill, long (rev 0.49): 19,000 passes */
        if (f == 0) {
            reg(0xA, 0x00); reg(0xB, 0x01);
            /* $08000 over random bytes, not known clear: silent for 16,384
               passes, then the combs' feedback (damping's bit 31 set, ignored)
               returns after ~2 x 600 more */
            fxset(7, Q15(0.8) | ((0x8000u | 0x3000u) << 16));
            fxset(8, Q15(0.125));
            fxset(9, 0x1000 | (0x1000u << 16));
            fxset(6, 0x08000 | (1u << 24));
            voice(1, 0x10000, 1, 1, 1, 2048, 0, 0x0F0E1, 300, 300);
            cfgw(1, 7, 0xF0);
            keyon(0x0002);
        }
        return;
    }
    if (scene == 8) {                 /* the effects (rev 0.49) */
        if (f == 0) {
            reg(0xA, 0x00); reg(0xB, 0x01);
            /* echo: 300 frames at $1A000 over random bytes (the fill hides them),
               feedback 0.5, an identity FIR, volumes 0.6 / 0.4 */
            fxset(0, 0x1A000);
            fxset(2, Q15(0.5) | (1u << 16));
            fxset(3, Q15(0.6) | (Q15(0.4) << 16));
            fxset(4, FIR4(127, 0, 0, 0));
            fxset(5, 0);
            fxset(1, 300);
            /* reverb: $08000, zeroed, known clear; room 0.63, damping 0.2,
               input 1/16, unity out */
            fxset(7, Q15(0.63) | (Q15(0.2) << 16));
            fxset(8, Q15(0.0625));
            fxset(9, 0x1000 | (0x1000u << 16));
            fxset(6, 0x08000 | (1u << 24) | (1u << 25));
            /* a pluck with both sends full, and a stereo loop sending to the reverb */
            voice(0, 0x00000, 1, 0, 0, 3000, 0, 0x10000, 300, 200);
            cfgw(0, 7, 0xFF);
            voice(1, 0x10000, 1, 1, 1, 2048, 0, 0x0F0E1, 180, 0);
            cfgw(1, 7, 0xC0);
            keyon(0x0003);
        }
        if (f == 100) {               /* a handle with its own sends, then an override */
            hwrite_e(0, 0x00000 | (1u << 24), 900, (300u << 20) | 0x5A, 0x14000 | ((uint32_t)(uint8_t)-40 << 20),
                     0, 0, 0, 0);
            treg(0x0, 0);
        }
        if (f == 130) { freg(0x5, 0x0F); treg(0x0, 0); }
        if (f == 400) {               /* ping-pong and a low-pass FIR */
            fxset(2, Q15(0.7) | (1u << 16) | (1u << 17));
            fxset(4, FIR4(64, 32, 16, 8));
            fxset(5, FIR4(4, 2, 1, 1));
            voice(2, 0x18000, 1, 0, 1, 64, 10, 0x1C000, 511, 511);   /* the extremes, into both */
            cfgw(2, 7, 0xFF);
            keyon(0x0004);
        }
        if (f == 520) keyoff(0x0004);
        if (f == 700) {               /* negative feedback, an inverted side, a ringing FIR */
            fxset(2, Q15(-0.6) | (1u << 16));
            fxset(3, Q15(-0.9) | (Q15(0.99) << 16));
            fxset(4, FIR4(-30, 90, 127, -50));
            fxset(5, FIR4(20, -127, 60, -10));
        }
        if (f == 900) fxset(2, Q15(0.5));           /* writes off: the ring freezes (past one line, 300) */
        if (f == 1000) fxset(7, Q15(0.7) | (0x3000u << 16));
        if (f == 1250) {              /* a shorter echo: a restart, and the fill again */
            fxset(2, Q15(0.45) | (1u << 16));
            fxset(1, 150);
        }
        if (f == 1300) {              /* a long, bright tail */
            fxset(7, Q15(0.98) | (Q15(0.0) << 16));
            fxset(9, 0x7000 | ((uint32_t)(uint16_t)-0x3000 << 16));
            keyoff(0x0003);
        }
        if (f == 1350) { keyon(0x0001); }
        if (f == 1500) fxset(6, 0x08000 | (1u << 24));   /* restart, not known clear: silent */
        if (f == 1700) { fxset(1, 0); fxset(6, 0); }      /* both off */
        if (f == 1750) keyon(0x0001);
        return;
    }
    if (scene == 12) {                /* every voice at once, the envelopes' worst case (rev 0.53) */
        if (f == 0) {
            reg(0xA, 0x00); reg(0xB, 0x01);
            /* h0: 16-bit sine, 600 frames, loop 100-300 six more times, vol 12,
             *     1.5; whole-effect ADSR and a whole-effect sweep: the
             *     update's longest path (repeats, the ramp, the sweep) */
            hwrite_e(0, 0x00000 | (1u << 24) | (1u << 26), 600, 12u << 20, 0x18000,
                     100 | (6u << 24), 300, ENV_V(2, 100, 90, 120, 100), ENV_P(2, 120, -40, 50));
            /* h1: the same by time, with a release asked part way */
            hwrite_e(1, 0x00000 | (1u << 24) | (1u << 26), 600, 12u << 20, 0x14000,
                     100 | (6u << 24), 300, ENV_V(1, 40, 47, 120, 55), ENV_P(1, 53, 32, -64));
            /* voices 3-15, back to back (no wait: each play's voice is
             * reserved at its write, so the next takes another). Voice 15
             * holds h1: its release by time shows inside the scene, where
             * h0's by the effect moves its gain less than a step */
            for (int k = 0; k < 13; k++) treg_w(0x0, ~k & 1, 1);   /* h1, h0, ... h1: voice 15 h1 */
            /* and voices 0-2 by the 65816, no envelopes: the pass at its longest */
            voice(0, 0x00000, 1, 0, 1, 500, 0, 0x18000, 12, 12);
            voice(1, 0x00000, 1, 0, 1, 500, 0, 0x14000, 12, 12);
            voice(2, 0x00000, 1, 0, 1, 500, 0, 0x1C000, 12, 12);
            keyon(0x0007);
        }
        if (f == 300) treg(0x4, 1);       /* h1's releases, voice 15 among them */
        if (f == 600) treg(0x4, 0);       /* and h0's */
        return;
    }
    if (scene == 7) {                 /* envelopes (rev 0.46) */
        if (f == 0) {
            reg(0xA, 0x00); reg(0xB, 0x01);
            /* h0: 16-bit sine, 4000 frames, vol 100, 1.0; a time ADSR: attack
             *     ~51 updates, decay ~32 to 128, release ~64 */
            hwrite_e(0, 0x00000 | (1u << 24), 4000, 100u << 20, 0x10000, 0, 0,
                     ENV_V(1, 45, 47, 128, 55), 0);
            /* h1: the same, vol 80, pan -40; a time pitch sweep, half an
             *     octave up to one down over ~102 updates */
            hwrite_e(1, 0x00000 | (1u << 24), 4000, 80u << 20, 0x10000 | ((uint32_t)(uint8_t)-40 << 20), 0, 0,
                     0, ENV_P(1, 53, 32, -64));
            /* h2: the sine, 600 frames, loop 100-300 four more times, vol 120,
             *     pan 50, 1.5; whole-effect ADSR (a quarter each, sustain
             *     100) and a whole-effect sweep up an octave */
            hwrite_e(2, 0x00000 | (1u << 24) | (1u << 26), 600, 120u << 20, 0x18000 | (50u << 20),
                     100 | (4u << 24), 300, ENV_V(2, 111, 111, 100, 111), ENV_P(2, 127, 0, 64));
            /* h3: h2 with one repeat: the same shapes over a shorter effect */
            hwrite_e(3, 0x00000 | (1u << 24) | (1u << 26), 600, 120u << 20, 0x18000 | (50u << 20),
                     100 | (1u << 24), 300, ENV_V(2, 111, 111, 100, 111), ENV_P(2, 127, 0, 64));
            /* h4: the sine looping 1000-2000 until stopped, vol 90, 1.25;
             *     whole mode (no end: no release ceiling), a time release */
            hwrite_e(4, 0x00000 | (1u << 24) | (1u << 26), 3000, 90u << 20, 0x14000,
                     1000, 2000, ENV_V(3, 111, 111, 160, 55), ENV_P(2, 111, -32, 32));
            /* h5: 8-bit, 2000 frames, vol 60, 0.75; instant attack */
            hwrite_e(5, 0x08000, 2000, 60u << 20, 0x0C000, 0, 0, ENV_V(1, 0, 47, 200, 40), 0);
            /* h6: the sine at 3.0 swept up an octave by time: clamped under 4.0 */
            hwrite_e(6, 0x00000 | (1u << 24), 3000, 60u << 20, 0x30000, 0, 0, 0, ENV_P(1, 53, 0, 64));
            treg(0x0, 0);                                    /* voice 3 */
        }
        if (f == 10) { treg(0x5, 0x00); treg(0x6, 0x50); treg(0x0, 1); }   /* voice 4, pitch 1.25 too */
        if (f == 20) treg(0x0, 2);                           /* voice 5 */
        if (f == 30) treg(0x0, 3);                           /* voice 6 */
        if (f == 40) treg(0x0, 4);                           /* voice 7 */
        if (f == 800) treg(0x4, 1);                          /* no volume envelope: off at once */
        if (f == 1000) {                                     /* the 65816 takes voice 4: */
            voice(4, 0x00000, 1, 0, 1, 500, 0, 0x8000, 40, 40);   /* W3/W4 again */
            keyon(0x0010);
        }
        if (f == 1500) treg(0x4, 0);                         /* h0's release */
        if (f == 2000) treg(0x4, 4);                         /* h4's */
        if (f == 2300) for (int k = 0; k < 8; k++) treg(0x0, 5);   /* eight envelope voices */
        if (f == 2600) treg(0x0, 0);
        if (f == 2620) treg(0x4, 0);                         /* a release in the attack */
        if (f == 2700) treg(0x0, 6);
        if (f == 2800) {                                     /* a stage step past 32 bits (rev 0.55): */
            /* h7: 16 frames, whole mode, every stage code 7 (k = 2^18): an
             * update a quarter of the effect on (dw $4000) makes k * dw 2^32
             * exactly, whose low word is 0 */
            hwrite_e(7, 0x00000 | (1u << 24), 16, 100u << 20, 0x10000, 0, 0, ENV_V(2, 7, 7, 0, 7), 0);
            treg(0x0, 7);
        }
        return;
    }
    if (scene == 6) {                 /* handles: a play in one write */
        if (f == 0) {
            reg(0xA, 0x00); reg(0xB, 0x01);
            /* (the volumes are low so the storm doesn't clip: a clipped
             *  sample hides what the voices under it play) */
            /* h0: 16-bit, the sine table at $00000, 3000 frames, vol 30, pan +40, 3.0 */
            hwrite(0, 0x00000 | (1u << 24), 3000, 30u << 20, 0x30000 | (40u << 20));
            /* h1: 8-bit unsigned at $08000, 3501 frames, vol 40, centre, 3.9 */
            hwrite(1, 0x08000, 3501, 40u << 20, 0x3E666);
            /* h2: 16-bit, the extremes at $18000, 64 frames, vol 90, pan -100 */
            hwrite(2, 0x18000 | (1u << 24), 64, 90u << 20, 0x1C000 | ((uint32_t)(uint8_t)-100 << 20));
            /* h3: 8-bit unsigned at $1F800, 300 frames, vol 60, pan 127; the
             *     record's stereo, stream and lane bits set, which a play
             *     drops (a resident sound is never a stream; rev 0.55) */
            hwrite(3, 0x1F800 | (1u << 25) | (1u << 27) | (1u << 28), 300, 60u << 20, 0x0C000 | (127u << 20));
            /* h5: IMA ADPCM, scene 4's A at $1D000 (block align 256), 3000
             *     samples, vol 50, pan -30, 2.5: the align goes to W5 */
            hwrite(5, 0x1D000 | (1u << 29), 3000 | (256u << 19), 50u << 20,
                   0x28000 | ((uint32_t)(uint8_t)-30 << 20));
            /* h200: a record far up the table, 16-bit, 2500 frames, vol 30, 2.0 */
            hwrite(200, 0x00000 | (1u << 24), 2500, 30u << 20, 0x20000);
            /* h6: 16-bit sine, 300 frames, loop 50-150 three more times, then
             *     the tail to 300 and the end; vol 40, pan -50, 2.5 (rev 0.44) */
            hwrite_l(6, 0x00000 | (1u << 24) | (1u << 26), 300, 40u << 20,
                     0x28000 | ((uint32_t)(uint8_t)-50 << 20), 50 | (3u << 24), 150);
            /* h7: ADPCM (scene 4's A), 1400 samples, looping from 700 to the
             *     end until stopped; vol 40, centre, 3.0 */
            hwrite_l(7, 0x1D000 | (1u << 29) | (1u << 26), 1400 | (256u << 19), 40u << 20,
                     0x30000, 700, 0);
            /* h8: 8-bit, 300 frames, the whole of it once more (loop end 0 =
             *     the length), vol 50, pan 90, 2.0 */
            hwrite_l(8, 0x08000 | (1u << 26), 300, 50u << 20, 0x20000 | (90u << 20), 0 | (1u << 24), 0);
            treg(0x0, 0);                                    /* voice 3 */
            treg(0x3, (uint8_t)-60); treg(0x0, 1);           /* voice 4, panned -60 */
            treg(0x0, 2);                                    /* voice 5 */
            treg(0x1, 0x50); treg(0x2, 0x00); treg(0x0, 3);  /* voice 6, volume 80 */
            treg(0x0, 1);                                    /* voice 7, the defaults again */
            treg(0x0, 5);                                    /* voice 8: ADPCM */
        }
        if (f == 5) for (int k = 0; k < 10; k++) treg(0x0, k & 1 ? 200 : 0);   /* 7 more fit; 3 dropped */
        if (f == 6) treg(0x0, 2);                            /* none free either */
        if (f == 7) treg(0x7, 0);                            /* dropped back to 0 ... */
        if (f == 8) treg(0x0, 3);                            /* ... and one more: 1 */
        if (f == 450) { treg(0x1, 0x60); treg(0x2, 0x00); treg(0x3, 20); treg(0x0, 1); }   /* 96, +20 */
        if (f == 600) treg(0x0, 5);                          /* ADPCM again, in a voice a sound has left */
        if (f == 700) {                                      /* the 65816 keys on voice 15 itself, */
            voice(15, 0x00000, 1, 0, 1, 500, 0, 0x10000, 30, 30);   /* over a storm h0: a stop */
            keyon(0x8000);                                   /* of h0 must leave it alone */
        }
        if (f == 1010) { treg(0x0, 6); treg(0x0, 7); treg(0x0, 8); treg(0x0, 7); }   /* loops (3, 9, 11, 13) */
        if (f == 1300) treg(0x4, 7);                         /* both h7s stop; h6 and h8 end themselves */
        if (f == 1320) { treg(0x4, 200); treg(0x4, 0); }     /* voice 15 (an h0 the 65816 keyed over) plays on */
        if (f == 1330) {                                     /* pitch overrides (rev 0.45) */
            treg(0x5, 0x45); treg(0x6, 0x23); treg(0x0, 1);  /* h1 at $2345 (0.55) */
            treg(0x5, 0x00); treg(0x6, 0xC0); treg(0x0, 3);  /* h3 at 3.0: 0.75 -> 2.25 */
            treg(0x5, 0xFF); treg(0x6, 0xFF); treg(0x0, 0);  /* h0 3.0 at ~4: clamped */
            treg(0x0, 2);                                    /* used once: h2 as recorded */
        }
        if (f == 1399) treg(0x0, 0);                         /* the last frame */
        return;
    }
    if (scene == 3) {
        if (f == 0) {
            reg(0xA, 0x00); reg(0xB, 0x01);
            /* lane 0: stereo pair, head 300 frames at $15000, ring $14000 (500) */
            arm[0] = (struct lane_arm){ 1, 0, 0x16000, 800, 500, 4, 0x14000, 500, 300, 300, 128, 300 };
            arm[1] = (struct lane_arm){ 1, 0, 0x00000, 200, 50, 2, 0x1C000, 300, 0, 0, 100, 0 };
            publish(0, 300);                                /* the head is "written" */
            publish(1, 0);
            voice(0, 0x15000, 1, 1, 0, 300, 0, 0x30000, 150, 0);
            cfgw(0, 0, 0x15000 | (1u << 24) | (1u << 25) | (1u << 27));
            cfgw(0, 5, 0x14000); cfgw(0, 6, 500);
            voice(1, 0x15002, 1, 1, 0, 300, 0, 0x30000, 0, 150);
            cfgw(1, 0, 0x15002 | (1u << 24) | (1u << 25) | (1u << 27));
            cfgw(1, 5, 0x14002); cfgw(1, 6, 500);
            /* lane 1: mono, no head (a prepared stream), 0.75x */
            voice(2, 0x00000, 1, 0, 0, 0, 0, 0x0C000, 110, 110);
            cfgw(2, 0, 0x00000 | (1u << 24) | (1u << 27) | (1u << 28));
            cfgw(2, 5, 0x1C000); cfgw(2, 6, 300);
            cfgw(2, 12, 123);                               /* stale ring position: keyon must clear it */
            keyon(0x0003);
        }
        if (f == 6) keyon(0x0004);
        if (f == 150) arm[0].stalled = 1;                  /* the card stalls ... */
        if (f == 330) arm[0].stalled = 0;                  /* ... and comes back */
        arm_service();
        return;
    }
    if (scene == 4) {                 /* IMA ADPCM and unsigned 8-bit */
        if (f == 0) {
            reg(0xA, 0x00); reg(0xB, 0x01);
            /* A: 3.0x, 900 samples looping from 700 (mid-block 1): loops at
             * about frame 300, then every ~67 frames, restoring the snapshot */
            voice(0, 0x1D000, 0, 0, 1, 900, 700, 0x30000, 200, 200);
            cfgw(0, 0, 0x1D000 | (1u << 26) | (1u << 29)); cfgw(0, 5, 256);
            /* A again at 3.6x, 1400 samples looping from 1: blocks crossed
             * mid-pass, and a loop near frame 389 */
            voice(1, 0x1D000, 0, 0, 1, 1400, 1, 0x39999, 120, 40);
            cfgw(1, 0, 0x1D000 | (1u << 26) | (1u << 29)); cfgw(1, 5, 256);
            /* B: 4.0x, 1500 samples, plays once and ends near frame 376: the
             * corrupt header at 1017 (index 100 -> 88) and the square's clamps */
            voice(2, 0x1E000, 0, 0, 0, 1500, 0, 0x40000, 60, 180);
            cfgw(2, 0, 0x1E000 | (1u << 29)); cfgw(2, 5, 512);
            /* 8-bit unsigned, looping */
            voice(3, 0x1F800, 0, 0, 1, 300, 30, 0x0C000, 150, 150);
            /* C: near silence at 2.5x, looping whole */
            voice(4, 0x1F000, 0, 0, 1, 1000, 0, 0x28000, 511, 511);
            cfgw(4, 0, 0x1F000 | (1u << 26) | (1u << 29)); cfgw(4, 5, 256);
            /* stale decoder state that keyon must clear */
            cfgw(0, 13, 0x0050ABCD); cfgw(0, 14, 0x12345678);
            keyon(0x001F);
        }
        if (f == 250) keyon(0x0002);                       /* retrigger mid-decode */
        if (f == 300) cfgw(1, 3, 0x14000);                 /* bend */
        return;
    }
    if (scene == 1) {                 /* one voice, step 1.0: output is the samples */
        if (f == 0) {
            reg(0xA, 0x00); reg(0xB, 0x01);                /* master target 256 */
            voice(0, 0x00000, 1, 0, 1, 4096, 0, 0x10000, 256, 256);
            keyon(0x0001);
        }
        return;
    }
    /* scene 2: everything at once */
    if (f == 0) {
        reg(0xA, 0xC0); reg(0xB, 0x00);                    /* master target 192 */
        voice(0, 0x00000, 1, 0, 1, 200, 100, 0x0B3A2, 200, 60);    /* 0.70x, loops at 100 */
        voice(1, 0x10000, 1, 1, 1, 2048, 0, 0x0F0E1, 256, 0);      /* stereo L */
        voice(2, 0x10002, 1, 1, 1, 2048, 0, 0x0F0E1, 0, 256);      /* stereo R */
        voice(3, 0x08000, 0, 0, 0, 900, 0, 0x08000, 300, 300);     /* 8-bit, 0.5x, ends */
        voice(4, 0x18000, 1, 0, 1, 64, 10, 0x1C000, 511, 511);     /* extremes, 1.75x, loops at 10 */
        voice(5, 0x0A000, 0, 0, 0, 50, 0, 0x3E000, 128, 400);      /* 3.875x, short */
        keyon(0x003F);
    }
    if (f == 40) {
        for (int v = 6; v < 16; v++)
            voice(v, (rnd() & 0xFFFF), rnd() & 1, 0, rnd() & 1, 200 + (rnd() & 1023),
                  rnd() & 63, 0x02000 + (rnd() % 0x30000), rnd() & 0x1FF, rnd() & 0x1FF);
        keyon(0xFFC0);
    }
    if (f == 120) keyoff(0x0300);                          /* two voices off */
    if (f == 150) { cfgw(0, 3, 0x2A000); cfgw(0, 4, 50 | (300u << 16)); }  /* bend + pan */
    if (f == 200) keyon(0x0011);                           /* retrigger two */
    if (f == 260) { reg(0xA, 0x40); reg(0xB, 0x00); }      /* master down to 64 */
    if (f == 330) { keyon(0x0100); keyoff(0x0100); }       /* on + off same frame: on wins */
}

static void write_sram_hex(const char *dir) {
    char p[512]; snprintf(p, sizeof p, "%s/sram.hex", dir);
    FILE *f = fopen(p, "w");
    for (int i = 0; i < SCENE_SPAN; i++) fprintf(f, "%02X\n", sram[i]);
    fclose(f);
}

int main(int argc, char **argv) {
    make_rom();
    make_exp();
    if (argc >= 3 && !strcmp(argv[1], "exp")) {
        FILE *f = fopen(argv[2], "w");
        for (int i = 0; i < 256; i++) fprintf(f, "%04X\n", exp_t[i]);
        fclose(f);
        return 0;
    }
    if (argc >= 3 && !strcmp(argv[1], "rom")) {
        FILE *f = fopen(argv[2], "w");
        for (int i = 0; i < 256; i++)
            fprintf(f, "%04X%04X\n", (uint16_t)rom_w1[i], (uint16_t)rom_w0[i]);
        fclose(f);
        return 0;
    }
    if (argc >= 4 && !strcmp(argv[1], "wav")) {     /* listen to a scene: 46,875 Hz stereo */
        int scene = atoi(argv[2]), frames = (scene == 8) ? 1900 : (scene == 7) ? 3000 : (scene == 9) ? 9 * 46875 : 1400;
        fill_audio();
        if (scene == 8) memset(&sram[0x08000], 0, 32768);
        if (scene == 9) memset(&sram[0x20000], 0, 32768);
        cmds = fopen(
#ifdef _WIN32
            "NUL",
#else
            "/dev/null",
#endif
            "w");
        FILE *w = fopen(argv[3], "wb");
        uint32_t bytes = (uint32_t)frames * 4, v32;
        uint16_t v16;
        fwrite("RIFF", 1, 4, w); v32 = 36 + bytes; fwrite(&v32, 4, 1, w);
        fwrite("WAVEfmt ", 1, 8, w); v32 = 16; fwrite(&v32, 4, 1, w);
        v16 = 1; fwrite(&v16, 2, 1, w); v16 = 2; fwrite(&v16, 2, 1, w);
        v32 = 46875; fwrite(&v32, 4, 1, w); v32 = 46875 * 4; fwrite(&v32, 4, 1, w);
        v16 = 4; fwrite(&v16, 2, 1, w); v16 = 16; fwrite(&v16, 2, 1, w);
        fwrite("data", 1, 4, w); fwrite(&bytes, 4, 1, w);
        for (int f = 0; f < frames; f++) {
            int16_t l, r;
            scene_writes(scene, f);
            pass(&l, &r);
            fwrite(&l, 2, 1, w); fwrite(&r, 2, 1, w);
        }
        fclose(w);
        return 0;
    }
    if (argc < 4 || strcmp(argv[1], "scene")) {
        fprintf(stderr, "usage: mix_ref rom <file> | mix_ref exp <file> | mix_ref scene <n> <dir> | mix_ref wav <n> <file>\n");
        return 2;
    }
    int scene = atoi(argv[2]);
    const char *dir = argv[3];
    int frames = (scene == 1) ? 200 : (scene == 6) ? 1400 : (scene == 7) ? 3000 : (scene == 8) ? 1900 : (scene == 10) ? 19000
               : (scene == 11) ? 1000 : (scene == 12) ? 900 : 420;
    char p[512];
    fill_audio();
    if (scene == 8) memset(&sram[0x08000], 0, 32768);   /* the reverb's region, known clear */
    write_sram_hex(dir);
    snprintf(p, sizeof p, "%s/cmds.txt", dir);  cmds = fopen(p, "w");
    snprintf(p, sizeof p, "%s/expected.txt", dir);
    FILE *exp = fopen(p, "w");
    for (int f = 0; f < frames; f++) {
        int16_t l, r;
        scene_writes(scene, f);
        pass(&l, &r);
        fprintf(exp, "%d %04X %04X\n", f, (uint16_t)l, (uint16_t)r);
    }
    fprintf(exp, "X %02X %02X %05X %05X %X %04X %02X %02X %02X\n", lane_under[0], lane_under[1], lane_rd[0], lane_rd[1],
            (unsigned)((cfg[0][8] >> 16) & 1), active, dropped, tg_last, st_last);
    fclose(cmds); fclose(exp);
    (void)lat_on; (void)lat_off;
    return 0;
}
#endif /* MIX_REF_LIB */
