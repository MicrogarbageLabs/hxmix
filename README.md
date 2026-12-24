# hxmix

A small fixed-point audio mixer in C11. It is the HX-422 cartridge's mixer made into a library: at 46,875 Hz with 16 voices it produces the same samples as the hardware's golden model, and at any other rate it is the same engine.

- **Voices:** 16 by default, any number by config. Cubic (Catmull-Rom) interpolation from any source rate.
- **Formats:** 8-bit unsigned, 16-bit signed, mono or stereo, and **IMA ADPCM** (WAV layout, mono). An ADPCM loop can start on any sample.
- **Loops:** any start and end point, looping until stopped or **counted** (n times, then the tail).
- **Envelopes:** ADSR volume and a ±2-octave **pitch envelope**, timed or stretched over the whole sound.
- **Pitch bending:** a pitch ratio per play, and **steering** of a playing sound's volume, pan and pitch.
- **Streams:** **several resident primed heads** per stream. Jumping to one plays it at once while the producer seeks its file, so an SD-card stall can't be heard. After the head comes a ring the producer keeps filling. An underrun holds the stream's place rather than skipping. Mono or stereo.
- **Effects:** an echo (8-tap filter, feedback, ping-pong) and a Freeverb-style reverb, with per-voice sends to each.
- **An output stage (optional):** buses (effects, voice, music, UI) with their own levels, **voice clarity** (the 1�4 kHz band of effects and music dips while voices sound), **loudness equalization** and a **limiter**. Off unless a mixer is made with it, so the HX-422 match is untouched.
- **Thread-safe** through a command queue. `hxm_render` never takes a lock, so it can run in an interrupt.
- **No dependencies:** the core needs `<stdatomic.h>` and nothing else. Built with `-DHXM_NO_MALLOC` it has no libc references at all; its object is about 12.5 KB of x86-64 code at `-Os`.

## Download

The [releases](https://github.com/MicrogarbageLabs/hxmix/releases) have a package for Linux and one for Windows (MinGW-w64), and `hxmix-sha256.txt` to check them against. The [nightly](https://github.com/MicrogarbageLabs/hxmix/releases/tag/nightly) is the latest `main` that passed the tests, rebuilt every night it changes. Each package holds:

| | Linux (`hxmix-linux-x86_64.tar.gz`) | Windows (`hxmix-windows-x86_64.zip`) |
|---|---|---|
| the core | `libhxmix.a` | `libhxmix.a` |
| sound devices, one library each | `libhxmix-out-alsa.a` (link `-ldl -lpthread`), `libhxmix-out-null.a` | `libhxmix-out-wasapi.a` (link `-lole32`), `libhxmix-out-null.a` |
| the tool | `imapack` | `imapack.exe` |
| to compile in instead | `include/`, `src/`, `out/` | the same |

Link the core and one device: `cc app.c -Ihxmix-linux-x86_64/include hxmix-linux-x86_64/libhxmix-out-alsa.a hxmix-linux-x86_64/libhxmix.a -ldl -lpthread -lm`.

## Use

Add `include/` to your include path and compile `src/hxmix.c`. For a sound device, also compile one file from `out/`. Or link the libraries from a [release](#download).

```c
#include "hxmix_out.h"

hxm_config c;
hxm_config_default(&c, hxm_out_native_rate());
hxmix *m = hxm_create(&c);

int boom = hxm_sound_add(m, &(hxm_sound){
    .data = pcm, .frames = n, .format = HXM_S16, .rate = 22050,
    .volume = HXM_UNITY, .reverb = 6,
    .venv = { HXM_ENV_TIME, 120, 100, 40, 90 } });   /* attack, decay, sustain, release */

hxm_out *o = hxm_out_start(m, 0);                     /* a thread calls hxm_render */

hxm_id id = hxm_play(m, boom, &(hxm_play_opts){
    .set = HXM_SET_RATIO | HXM_SET_PAN, .ratio = HXM_RATIO(1.5), .pan = -40 });
hxm_steer(m, id, 200, 40, HXM_RATIO(0.75));           /* bend it while it plays */
hxm_stop(m, id);                                       /* runs its release */
```

### Units

| | |
|---|---|
| volume | 0–511, `HXM_UNITY` = 256 |
| pan | −128 (left) … 127 (right) |
| pitch ratio | 2.14 fixed point, `HXM_RATIO(1.0)` = 0x4000. The resulting step is clamped under 4×. |
| sends | 0–15 to the echo and to the reverb. 15 = unity. |
| envelope times | codes 0–127. Envelopes update every 4 frames; code 127 is 65,536 updates (5.6 s at 46,875 Hz). |

### Streams

```c
int lane = hxm_stream_open(m, &(hxm_stream_desc){ .format = HXM_S16, .channels = 2, .rate = 44100,
                                                  .head = head, .head_frames = head_frames });
hxm_stream_write(m, lane, frames, n);       /* returns how many fit; hxm_stream_space says first */
hxm_stream_play(m, lane, HXM_UNITY, 0, 0, 0);
```

The head plays straight from your memory, so playback starts before the first ring write. Write the stream's frames from `head_frames` on. To loop a stream, write the loop into the ring; streams never loop themselves.

#### Several primed heads, for SD cards

An SD card can stall for tens of milliseconds on a seek. A stream can hold several resident heads, one at each place it may jump to (the start, the loop point, each section or cue). A jump plays the head from memory at once, while the producer seeks and refills the ring behind it:

```c
hxm_head cues[] = {                   /* frames copied from the file at load time */
    { intro,  24000, 0      },        /* data, frames, the stream frame data[0] is */
    { loop,   24000, 441000 },
    { boss,   24000, 1323000 },
};
int lane = hxm_stream_open(m, &(hxm_stream_desc){ .format = HXM_S16, .channels = 2, .rate = 44100,
                                                  .heads = cues, .nheads = 3 });
hxm_stream_play(m, lane, HXM_UNITY, 0, 0, 0);          /* starts on head 0 */

/* the producer thread */
for (;;) {
    if (want_section >= 0) { hxm_stream_jump(m, lane, want_section); want_section = -1; }
    uint32_t n = hxm_stream_space(m, lane);            /* 0 until the cut is made */
    if (n) {
        seek_file(hxm_stream_next_frame(m, lane));    /* the head's at + frames, after a jump */
        hxm_stream_write(m, lane, read_frames(n), n);
    }
    wait_a_bit();
}
```

- **The cut happens at the next render.** The voice keeps its interpolation taps, so it joins as smoothly as a loop. After a jump, playback position (`hxm_stream_position`) follows the file's own frame numbers.
- **Size each head to cover the worst stall plus the refill.** For example, 0.5 s is 22,050 frames, which is 88 KB at 16-bit stereo.
- **A head can be empty (`frames` 0) to save memory.** That jump then plays the cart's underrun behaviour (silence, holding its place) until the ring has data.
- `hxm_stream_jump` before `hxm_stream_play` picks the head the stream starts on.

### Threads

- Every call except `hxm_create`, `hxm_destroy` and `hxm_render` may come from any thread. Calls are queued and take effect at the start of the next `hxm_render`.
- `hxm_render` must run on one thread at a time.
- Each stream lane has one producer thread.
- `hxm_stream_pause()` fades a stream out in under a millisecond and holds its place; resuming fades it back in where it was. For seeking, jump to an empty head (`frames = 0`, `at` = where to go) and write from there.
- `hxm_frames()` counts frames rendered. It is the audio clock to sync video to. `hxm_out_delay()` is how many of those the device hasn't played yet, so the frame being heard now is about `hxm_frames(m) - hxm_out_delay(o)`.

### Bare metal

Nothing in `out/` is needed. Call `hxm_render(m, buf, frames)` from the sound device's buffer callback and convert the int16 stereo it produces if the device wants another format. Give `hxm_config.mem` an allocator (or build with `-DHXM_NO_MALLOC` and always pass one). All allocation happens in `hxm_create`.

## The output stage

For a game or an app, where the mix should stay clear and never clip. Make the mixer with `hxm_config.output_stage = 1`, tag each play with a bus, and set the stages:

```c
hxm_config c;
hxm_config_default(&c, rate);
c.output_stage = 1;
hxmix *m = hxm_create(&c);

hxm_play(m, line, &(hxm_play_opts){ .set = HXM_SET_BUS, .bus = HXM_BUS_VOICE });
hxm_output_set(m, &(hxm_output){ .level = { 256, 256, 200, 256 },   /* effects, voice, music, UI */
                                 .clarity_db = 9, .loudness = 1, .limiter = 1 });
```

- **Buses:** a play goes to effects unless it says otherwise; streams go to music; the echo and reverb returns go to effects. Each bus has a level (0�511, `HXM_UNITY` = 256).
- **Voice clarity** (`clarity_db`, 0�12): a band-pass at 2 kHz (Q 0.7) is taken away from the effects and music buses in proportion to how loud the voice bus is, down to `clarity_db` at full voice. Speech stays clear without everything else ducking: a 200 Hz tone under a voice drops under 2.5 dB while a 2 kHz one drops about 12.
- **Loudness equalization** (`loudness`): a gain on the whole mix toward -20 dBFS RMS, from -6 dB to +12 dB. It falls within tens of milliseconds and rises over seconds, its level follower rises in 50 ms (a loud start is caught at once) and falls over 400, and near-silence is left alone.
- **The limiter** (`limiter`): after the master, a peak over -0.8 dBFS turns the gain down at once and it recovers over about 40 ms; nothing reaches full scale.
- All fixed point, and safe in an interrupt like the rest of `hxm_render`. The band-pass's coefficients are worked out without libm, so `-DHXM_NO_MALLOC` builds still need no libc.

**Stopping early:** a stop applied in the same render as the play's start is lost (the start wins, as on the cart); stop a play once `hxm_frames` has moved since it began.

## WAV files

`src/hxm_wav.c` (optional) makes a sound from a WAV file's bytes, without copying them:

```c
#include "hxm_wav.h"
hxm_sound s;
if (hxm_wav(bytes, size, &s) == HXM_WAV_OK) sound = hxm_sound_add(m, &s);   /* bytes must stay valid */
```

It takes 8- and 16-bit PCM, mono or stereo, and IMA ADPCM (mono), at any rate. The first loop of a `smpl` chunk becomes the sound's loop (a play count of 0 loops until stopped). Anything else (float, 24-bit, stereo ADPCM, more than two channels) is refused with a reason from `hxm_wav_error`.

### Packing effects into IMA ADPCM

IMA ADPCM is here so sound effects can stay small in memory, about a quarter of 16-bit, and be decoded as they play. `hxm_ima_pack` packs a PCM sound (8/16-bit, mono or stereo mixed to mono), keeping its rate, loop and settings:

```c
size_t n = hxm_ima_size(s.frames, 0);              /* 0: 256-byte blocks, 505 samples each */
void *mem = malloc(n);
hxm_sound packed;
if (hxm_ima_pack(&s, 0, 1, mem, n, &packed) == 0) hxm_sound_add(m, &packed);
```

The encoder runs hxmix's own decoder as it goes, so what it chose is exactly what the mixer plays (`tests/ima.c` checks the mixer's output against a plain decoder written from the format, sample for sample). Each block's header restarts from the true sample, so nothing drifts.

| effort | how | speed here (48 kHz) | plucked tones | sweep | white noise |
|---|---|---|---|---|---|
| 0, fast | each code chosen looking a sample ahead | 37x real time | 29 dB | 24 dB | 16 dB |
| 1, best | each block searched for its least-error path, a trellis over the 89 step sizes | 2x real time | 33 dB | 25 dB | 16 dB |

FFmpeg's encoder on the same signal, decoded as hxmix decodes it, gets 22.6 dB in all (23.9 for ours), or 24.0 with its slow trellis search. Effort 0 is for packing at load time on a small board; effort 1 for tools. A decaying tonal effect packs to about 50 dB. No IMA encoder does well on white noise.

`tools/imapack` packs WAV files ahead of time and writes WAVs any player reads:

```
hxide build release -t imapack && dist/imapack/release/imapack boom.wav boom_ima.wav   # -f for fast, -b 512 for bigger blocks
```

hxmix decodes IMA ADPCM with the reference algorithm's shifts; FFmpeg's decoder computes each step exactly, so FFmpeg-made files play within 1% of full scale of how FFmpeg plays them.

## Outputs

| File | Platform | Status |
|---|---|---|
| `out/hxm_out_alsa.c` | Linux. Loads `libasound.so.2` at run time, so builds need no ALSA headers. `HXM_OUT_DEVICE` picks a device. | Opens and keeps pace through PipeWire (demo `--silent`: no device underruns) |
| `out/hxm_out_wasapi.c` | Windows shared-mode WASAPI, event-driven, at the device's own mix rate | Builds with MinGW-w64 (`hxide build -t demo-win`). Keeps pace under Wine (demo `--silent`: no underruns); not yet run on real Windows |
| `out/hxm_out_null.c` | No device: renders on a timer (POSIX) | Tested |

## Building and testing

None of this is needed to use the mixer. [hxide](https://github.com/MicrogarbageLabs/hxide) builds the
library, its tests, the demo and the tools from `hxmix.hxproj`. The tests are
[hxci](https://github.com/MicrogarbageLabs/hxci)'s (`hxtests.h`), which is a sibling checkout (`../hxci`).

```
hxide test release --all-targets   # every test: exact, basic, wav, ima (about 10 s)
hxide test san --all-targets       # the same under the address and undefined-behaviour sanitizers
tools/tsan.sh                      # basic's threaded tests under ThreadSanitizer
hxide build -t demo && dist/demo/debug/demo
tools/size.sh                      # the core's size, freestanding
```

| Target | Builds |
|---|---|
| `lib` (the default) | `libhxmix.a`, and the `basic`, `wav` and `ima` tests |
| `exact` | the `exact` tests, compiled as GNU C like the model they link |
| `demo`, `demo-null`, `demo-win` | `examples/demo` with ALSA, with no device, and for Windows (MinGW-w64) |
| `imapack`, `tables` | the tools: `tables` prints `src/hxmix_tables.inc` |
| `lib-win`, `out-alsa`, `out-null`, `out-wasapi`, `out-null-win`, `imapack-win` | the release packages' libraries and tool; `hxide dist` builds them into `dist/packages/` |

Each test runs in its own process, and `hxide test` shows each failed check with its place and message.
`HXMIX_WAVS="a.wav b.wav"` adds files of your own to the `wav` tests. For a comparison with FFmpeg's
IMA encoder, encode the WAV that `ima/signal_wav` writes (under `build/lib/<config>/hxci/ima/signal_wav/out/`)
and name the result in `HXMIX_IMA_FFMPEG`.

**`tests/exact.c`** links the cart's model (`tests/ref/mix_ref.c`) beside hxmix. It drives both with the same random input and compares every output frame, for three seeds of 3 million frames each (`seed_1` to `seed_3`):
- sounds: 8-bit, 16-bit and ADPCM, plain, looping and counted loops, with envelopes;
- plays with overrides, stops by play and by sound, steering and master moves;
- echo and reverb changes;
- a mono and a stereo stream fed in bursts that underrun.

The arithmetic was checked to matter by changing hxmix in small ways (an ADPCM loop restore, an echo feedback LSB, a reverb tank length, counted loops, envelope release, the pitch octave, the stream guard, a steer, the master ramp): each change fails the test within the first 310,000 frames.

**`tests/output.c`** measures the output stage from rendered sound: off by default (and the same as no stage with everything off), bus levels, voice clarity on a 2 kHz and a 200 Hz music tone, loudness equalization bringing a quiet mix up 12 dB and a loud one down 6, and three loud tones clipping without the limiter and never with it. `tests/exact.c` runs with the stage built in, unused, and stays bit-exact.

**`tests/basic.c`** covers what the model doesn't:
- stereo sounds, source rates and lane reuse;
- a producer, a player and the render thread at once;
- jumps between heads, warm and cold, with the producer handshake;
- a producer jumping at random from its own thread, checking that every break in the output lands exactly on a head's first frame and that the two channels never split.

## Differences from the cart

- Any output rate, voice count, sound count and lane count.
- Stereo sounds; a stereo play takes two voices.
- Several heads per stream, and jumps between them. The cart has one head per stream voice.
- 32-bit frame counters, so sounds and streams aren't limited to 2^19 frames.
- Steps from a source rate instead of raw 4.16 values (raw steps are still accepted).
- Envelope voices are updated in groups by `(voice / 4) % 4`, so each is updated every 4 frames at any voice count.
- Time constants count in frames: at 48 kHz an envelope or the master ramp runs 2.4% faster than on the cart, and the reverb's tank lengths are 2.4% shorter.

CC0. See `PROVENANCE.md`.
