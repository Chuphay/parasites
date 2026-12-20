# Chord mode for Parasites (Clouds)

The 4th playback mode of the Parasites firmware (the one that was *Spectral*,
`PLAYBACK_MODE_SPECTRAL`) is now a chord synth. It uses Emilie Gillet's Plaits
chord engine (ported into `clouds/dsp/chord_synth.h`), with a strum, a DJ
filter, an ensemble, and a delay that follows a clock patched into the input.
The other modes are stock Parasites, so Clouds still works as a reverb.

Repo: https://github.com/Chuphay/parasites, branch `chord-mode`.
Working copy: `~/parasites-stock`.

## Build

From `~/parasites-stock`. Always build clean. The last `make` line prints an
error from the old Python 2 `wav` step. That is expected. The second command
makes `build/clouds/clouds.wav`.

```
rm -rf build/clouds
mkdir -p build/clouds
make -f clouds/makefile \
  TOOLCHAIN_PATH="$(dirname "$(dirname "$(which arm-none-eabi-gcc)")")/" \
  CPPFLAGS="-fno-exceptions -fno-rtti -std=gnu++11 -Wno-narrowing -DCHORD_TEXTURE_MODE=1" \
  wav 2>&1 | tail -3
python stm_audio_bootloader/qpsk/encoder.py -t stm32f4 -s 48000 -b 12000 -c 6000 -p 256 build/clouds/clouds.bin
```

`-DCHORD_TEXTURE_MODE=1` is the default now, so it can be left out. Other
flags go in the same `CPPFLAGS` string (see "Build flags").

### Flash

Hold FREEZE while powering on, then play `build/clouds/clouds.wav` into IN L at
about 75% volume. It takes about 2 minutes and the module can't be used
meanwhile. To recover from a bad build, flash a known-good WAV the same way.

### Build workarounds (a fresh clone will not build without them)

These edits live inside the submodules, so `git status` shows "modified
content". They are not committed anywhere yet.

- `stmlib/makefile.inc`: `-Werror` removed.
- `stmlib/linker_scripts/stm32f4xx_flash_application_large.ld`: a `/DISCARD/`
  block added.
- `stm_audio_bootloader/qpsk/encoder.py` and `audio_stream_writer.py`: ported
  to Python 3.

To save them: `git -C stmlib diff > build-fixes/stmlib.patch`, and the same for
`stm_audio_bootloader`.

## Controls

The mode is the 4th one. Quality modes work the same, and the low-fi ones
(16 kHz, 8 bit) are fine.

| Control | What it does |
|---|---|
| POSITION | Wavetable. The first ~46% fades through drawbar organ registrations, the rest scans 15 Plaits wavetables. |
| SIZE | Chord: octave, fifth, sus4, minor, m7, m9, m11, 6/9, M9, M7, major. |
| DENSITY | Strum (below). |
| TEXTURE | DJ filter. Counter-clockwise = low-pass, noon = open, clockwise = high-pass. |
| PITCH + V/OCT | Root note. Pitch at noon is C3 (MIDI 48). |
| TRIG | Gate. It plays a full attack and release. Before the first trigger the chord drones. |
| FREEZE | Holds the drone (forces drone mode). |
| IN L or R | Clock. The strum steps and the delay time follow it. With no clock, 120 BPM is assumed. |
| BLEND, MIX page | Envelope: attack and release together (below). The real dry/wet is fixed at 100% wet. |
| BLEND, STEREO SPREAD page | Inversion: 8 steps, 2 octaves. While strumming it snaps to whole steps. |
| BLEND, FEEDBACK page | Delay amount. Fully counter-clockwise = off. Echo level and repeats grow together. |
| BLEND, REVERB page | The stock Clouds reverb, after the delay. |

Pan and chorus (the ensemble) have no knob. They are fixed at 2 o'clock
(`CHORD_FIXED_SPREAD`).

### Strum (DENSITY)

Positions are for a knob that goes from 7 o'clock to 5 o'clock.

- 7 to 7:30: no strum, all notes together.
- 7:30 to 9:45: guitar strum, 3 ms to 25 ms between the notes. Not tied to the clock.
- 10 o'clock to the far right: the time between the notes is a fraction of the
  clock gap. 8 steps, left to right: 1/4, 1/3, 1/2, 2/3, 1, 4/3, 2, 4 gaps.
  That is 4, 3 (triplets), 2, 1.5, 1, then 3/4, 1/2 and 1/4 notes per gap.
- The knob can be turned during a strum. The notes that have not played yet
  follow the new setting (a quick turn to a faster setting makes a flam).
- The ratios are the `kChordStrumRatios` table in `chord_synth.h`.

### Envelope (BLEND, MIX page)

Release (time constant) by knob position: 25 ms at 7 o'clock, 80 ms at 10,
120 ms at 11, 170 ms at noon, 0.7 s at 2, 1.5 s at 3, 2 s at 4, 2.5 s at 5.
Attack stays at 1 ms up to noon, then 6 ms at 2, 40 ms at 3, 0.25 s at 4, and
1.5 s at 5. The points are the tables in `chord_synth.h` (`kChordSizeAt`,
`kChordSizeRelease`, `kChordSizeAttack`). Between the points the curve is
exponential.

### Delay (BLEND, FEEDBACK page)

Time is `CHORD_DELAY_RATIO` times the clock gap: 3/4 by default (a dotted
note). It is a ping-pong, each repeat is darker, and a soft limit keeps a held
chord from overloading it. When the clock changes, the echo glides to the new
time over about 50 ms (a tape-like pitch bend). If the delay would not fit in
memory (a very slow clock), the time is halved until it does. The memory is
about 2 s at 16 kHz and 1 s at 32 kHz.

## Build flags

Set on the `CPPFLAGS` line, like `-DCHORD_DELAY_RATIO=1.0f`. The defaults are
the ones used for the reference build.

| Flag | Default | Meaning |
|---|---|---|
| `CHORD_TEXTURE_MODE` | 1 | 1 = strum. 0 = no strum, one global envelope. 2 = low-pass gate (not maintained, last checked at Step 22; the DJ filter replaced it). |
| `CHORD_SIZE_CURVE` | 1 | Envelope curve. 1 = pad curve, 0 = the first (glitchy) curve. |
| `CHORD_FIXED_SPREAD` | 0.7f | Pan + chorus amount, 0 to 1. 0 = no pan and no chorus. |
| `CHORD_DELAY_RATIO` | 0.75f | Delay time as a fraction of the clock gap. 1.0f = on the clock, which may track learned rhythms better. 0.5f = half. |
| `CHORD_DELAY_PING_PONG` | 1 | 0 = each side echoes itself. |
| `CHORD_CLOCK_FOLLOW` | 1 | 0 = the strum and delay ignore the input and use 120 BPM. |
| `CHORD_OUTPUT_GAIN` | 1.25f | Output level. 1.4f distorted a little with the full chorus. |
| `CHORD_ROOT_NOTE` | 48.0f | MIDI note of the root with PITCH at noon. |

The knob assignment (which control does what) is in one block in
`clouds/dsp/granular_processor.cc`, in the `PLAYBACK_MODE_SPECTRAL` case of
`Process()`. To move a control, change which `parameters_` field a setter reads.

## How the clock works

`chord_clock.h` finds rising edges on the input (a fast rise in level within a
few samples, so it ignores DC and AC-coupling droop), then measures the period
as Peaks' tap LFO does: short gaps are averaged, longer gaps go through stmlib's
`PatternPredictor`. That is why a swung clock is tracked. In simulation it got
290 of 290 cases right (40 to 240 BPM, short and long gates, noise, hum). It
stops being valid when the clock stops.

## Technical notes

- `block_mem` is 114688 bytes (stock is 118784). Do not shrink it further:
  the stereo workspace needs at least 49152 bytes beyond the 65408-byte CCM
  buffer.
- The chord engine runs from the audio ISR in `Process()`, in blocks of 16
  samples. Stack headroom is small (about 1.6 KB), and there is no
  double-precision math.
- The delay lives in the two sample buffers, which chord mode does not use. The
  old `phase_vocoder_.Init(buffer, ...)` call is kept, because removing it
  crashed the mode (the cause was never found). The delay is initialised after
  it and overwrites that memory. The phase vocoder never runs in chord mode.
- Plaits code is MIT licensed (Emilie Gillet). The notices are at the top of
  `chord_synth.h`.
- The final `SoftConvert` in Clouds halves the level and soft-limits it. The
  wet signal is also lowered by the dry/wet crossfade, which is why the mix is
  forced to 100% wet.

## Not verified on the module

- `CHORD_TEXTURE_MODE=0` and `=2` since the later steps.
- CPU headroom (estimated, not measured).

## Ideas that were parked

- Time knob for the delay using the 16-ratio Parasites table (it needs a free knob).
- Other Plaits engines (FM, and so on) or Warps in the free modes.
- The 17-chord Plaits table (`JON_CHORDS`). 11 chords were enough.
- Daisy Seed reverb and delay.

### Applying the build workarounds on a fresh clone

After `git clone --recursive`, from the repo root:

```
git -C stmlib apply ../build-fixes/stmlib.patch
git -C stm_audio_bootloader apply ../build-fixes/stm_audio_bootloader.patch
```
