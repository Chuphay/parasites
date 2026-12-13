// Chord synth mode for Clouds Parasites (work in progress).
//
// Ported from the Plaits chord engine by Emilie Gillet (MIT licence):
//   plaits/dsp/chords/chord_bank.{h,cc}
//   plaits/dsp/engine/chord_engine.cc (divide-down half only; no wavetable yet)
//   plaits/dsp/oscillator/string_synth_oscillator.h
//
// Differences from Plaits:
//  - sample rate is a parameter (Clouds runs at 32 kHz, Plaits at 48 kHz);
//  - no BufferAllocator: tables are plain member arrays;
//  - ratios use ChordExp2 (no libm: see its comment);
//  - an envelope (AR / ASR) and a drone / triggered switch are added, because
//    Plaits' chord engine has no envelope of its own;
//  - set_root() is the pitch of the lowest chord note at inversion 0 (Plaits
//    sounds its chords two octaves below its note parameter).

#ifndef CLOUDS_DSP_CHORD_SYNTH_H_
#define CLOUDS_DSP_CHORD_SYNTH_H_

#include <stdint.h>

#include "stmlib/stmlib.h"
#include "clouds/dsp/frame.h"
#include "stmlib/dsp/parameter_interpolator.h"

namespace clouds {

const int kChordNumNotes = 4;
const int kChordNumVoices = kChordNumNotes + 1;
const int kChordNumChords = 11;
const int kChordNumHarmonics = 3;
const int kChordMaxBlock = 16;
const float kChordInversionSteps = 8.0f;

// 2^x without libm. This firmware's linker script parks libm in an unloaded
// RAM section, so any call to powf/expf/... jumps into empty memory and the
// module crashes. Accurate to ~2e-5 relative (0.03 cents), for |x| < 100.
inline float ChordExp2(float x) {
  if (x < -100.0f) x = -100.0f;
  if (x > 100.0f) x = 100.0f;
  int i = static_cast<int>(x);
  float f = x - static_cast<float>(i);
  if (f < 0.0f) { f += 1.0f; --i; }
  float p = 1.0f + f * (0.69314718f + f * (0.24022651f + f * (
      0.05550411f + f * (0.00961813f + f * (0.00133336f + f * 0.00015404f)))));
  union { uint32_t u; float f; } scale;
  scale.u = static_cast<uint32_t>(i + 127) << 23;
  return p * scale.f;
}

// MIDI note sounded by the chord root when PITCH is at noon and V/OCT is 0 V.
const float kChordRootNote = 48.0f;  // C3

// ---------------------------------------------------------------------------
// Two small helpers copied from newer versions of stmlib (polyblep.h and
// HysteresisQuantizer2), because the stmlib pinned by this repository predates
// them. Both are MIT licensed, Emilie Gillet.
// ---------------------------------------------------------------------------
inline float ChordThisBlepSample(float t) {
  return 0.5f * t * t;
}

inline float ChordNextBlepSample(float t) {
  t = 1.0f - t;
  return -0.5f * t * t;
}

class ChordQuantizer {
 public:
  ChordQuantizer() { }
  ~ChordQuantizer() { }

  void Init(int num_steps, float hysteresis) {
    num_steps_ = num_steps;
    hysteresis_ = hysteresis;
    quantized_value_ = 0;
  }

  inline int Process(float value) {
    value *= static_cast<float>(num_steps_);
    value -= 0.5f;
    float hysteresis_sign = value > static_cast<float>(quantized_value_)
        ? -1.0f : +1.0f;
    int q = static_cast<int>(value + hysteresis_sign * hysteresis_ + 0.5f);
    CONSTRAIN(q, 0, num_steps_ - 1);
    quantized_value_ = q;
    return q;
  }

  inline int quantized_value() const { return quantized_value_; }

 private:
  int num_steps_;
  float hysteresis_;
  int quantized_value_;
  DISALLOW_COPY_AND_ASSIGN(ChordQuantizer);
};

// ---------------------------------------------------------------------------
// Divide-down string-machine oscillator (from Plaits, unchanged apart from
// namespace).
// ---------------------------------------------------------------------------
class ChordOscillator {
 public:
  ChordOscillator() { }
  ~ChordOscillator() { }

  inline void Init() {
    phase_ = 0.0f;
    next_sample_ = 0.0f;
    segment_ = 0;
    frequency_ = 0.001f;
    saw_8_gain_ = 0.0f;
    saw_4_gain_ = 0.0f;
    saw_2_gain_ = 0.0f;
    saw_1_gain_ = 0.0f;
  }

  inline void Render(
      float frequency,
      const float* unshifted_registration,
      float gain,
      float* out,
      size_t size) {
    frequency *= 8.0f;

    // Very high frequencies are played as higher harmonics of a lower wave.
    size_t shift = 0;
    while (frequency > 0.5f) {
      shift += 2;
      frequency *= 0.5f;
    }
    if (shift >= 8) {
      return;
    }

    float registration[7];
    for (size_t k = 0; k < 7; ++k) {
      registration[k] = k < shift ? 0.0f : unshifted_registration[k - shift];
    }

    stmlib::ParameterInterpolator fm(&frequency_, frequency, size);
    stmlib::ParameterInterpolator saw_8_gain_modulation(
        &saw_8_gain_,
        (registration[0] + 2.0f * registration[1]) * gain,
        size);
    stmlib::ParameterInterpolator saw_4_gain_modulation(
        &saw_4_gain_,
        (registration[2] - registration[1] + 2.0f * registration[3]) * gain,
        size);
    stmlib::ParameterInterpolator saw_2_gain_modulation(
        &saw_2_gain_,
        (registration[4] - registration[3] + 2.0f * registration[5]) * gain,
        size);
    stmlib::ParameterInterpolator saw_1_gain_modulation(
        &saw_1_gain_,
        (registration[6] - registration[5]) * gain,
        size);

    float phase = phase_;
    float next_sample = next_sample_;
    int segment = segment_;
    while (size--) {
      float this_sample = next_sample;
      next_sample = 0.0f;

      const float f = fm.Next();
      const float saw_8_gain = saw_8_gain_modulation.Next();
      const float saw_4_gain = saw_4_gain_modulation.Next();
      const float saw_2_gain = saw_2_gain_modulation.Next();
      const float saw_1_gain = saw_1_gain_modulation.Next();

      phase += f;
      int next_segment = static_cast<int>(phase);
      if (next_segment != segment) {
        float discontinuity = 0.0f;
        if (next_segment == 8) {
          phase -= 8.0f;
          next_segment -= 8;
          discontinuity -= saw_8_gain;
        }
        if ((next_segment & 3) == 0) {
          discontinuity -= saw_4_gain;
        }
        if ((next_segment & 1) == 0) {
          discontinuity -= saw_2_gain;
        }
        discontinuity -= saw_1_gain;
        if (discontinuity != 0.0f) {
          float fraction = phase - static_cast<float>(next_segment);
          float t = fraction / f;
          this_sample += ChordThisBlepSample(t) * discontinuity;
          next_sample += ChordNextBlepSample(t) * discontinuity;
        }
      }
      segment = next_segment;

      next_sample += (phase - 4.0f) * saw_8_gain * 0.125f;
      next_sample += (phase - float(segment & 4) - 2.0f) * saw_4_gain * 0.25f;
      next_sample += (phase - float(segment & 6) - 1.0f) * saw_2_gain * 0.5f;
      next_sample += (phase - float(segment & 7) - 0.5f) * saw_1_gain;
      *out++ += 2.0f * this_sample;
    }
    next_sample_ = next_sample;
    phase_ = phase;
    segment_ = segment;
  }

 private:
  float phase_;
  float next_sample_;
  int segment_;
  float frequency_;
  float saw_8_gain_;
  float saw_4_gain_;
  float saw_2_gain_;
  float saw_1_gain_;

  DISALLOW_COPY_AND_ASSIGN(ChordOscillator);
};

// ---------------------------------------------------------------------------
// Chord table and inversions (from Plaits ChordBank).
// ---------------------------------------------------------------------------
class ChordTable {
 public:
  ChordTable() { }
  ~ChordTable() { }

  void Init() {
    // Same 11 chords as Plaits, in semitones above the root. Replace or extend
    // freely (microtones work too). 0.01 / 7.01 / 11.99 / 12.00 are the
    // Plaits trick for octave-doubled shapes.
    static const float kChordShapes[kChordNumChords][kChordNumNotes] = {
  { 0.00f, 0.01f, 11.99f, 12.00f },  // OCT
  { 0.00f, 7.00f,  7.01f, 12.00f },  // 5
  { 0.00f, 5.00f,  7.00f, 12.00f },  // sus4
  { 0.00f, 3.00f,  7.00f, 12.00f },  // m
  { 0.00f, 3.00f,  7.00f, 10.00f },  // m7
  { 0.00f, 3.00f, 10.00f, 14.00f },  // m9
  { 0.00f, 3.00f, 10.00f, 17.00f },  // m11
  { 0.00f, 2.00f,  9.00f, 16.00f },  // 69
  { 0.00f, 4.00f, 11.00f, 14.00f },  // M9
  { 0.00f, 4.00f,  7.00f, 11.00f },  // M7
  { 0.00f, 4.00f,  7.00f, 12.00f },  // M
};
    chord_index_quantizer_.Init(kChordNumChords, 0.075f);
    for (int i = 0; i < kChordNumChords; ++i) {
      for (int j = 0; j < kChordNumNotes; ++j) {
        ratios_[i][j] = ChordExp2(kChordShapes[i][j] * (1.0f / 12.0f));
      }
    }
  }

  // Returns a bit mask of the voices that go to the "aux" (right) output.
  int ComputeInversion(float inversion, float* ratios, float* amplitudes) {
    const float* base_ratio = ratios_[chord_index()];
    inversion = inversion * float(kChordNumNotes * kChordNumVoices);
    int inversion_integral = static_cast<int>(inversion);
    float inversion_fractional = inversion - float(inversion_integral);

    int num_rotations = inversion_integral / kChordNumNotes;
    int rotated_note = inversion_integral % kChordNumNotes;
    const float kBaseGain = 0.25f;
    int mask = 0;

    for (int i = 0; i < kChordNumNotes; ++i) {
      float transposition = 0.25f * static_cast<float>(
          1 << ((kChordNumNotes - 1 + inversion_integral - i) / kChordNumNotes));
      int target_voice =
          (i - num_rotations + kChordNumVoices) % kChordNumVoices;
      int previous_voice =
          (target_voice - 1 + kChordNumVoices) % kChordNumVoices;

      if (i == rotated_note) {
        ratios[target_voice] = base_ratio[i] * transposition;
        ratios[previous_voice] = ratios[target_voice] * 2.0f;
        amplitudes[previous_voice] = kBaseGain * inversion_fractional;
        amplitudes[target_voice] = kBaseGain * (1.0f - inversion_fractional);
      } else if (i < rotated_note) {
        ratios[previous_voice] = base_ratio[i] * transposition;
        amplitudes[previous_voice] = kBaseGain;
      } else {
        ratios[target_voice] = base_ratio[i] * transposition;
        amplitudes[target_voice] = kBaseGain;
      }

      if (i == 0) {
        if (i >= rotated_note) mask |= 1 << target_voice;
        if (i <= rotated_note) mask |= 1 << previous_voice;
      }
    }
    return mask;
  }

  inline void set_chord(float parameter) {
    chord_index_quantizer_.Process(parameter * 1.02f);
  }
  inline int chord_index() const {
    return chord_index_quantizer_.quantized_value();
  }

 private:
  ChordQuantizer chord_index_quantizer_;
  float ratios_[kChordNumChords][kChordNumNotes];

  DISALLOW_COPY_AND_ASSIGN(ChordTable);
};


// ---------------------------------------------------------------------------
// The mode itself.
// ---------------------------------------------------------------------------
class ChordSynth {
 public:
  ChordSynth() { }
  ~ChordSynth() { }

  void Init(float sample_rate) {
    sample_rate_ = sample_rate;
    for (int i = 0; i < kChordNumVoices; ++i) voice_[i].Init();
    chords_.Init();
    root_hz_ = 65.406f;
    inversion_ = 0.0f;
    registration_ = 3.0f / 7.0f;  // "Full saw" until DENSITY takes it over.
    attack_ = 0.1f;
    release_ = 0.3f;
    env_ = 0.0f;
    stage_attacking_ = false;
    gate_ = false;
    previous_gate_ = false;
    seen_trigger_ = false;
    drone_hold_ = false;
    width_ = 0.0f;
  }

  // Root as a MIDI note number (float, so V/OCT can be fractional).
  void set_root(float midi_note) {
    root_hz_ = 440.0f * ChordExp2((midi_note - 69.0f) * (1.0f / 12.0f));
  }
  void set_chord(float x) { chords_.set_chord(x); }
  void set_width(float x) { width_ = Clip(x); }
  // The inversion knob (0..1) spans kChordInversionSteps inversion steps.
  // One step moves the lowest note of the chord up an octave, so 4 steps move
  // the whole chord up one octave. Plaits goes all the way to 20 steps (5
  // octaves), which is far too high for Clouds' 32 kHz; 8 steps = 2 octaves.
  void set_inversion(float x) {
    inversion_ = Clip(x) * (kChordInversionSteps /
                            float(kChordNumNotes * kChordNumVoices));
  }
  void set_registration(float x) { registration_ = Clip(x); }
  // 0..1 knob values, mapped to 1 ms .. ~4 s.
  void set_attack(float x) { attack_ = Clip(x); }
  void set_release(float x) { release_ = Clip(x); }

  // Gate level of the TRIG jack, once per block.
  void set_gate(bool gate) { gate_ = gate; }

  // Drone / triggered. Automatic: drone until the first gate edge is seen,
  // then triggered. set_drone_hold(true) (the FREEZE button / jack) forces
  // drone; releasing it goes back to the automatic behaviour.
  void set_drone_hold(bool hold) { drone_hold_ = hold; }
  bool drone() const { return drone_hold_ || !seen_trigger_; }

  // Renders `size` frames (size <= kChordMaxBlock) to left / right.
  void Render(float* left, float* right, size_t size) {
    if (size > kChordMaxBlock) size = kChordMaxBlock;
    if (gate_ && !previous_gate_) {
      seen_trigger_ = true;
      stage_attacking_ = true;
    }
    previous_gate_ = gate_;

    float out[kChordMaxBlock];
    float aux[kChordMaxBlock];
    for (size_t k = 0; k < size; ++k) { out[k] = 0.0f; aux[k] = 0.0f; }

    float harmonics[kChordNumHarmonics * 2 + 2];
    ComputeRegistration(registration_, harmonics);
    harmonics[kChordNumHarmonics * 2] = 0.0f;

    float ratios[kChordNumVoices];
    float note_amplitudes[kChordNumVoices];
    int aux_mask = chords_.ComputeInversion(inversion_, ratios, note_amplitudes);

    // Plaits detunes slightly flat; keep that. The factor 4 undoes Plaits'
    // two-octave drop so that set_root() is the actual root.
    const float f0 = root_hz_ / sample_rate_ * 0.998f * 4.0f;
    for (int note = 0; note < kChordNumVoices; ++note) {
      // Alternate voices between the two channels, as Plaits' string machine
      // does, so that the chord can be spread over the stereo field.
      (void)aux_mask;
      float* destination = (note & 1) ? aux : out;
      float note_f0 = f0 * ratios[note];
      // Fold notes that would be too high down by octaves, so that high
      // inversions (and high roots) wrap around instead of fading to silence.
      // 0.09 = about 2.9 kHz at 32 kHz.
      while (note_f0 > 0.09f) note_f0 *= 0.5f;
      float gain = 4.0f - note_f0 * 32.0f;  // fade out near Nyquist
      if (gain < 0.0f) gain = 0.0f;
      if (gain > 1.0f) gain = 1.0f;
      if (gain > 0.0f) {
        voice_[note].Render(
            note_f0, harmonics, note_amplitudes[note] * gain, destination, size);
      }
    }

    // Envelope, per sample. Drone: fades in once and stays. Triggered: a
    // gate edge starts the attack; it always runs to full level (so a short
    // trigger gives a full AR), then holds while the gate is high and
    // releases when it goes low.
    const bool is_drone = drone();
    const float a_coef = Coefficient(attack_);
    const float r_coef = Coefficient(release_);
    for (size_t i = 0; i < size; ++i) {
      if (is_drone) {
        env_ += 0.002f * (1.0f - env_);  // short fade-in, no click
        stage_attacking_ = false;
      } else if (stage_attacking_) {
        env_ += a_coef * (1.1f - env_);  // overshoot target so it arrives
        if (env_ >= 1.0f) {
          env_ = 1.0f;
          stage_attacking_ = false;
        }
      } else if (!gate_) {
        env_ += r_coef * (0.0f - env_);
      }  // else: gate held, sustain at current level
      // width_ = 0: both channels carry the whole chord. width_ = 1: the even
      // voices are hard left and the odd voices hard right.
      float l = out[i] + (1.0f - width_) * aux[i];
      float r = aux[i] + (1.0f - width_) * out[i];
      left[i] = l * env_;
      right[i] = r * env_;
    }
  }

 private:
  static float Clip(float x) { return x < 0.0f ? 0.0f : (x > 1.0f ? 1.0f : x); }

  // 0..1 -> time constant 1 ms .. 4 s (exponential), as a per-sample one-pole
  // coefficient.
  float Coefficient(float x) const {
    // 4000^x = 2^(x * log2(4000)).
    float seconds = 0.001f * ChordExp2(x * 11.965784f);
    // 1 - exp(-t) for small t (t <= 0.0625 here); series is exact to ~1e-6.
    float t = 1.0f / (seconds * sample_rate_);
    if (t > 0.5f) t = 0.5f;
    return t * (1.0f - t * (0.5f - t * (1.0f / 6.0f - t * (1.0f / 24.0f))));
  }

  static const int kRegistrationTableSize = 8;
  void ComputeRegistration(float registration, float* amplitudes) {
    static const float table[kRegistrationTableSize][kChordNumHarmonics * 2] = {
      { 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f },      // Square
      { 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f },      // Saw
      { 0.5f, 0.0f, 0.5f, 0.0f, 0.0f, 0.0f },      // Saw + saw
      { 0.33f, 0.0f, 0.33f, 0.0f, 0.33f, 0.0f },   // Full saw
      { 0.33f, 0.0f, 0.0f, 0.33f, 0.0f, 0.33f },   // Saw + square hybrid
      { 0.5f, 0.0f, 0.0f, 0.0f, 0.0f, 0.5f },      // Saw + high square
      { 0.0f, 0.5f, 0.0f, 0.0f, 0.0f, 0.5f },      // Square + high square
      { 0.0f, 0.1f, 0.1f, 0.0f, 0.2f, 0.6f },      // Saw+square + high
    };
    float r = registration * (kRegistrationTableSize - 1.001f);
    int integral = static_cast<int>(r);
    float fractional = r - float(integral);
    for (int i = 0; i < kChordNumHarmonics * 2; ++i) {
      float a = table[integral][i];
      float b = table[integral + 1][i];
      amplitudes[i] = a + (b - a) * fractional;
    }
  }

  float sample_rate_;
  ChordOscillator voice_[kChordNumVoices];
  ChordTable chords_;

  float root_hz_;
  float inversion_;
  float registration_;
  float attack_;
  float release_;
  float env_;
  bool stage_attacking_;
  bool gate_;
  bool previous_gate_;
  bool seen_trigger_;
  bool drone_hold_;
  float width_;

  DISALLOW_COPY_AND_ASSIGN(ChordSynth);
};


// ---------------------------------------------------------------------------
// Ensemble (stereo chorus), ported from Plaits' plaits/dsp/fx/ensemble.h,
// Copyright 2014 Emilie Gillet, MIT licensed (Permission is hereby granted,
// free of charge, to any person obtaining a copy of this software and
// associated documentation files, to deal in the Software without
// restriction; the above copyright notice and this permission notice shall be
// included in all copies or substantial portions of the Software. THE
// SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND.)
//
// Differences from the original: it does not use Plaits' FxEngine (the two
// 511-sample delay lines in one 1024-float ring are written out by hand), the
// sine LFO is a small polynomial instead of Plaits' lookup table, and the LFO
// rates and delay times are rescaled from Plaits' 48 kHz to the sample rate it
// is initialised with, so that it sounds the same in Hz and milliseconds.
// ---------------------------------------------------------------------------
class ChordEnsemble {
 public:
  ChordEnsemble() { }
  ~ChordEnsemble() { }

  // buffer: 1024 floats. May be NULL (the effect then passes audio through).
  void Init(float* buffer, float sample_rate) {
    buffer_ = buffer;
    write_ptr_ = 0;
    phase_1_ = 0;
    phase_2_ = 0;
    amount_ = 0.0f;
    depth_ = 0.0f;
    if (buffer_) {
      for (int i = 0; i < 1024; ++i) buffer_[i] = 0.0f;
    }
    scale_ = sample_rate / 48000.0f;
    phase_increment_1_ = static_cast<uint32_t>(67289.0f / scale_);   // 0.75 Hz
    phase_increment_2_ = static_cast<uint32_t>(589980.0f / scale_);  // 6.57 Hz
  }

  void set_amount(float amount) { amount_ = amount; }
  void set_depth(float depth) { depth_ = depth; }

  void Process(FloatFrame* io, size_t size) {
    if (!buffer_) return;
    const uint32_t kMask = 1023;
    const uint32_t kBaseL = 0;
    const uint32_t kBaseR = 512;
    const uint32_t one_third = 1417339207UL;
    const uint32_t two_third = 2834678415UL;
    const float dry_amount = 1.0f - amount_ * 0.5f;
    // Max deviation 176 samples at 48 kHz.
    const float a = depth_ * 160.0f * scale_;
    const float b = depth_ * 16.0f * scale_;
    const float offset = 192.0f * scale_;

    for (size_t n = 0; n < size; ++n) {
      write_ptr_ = (write_ptr_ + kMask) & kMask;  // decrement, wrapping

      phase_1_ += phase_increment_1_;
      phase_2_ += phase_increment_2_;
      const float slow_0 = Sine(phase_1_);
      const float slow_120 = Sine(phase_1_ + one_third);
      const float slow_240 = Sine(phase_1_ + two_third);
      const float fast_0 = Sine(phase_2_);
      const float fast_120 = Sine(phase_2_ + one_third);
      const float fast_240 = Sine(phase_2_ + two_third);
      const float mod_1 = slow_0 * a + fast_0 * b + offset;
      const float mod_2 = slow_120 * a + fast_120 * b + offset;
      const float mod_3 = slow_240 * a + fast_240 * b + offset;

      buffer_[(write_ptr_ + kBaseL) & kMask] = io[n].l;
      buffer_[(write_ptr_ + kBaseR) & kMask] = io[n].r;

      float wet = 0.33f * (Tap(kBaseL, mod_1) + Tap(kBaseL, mod_2) +
                           Tap(kBaseR, mod_3));
      const float left = wet * amount_ + io[n].l * dry_amount;
      wet = 0.33f * (Tap(kBaseR, mod_1) + Tap(kBaseR, mod_2) +
                     Tap(kBaseL, mod_3));
      const float right = wet * amount_ + io[n].r * dry_amount;
      io[n].l = left;
      io[n].r = right;
    }
  }

 private:
  // Linear-interpolated read, `delay` samples behind the write head.
  inline float Tap(uint32_t base, float delay) const {
    const uint32_t kMask = 1023;
    const int32_t i = static_cast<int32_t>(delay);
    const float f = delay - static_cast<float>(i);
    const float x = buffer_[(write_ptr_ + base + i) & kMask];
    const float y = buffer_[(write_ptr_ + base + i + 1) & kMask];
    return x + (y - x) * f;
  }

  // sin(2 pi phase) with a parabolic approximation (about 0.1% error).
  static inline float Sine(uint32_t phase) {
    float t = static_cast<float>(phase >> 8) * (2.0f / 16777216.0f);  // 0..2
    float sign = 1.0f;
    if (t >= 1.0f) { t -= 1.0f; sign = -1.0f; }
    float y = 4.0f * t * (1.0f - t);
    y = y * (0.775f + 0.225f * y);
    return sign * y;
  }

  float* buffer_;
  uint32_t write_ptr_;
  uint32_t phase_1_;
  uint32_t phase_2_;
  uint32_t phase_increment_1_;
  uint32_t phase_increment_2_;
  float scale_;
  float amount_;
  float depth_;

  DISALLOW_COPY_AND_ASSIGN(ChordEnsemble);
};

}  // namespace clouds

#endif  // CLOUDS_DSP_CHORD_SYNTH_H_
