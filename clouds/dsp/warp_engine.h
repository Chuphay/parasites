// Warp mode: the cross-modulation core of Mutable Instruments Warps, ported to
// run inside Clouds. The oscillator, the input stage and the cross-modulation
// algorithms are Warps'; the oversampling filters are redesigned for Clouds'
// sample rates (see gen_warp_tables.py).
//
// Copyright 2014 Emilie Gillet (Warps). Same MIT-style license as the rest of
// the firmware.
//
// Build flags:
//   WARP_OVERSAMPLE    1, 2, 4 or 6. How much the cross-modulation algorithms
//                      are oversampled (less aliasing, more CPU). Default 2.
//                      (1 and 4 were compared by ear and could not be told apart.)
//   WARP_INPUT_DRIVE   drive of the input stage (0..1). Default 0.7.
//   WARP_CARRIER_GAIN  level of the internal oscillator. Default 0.5.
//   WARP_FM_GAIN       level of the FM oscillator. Default 0.8.
//   WARP_FM_DEPTH      FM depth of the sine at full timbre (x 0.5 cycle of
//                      phase per unit of input). Default 4.
//   WARP_OUTPUT_GAIN   level of the output. Default 1.0.

#ifndef CLOUDS_DSP_WARP_ENGINE_H_
#define CLOUDS_DSP_WARP_ENGINE_H_

#include <algorithm>
#include <cmath>

#include "stmlib/stmlib.h"
#include "stmlib/dsp/dsp.h"
#include "stmlib/dsp/parameter_interpolator.h"

#include "clouds/dsp/frame.h"
#include "clouds/dsp/warp_tables.h"
#include "clouds/resources.h"

#ifndef WARP_OVERSAMPLE
#define WARP_OVERSAMPLE 2
#endif
#ifndef WARP_INPUT_DRIVE
#define WARP_INPUT_DRIVE 0.7f
#endif
#ifndef WARP_CARRIER_GAIN
#define WARP_CARRIER_GAIN 0.5f
#endif
#ifndef WARP_FM_GAIN
#define WARP_FM_GAIN 0.8f
#endif
#ifndef WARP_FM_DEPTH
#define WARP_FM_DEPTH 4.0f
#endif
#ifndef WARP_OUTPUT_GAIN
#define WARP_OUTPUT_GAIN 1.0f
#endif

namespace clouds {

// The ALGORITHM knob: cross-modulation up to kWarpFmStart, then a short blend
// (kWarpFmBlend), then FM.
const float kWarpFmStart = 0.86f;
const float kWarpFmBlend = 0.06f;

enum WarpShape {
  WARP_SHAPE_OFF,       // No carrier: the input goes through on its own.
  WARP_SHAPE_SINE,
  WARP_SHAPE_TRIANGLE,
  WARP_SHAPE_SAW,
  WARP_SHAPE_LAST
};

// FIR sample-rate converter, polyphase, for an integer ratio.
template<int ratio>
class WarpUpsampler {
 public:
  enum { kHistory = kWarpSrcTaps / ratio };
  void Init() { for (int i = 0; i < kHistory; ++i) history_[i] = 0.0f; }
  void Process(const float* in, float* out, size_t size) {
    const float* h = ratio == 2 ? warp_src_up_2
                   : ratio == 4 ? warp_src_up_4 : warp_src_up_6;
    float* x = work_;
    for (int i = 0; i < kHistory; ++i) x[i] = history_[i];
    for (size_t i = 0; i < size; ++i) x[kHistory + i] = in[i];
    for (size_t n = 0; n < size; ++n) {
      const float* newest = &x[kHistory + n];
      for (int p = 0; p < ratio; ++p) {
        float acc = 0.0f;
        for (int k = 0; k < kHistory; ++k) {
          acc += h[p + k * ratio] * newest[-k];
        }
        out[n * ratio + p] = acc;
      }
    }
    for (int i = 0; i < kHistory; ++i) history_[i] = x[size + i];
  }
 private:
  float history_[kHistory];
  float work_[kHistory + 32];
};

template<int ratio>
class WarpDownsampler {
 public:
  enum { kHistory = kWarpSrcTaps - 1 };
  void Init() { for (int i = 0; i < kHistory; ++i) history_[i] = 0.0f; }
  // size: number of output samples. in: size * ratio samples.
  void Process(const float* in, float* out, size_t size) {
    const float* h = ratio == 2 ? warp_src_down_2
                   : ratio == 4 ? warp_src_down_4 : warp_src_down_6;
    float* x = work_;
    for (int i = 0; i < kHistory; ++i) x[i] = history_[i];
    for (size_t i = 0; i < size * ratio; ++i) x[kHistory + i] = in[i];
    for (size_t n = 0; n < size; ++n) {
      const float* newest = &x[kHistory + n * ratio + (ratio - 1)];
      float acc = 0.0f;
      for (int k = 0; k < kWarpSrcTaps; ++k) acc += h[k] * newest[-k];
      out[n] = acc;
    }
    for (int i = 0; i < kHistory; ++i) history_[i] = x[size * ratio + i];
  }
 private:
  float history_[kHistory];
  float work_[kHistory + 32 * ratio];
};

// Noise gate, drive and soft clipping of an input (Warps' SaturatingAmplifier).
class WarpInputStage {
 public:
  void Init() { level_ = 0.0f; pre_gain_ = 0.0f; post_gain_ = 1.0f; }
  void Process(float drive, const float* in, size_t stride, float* out,
               size_t size) {
    float level = level_;
    for (size_t i = 0; i < size; ++i) {
      float s = in[i * stride];
      float error = s * s - level;
      level += error * (error > 0.0f ? 0.1f : 0.0001f);
      s *= level <= 0.0001f ? (1.0f / 0.0001f) * level : 1.0f;
      out[i] = s;
    }
    level_ = level;
    float drive_2 = drive * drive;
    float pre_gain_a = drive * 0.5f;
    float pre_gain_b = drive_2 * drive_2 * drive * 24.0f;
    float pre_gain = pre_gain_a + (pre_gain_b - pre_gain_a) * drive_2;
    float drive_squished = drive * (2.0f - drive);
    float post_gain = 1.0f / stmlib::SoftClip(
        0.33f + drive_squished * (pre_gain - 0.33f));
    stmlib::ParameterInterpolator pre_gain_modulation(
        &pre_gain_, pre_gain, size);
    stmlib::ParameterInterpolator post_gain_modulation(
        &post_gain_, post_gain, size);
    for (size_t i = 0; i < size; ++i) {
      out[i] = stmlib::SoftClip(pre_gain_modulation.Next() * out[i]) *
          post_gain_modulation.Next();
    }
  }
 private:
  float level_;
  float pre_gain_;
  float post_gain_;
};

// Internal oscillator: sine, triangle and saw (Warps' Oscillator).
class WarpOscillator {
 public:
  void Init() {
    phase_ = 0.0f; phase_increment_ = 0.001f; next_sample_ = 0.0f;
    lp_state_ = 0.0f; hp_state_ = 0.0f; high_ = false;
  }

  void Render(WarpShape shape, float note, float rate_scale,
              const float* modulation, float* out, size_t size) {
    // The tables are made for 96 kHz.
    float increment = Increment(note) * rate_scale;
    if (increment > 0.45f) increment = 0.45f;
    if (shape == WARP_SHAPE_SINE) {
      RenderSine(increment, modulation, out, size);
    } else if (shape == WARP_SHAPE_TRIANGLE) {
      RenderPolyblep<true>(increment, modulation, out, size);
    } else {
      RenderPolyblep<false>(increment, modulation, out, size);
    }
  }

 private:
  static float Increment(float midi_pitch) {
    int32_t pitch = static_cast<int32_t>(midi_pitch * 256.0f);
    pitch = 32768 + stmlib::Clip16(pitch - 20480);
    return warp_lut_midi_to_f_high[pitch >> 8] *
           warp_lut_midi_to_f_low[pitch & 0xff];
  }

  void RenderSine(float target_increment, const float* modulation, float* out,
                  size_t size) {
    const float kToFloat = 1.0f / 4294967296.0f;
    const float kToUint32 = 4294967296.0f;
    float phase = phase_;
    stmlib::ParameterInterpolator phase_increment(
        &phase_increment_, target_increment, size);
    for (size_t i = 0; i < size; ++i) {
      phase += phase_increment.Next();
      if (phase >= 1.0f) phase -= 1.0f;
      uint32_t modulated_phase = static_cast<uint32_t>(phase * kToUint32);
      modulated_phase += static_cast<int32_t>(modulation[i] * 0.5f * kToUint32);
      uint32_t integral = modulated_phase >> 22;
      float fractional = static_cast<float>(modulated_phase << 10) * kToFloat;
      float a = lut_sin[integral];
      float b = lut_sin[integral + 1];
      out[i] = a + (b - a) * fractional;
    }
    phase_ = phase;
  }

  static float ThisBlepSample(float t) { return 0.5f * t * t; }
  static float NextBlepSample(float t) { t = 1.0f - t; return -0.5f * t * t; }

  template<bool triangle>
  void RenderPolyblep(float target_increment, const float* modulation,
                      float* out, size_t size) {
    float phase = phase_;
    stmlib::ParameterInterpolator phase_increment(
        &phase_increment_, target_increment, size);
    float next_sample = next_sample_;
    bool high = high_;
    float lp_state = lp_state_;
    float hp_state = hp_state_;
    for (size_t i = 0; i < size; ++i) {
      float this_sample = next_sample;
      next_sample = 0.0f;
      float modulated_increment = phase_increment.Next() * (1.0f + modulation[i]);
      if (modulated_increment <= 0.0f) modulated_increment = 1.0e-7f;
      phase += modulated_increment;
      if (triangle) {
        if (!high && phase >= 0.5f) {
          float t = (phase - 0.5f) / modulated_increment;
          this_sample += ThisBlepSample(t);
          next_sample += NextBlepSample(t);
          high = true;
        }
        if (phase >= 1.0f) {
          phase -= 1.0f;
          float t = phase / modulated_increment;
          this_sample -= ThisBlepSample(t);
          next_sample -= NextBlepSample(t);
          high = false;
        }
        const float integrator_coefficient = modulated_increment * 0.0625f;
        next_sample += phase < 0.5f ? 0.0f : 1.0f;
        this_sample = 128.0f * (this_sample - 0.5f);
        lp_state += integrator_coefficient * (this_sample - lp_state);
        out[i] = lp_state;
      } else {
        if (phase >= 1.0f) {
          phase -= 1.0f;
          float t = phase / modulated_increment;
          this_sample -= ThisBlepSample(t);
          next_sample -= NextBlepSample(t);
        }
        next_sample += phase;
        this_sample = this_sample * 2.0f - 1.0f;
        lp_state += 0.3f * (this_sample - lp_state);
        out[i] = lp_state;
      }
    }
    (void)hp_state;
    high_ = high;
    phase_ = phase;
    next_sample_ = next_sample;
    lp_state_ = lp_state;
    hp_state_ = hp_state;
  }

  bool high_;
  float phase_;
  float phase_increment_;
  float next_sample_;
  float lp_state_;
  float hp_state_;
};

struct WarpParameters {
  float algorithm;  // 0..1: the whole cross-modulation range.
  float timbre;     // 0..1.
  float note;       // MIDI note of the oscillator.
  WarpShape shape;
};

template<int kOversample>
class WarpEngineT {
 public:
  static const size_t kMaxSize = 32;

  void Init() {
    for (int i = 0; i < 2; ++i) input_stage_[i].Init();
    oscillator_.Init();
    for (int i = 0; i < 2; ++i) up_[i].Init();
    down_.Init();
    previous_.algorithm = 0.0f;
    previous_.timbre = 0.0f;
    previous_.note = 48.0f;
    previous_.shape = WARP_SHAPE_SAW;
    for (size_t i = 0; i < kMaxSize; ++i) { zero_[i] = 0.0f; fm_[i] = 0.0f; }
    was_fm_ = false;
  }

  // input: interleaved frames. The modulator is the left channel. The output is
  // mono, written to both channels.
  void Process(const WarpParameters& requested, float sample_rate,
               const FloatFrame* input, FloatFrame* output, size_t size) {
    if (size > kMaxSize) size = kMaxSize;
    // The tables have 257 entries: a timbre of exactly 1.0 would read one
    // entry past the end of the table. Keep everything inside its range.
    WarpParameters p = requested;
    if (!(p.algorithm >= 0.0f)) p.algorithm = 0.0f;
    if (p.algorithm > 1.0f) p.algorithm = 1.0f;
    if (!(p.timbre >= 0.0f)) p.timbre = 0.0f;
    if (p.timbre > 0.999f) p.timbre = 0.999f;
    float* carrier = buffer_[0];
    float* modulator = buffer_[1];
    float* main_output = buffer_[2];

    // Modulator: noise gate, drive, soft clip.
    input_stage_[0].Process(WARP_INPUT_DRIVE, &input[0].l, 2, modulator, size);

    // The end of the ALGORITHM knob is FM: the input drives the phase (or the
    // frequency) of the oscillator, and the timbre is the FM depth. Below it,
    // the knob sweeps the cross-modulation algorithms. In between (the last
    // part of the cross-modulation range is the pass-through) the input is
    // faded out and the FM oscillator faded in.
    float fm_zone = (p.algorithm - kWarpFmStart) / kWarpFmBlend;
    if (fm_zone < 0.0f) fm_zone = 0.0f;
    if (fm_zone > 1.0f) fm_zone = 1.0f;

    // The cross-modulation path runs below the end of the blend. It delays
    // the sound a little (the oversampling filters), so it keeps running
    // through the blend and is faded out there: no jump at the boundary.
    if (fm_zone < 1.0f) {
      if (was_fm_) {
        // The sample-rate converters were not running: clear them.
        for (int i = 0; i < 2; ++i) up_[i].Init();
        down_.Init();
        was_fm_ = false;
      }
      RenderCrossModulation(p, sample_rate, size, fm_zone == 0.0f);
    }

    if (fm_zone > 0.0f) {
      // "Off" has no oscillator: the FM zone is silent, as everywhere else.
      const WarpShape fm_shape = p.shape;
      if (fm_shape == WARP_SHAPE_OFF) {
        for (size_t i = 0; i < size; ++i) carrier[i] = 0.0f;
      } else {
        // The sine takes a phase modulation (through zero, up to a few
        // cycles); the triangle and the saw take a frequency modulation, from
        // 0 to 2x.
        const float depth = fm_shape == WARP_SHAPE_SINE
            ? p.timbre * p.timbre * WARP_FM_DEPTH
            : p.timbre;
        for (size_t i = 0; i < size; ++i) {
          float x = input[i].l;
          x = x > 1.5f ? 1.5f : (x < -1.5f ? -1.5f : x);
          fm_[i] = x * depth;
        }
        oscillator_.Render(fm_shape, p.note, 96000.0f / sample_rate, fm_,
                           carrier, size);
      }
      for (size_t i = 0; i < size; ++i) {
        float c = carrier[i] * WARP_FM_GAIN;
        c = c > 1.5f ? 1.5f : (c < -1.5f ? -1.5f : c);
        main_output[i] = fm_zone >= 1.0f
            ? c : main_output[i] + (c - main_output[i]) * fm_zone;
      }
      if (fm_zone >= 1.0f) was_fm_ = true;
    }

    // Safety net: a NaN or a runaway value would stay in the filters and the
    // reverb after this mode is left. Mute the block and start over.
    bool broken = false;
    for (size_t i = 0; i < size; ++i) {
      if (!(std::fabs(main_output[i]) < 16.0f)) broken = true;
    }
    if (broken) {
      for (size_t i = 0; i < size; ++i) { output[i].l = 0.0f; output[i].r = 0.0f; }
      Init();
      return;
    }
    for (size_t i = 0; i < size; ++i) {
      float v = main_output[i] * WARP_OUTPUT_GAIN;
      output[i].l = v;
      output[i].r = v;
    }
    previous_ = p;
  }

 private:
  // with_carrier is false in the blend zone: the oscillator belongs to the FM.
  void RenderCrossModulation(const WarpParameters& p, float sample_rate,
                             size_t size, bool with_carrier) {
    float* carrier = buffer_[0];
    float* modulator = buffer_[1];
    float* main_output = buffer_[2];

    // Carrier: the internal oscillator, or nothing at all.
    if (p.shape == WARP_SHAPE_OFF || !with_carrier) {
      for (size_t i = 0; i < size; ++i) carrier[i] = 0.0f;
    } else {
      oscillator_.Render(p.shape, p.note, 96000.0f / sample_rate, zero_,
                         carrier, size);
      // The triangle can swing far outside its range for a while when the
      // pitch jumps down (as in Warps). Keep the carrier sane.
      for (size_t i = 0; i < size; ++i) {
        float c = carrier[i] * WARP_CARRIER_GAIN;
        carrier[i] = c > 1.5f ? 1.5f : (c < -1.5f ? -1.5f : c);
      }
    }

    // Cross-modulation algorithms: the first part of the knob, 0 .. kWarpFmStart.
    const float knob = std::min(p.algorithm / kWarpFmStart, 1.0f);
    const float previous_knob = std::min(previous_.algorithm / kWarpFmStart, 1.0f);
    float algorithm = std::min(knob * 6.0f, 5.999f);
    float previous_algorithm = std::min(previous_knob * 6.0f, 5.999f);
    MAKE_INTEGRAL_FRACTIONAL(algorithm);
    MAKE_INTEGRAL_FRACTIONAL(previous_algorithm);
    if (algorithm_integral != previous_algorithm_integral) {
      previous_algorithm_fractional = algorithm_fractional;
    }
    const float parameter = Skewed(knob * 0.75f, p.timbre);
    const float previous_parameter = Skewed(previous_knob * 0.75f,
                                            previous_.timbre);

    if (kOversample > 1) {
    const int kRatio = kOversample > 1 ? kOversample : 2;
    float* over_carrier = over_[0];
    float* over_modulator = over_[1];
    float* over_output = over_[0];
    up_[0].Process(carrier, over_carrier, size);
    up_[1].Process(modulator, over_modulator, size);
    Run(algorithm_integral, previous_algorithm_fractional, algorithm_fractional,
        previous_parameter, parameter, over_modulator, over_carrier,
        over_output, size * kRatio);
    down_.Process(over_output, main_output, size);
    } else {
    Run(algorithm_integral, previous_algorithm_fractional, algorithm_fractional,
        previous_parameter, parameter, modulator, carrier, main_output, size);
    }
  }

  // Warps' skewed_modulation_parameter(): the algorithm is in knob units.
  static float Skewed(float knob_algorithm, float timbre) {
    float skew = knob_algorithm <= 1.0f ? knob_algorithm : 0.0f;
    return timbre * (1.0f + skew * (timbre - 1.0f));
  }

  typedef float (*XmodFn)(float, float, float);

  static float Diode(float x) {
    float sign = x > 0.0f ? 1.0f : -1.0f;
    float dead_zone = std::fabs(x) - 0.667f;
    dead_zone += std::fabs(dead_zone);
    dead_zone *= dead_zone;
    return 0.04324765822726063f * dead_zone * sign;
  }
  static float XmodXfade(float x_1, float x_2, float parameter) {
    float fade_in = stmlib::Interpolate(warp_lut_xfade_in, parameter, 256.0f);
    float fade_out = stmlib::Interpolate(warp_lut_xfade_out, parameter, 256.0f);
    return x_1 * fade_in + x_2 * fade_out;
  }
  static float XmodFold(float x_1, float x_2, float parameter) {
    float sum = x_1 + x_2 + x_1 * x_2 * 0.25f;
    sum *= 0.02f + parameter;
    // Stay inside the table (about +-2.29), whatever the levels are.
    if (sum > 2.2f) sum = 2.2f;
    if (sum < -2.2f) sum = -2.2f;
    const float kScale = 2048.0f / ((1.0f + 1.0f + 0.25f) * 1.02f);
    return stmlib::Interpolate(warp_lut_bipolar_fold + 2048, sum, kScale);
  }
  static float XmodAnalogRing(float modulator, float carrier, float parameter) {
    carrier *= 2.0f;
    float ring = Diode(modulator + carrier) + Diode(modulator - carrier);
    ring *= (4.0f + parameter * 24.0f);
    return stmlib::SoftLimit(ring);
  }
  static float XmodDigitalRing(float x_1, float x_2, float parameter) {
    float ring = 4.0f * x_1 * x_2 * (1.0f + parameter * 8.0f);
    return ring / (1.0f + std::fabs(ring));
  }
  static float XmodXor(float x_1, float x_2, float parameter) {
    short x_1_short = stmlib::Clip16(static_cast<int32_t>(x_1 * 32768.0f));
    short x_2_short = stmlib::Clip16(static_cast<int32_t>(x_2 * 32768.0f));
    float mod = static_cast<float>(x_1_short ^ x_2_short) / 32768.0f;
    float sum = (x_1 + x_2) * 0.7f;
    return sum + (mod - sum) * parameter;
  }
  static float XmodCompare(float modulator, float carrier, float parameter) {
    float x = parameter * 2.995f;
    MAKE_INTEGRAL_FRACTIONAL(x)
    float direct = modulator < carrier ? modulator : carrier;
    float window = std::fabs(modulator) > std::fabs(carrier) ? modulator : carrier;
    float window_2 = std::fabs(modulator) > std::fabs(carrier)
        ? std::fabs(modulator) : -std::fabs(carrier);
    float threshold = carrier > 0.05f ? carrier : modulator;
    float sequence[4] = { direct, threshold, window, window_2 };
    float a = sequence[x_integral];
    float b = sequence[x_integral + 1];
    return a + (b - a) * x_fractional;
  }
  static float XmodNop(float modulator, float carrier, float parameter) {
    return modulator;
  }

  // The algorithm knob crossfades between two neighbouring algorithms.
  static void Run(int32_t index, float balance, float balance_end,
                  float parameter, float parameter_end, const float* in_1,
                  const float* in_2, float* out, size_t size) {
    static const XmodFn kTable[7] = {
      XmodXfade, XmodFold, XmodAnalogRing, XmodDigitalRing, XmodXor,
      XmodCompare, XmodNop
    };
    const XmodFn a_fn = kTable[index];
    const XmodFn b_fn = kTable[index + 1];
    const float step = 1.0f / static_cast<float>(size);
    const float parameter_increment = (parameter_end - parameter) * step;
    const float balance_increment = (balance_end - balance) * step;
    for (size_t i = 0; i < size; ++i) {
      const float x_1 = in_1[i];
      const float x_2 = in_2[i];
      float a = a_fn(x_1, x_2, parameter);
      float b = b_fn(x_1, x_2, parameter);
      out[i] = a + (b - a) * balance;
      parameter += parameter_increment;
      balance += balance_increment;
    }
  }

  WarpInputStage input_stage_[2];
  WarpOscillator oscillator_;
  WarpUpsampler<(kOversample > 1 ? kOversample : 2)> up_[2];
  WarpDownsampler<(kOversample > 1 ? kOversample : 2)> down_;
  WarpParameters previous_;
  float zero_[kMaxSize];
  float buffer_[3][kMaxSize];
  float fm_[kMaxSize];
  bool was_fm_;
  float over_[2][kMaxSize * (kOversample > 1 ? kOversample : 2)];
};

typedef WarpEngineT<WARP_OVERSAMPLE> WarpEngine;      // mode 6

}  // namespace clouds

#endif  // CLOUDS_DSP_WARP_ENGINE_H_
