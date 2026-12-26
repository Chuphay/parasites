// The Warp mode: the Warp voice with an atmosphere built around it.
//
//   Warp voice -> (fade, later) -> air / wind / industrial -> DJ filter
//   -> reverb (stock).
//
// This file holds the pieces that are not Warp:
//   Drift      slow, irregular movement (breathing, wandering, and a centre that
//              shifts every few minutes). One number, 0..1, says how much of it
//              is heard. It will become a knob; for now it is LANDSCAPE_DRIFT.
//   Atmosphere what DENSITY brings in: air first, then wind and rumble, then
//              (at the top) an industrial storm: driven noise, metal, crackle.
//   DjFilter   what TEXTURE does: low-pass to the left, high-pass to the right,
//              nothing at noon. It is the stock filter of the other modes (the
//              leak, resonance and saturation below are there to be turned up
//              later; at 0 they do nothing).
//
// Everything here has its numbers at the top as #defines, so they are easy to
// change by ear.

#ifndef CLOUDS_DSP_LANDSCAPE_H_
#define CLOUDS_DSP_LANDSCAPE_H_

#include <cmath>

#include "stmlib/stmlib.h"
#include "stmlib/dsp/dsp.h"
#include "stmlib/dsp/filter.h"
#include "stmlib/dsp/units.h"
#include "stmlib/utils/random.h"

#include "clouds/dsp/frame.h"

#ifndef LANDSCAPE_DRIFT
#define LANDSCAPE_DRIFT 0.3f           // 0 = still, 1 = restless
#endif

// Levels are RMS, full scale = 1.0, at the top of each layer's range.
#define LANDSCAPE_AIR_LEVEL 0.040f
#define LANDSCAPE_HISS_LEVEL 0.010f
#define LANDSCAPE_WIND_LEVEL 0.060f
#define LANDSCAPE_RUMBLE_LEVEL 0.060f
#define LANDSCAPE_INDUSTRIAL_LEVEL 0.16f
#define LANDSCAPE_CRACKLE_LEVEL 0.25f

// DENSITY: where each layer starts and finishes coming in. Below the dead zone
// the atmosphere is fully off.
#define LANDSCAPE_DENSITY_DEAD 0.015f
#define LANDSCAPE_AIR_END 0.25f
#define LANDSCAPE_WIND_START 0.25f
#define LANDSCAPE_WIND_END 0.65f
#define LANDSCAPE_RUMBLE_START 0.40f
#define LANDSCAPE_RUMBLE_END 0.80f
#define LANDSCAPE_INDUSTRIAL_START 0.60f
#define LANDSCAPE_INDUSTRIAL_END 1.00f
#define LANDSCAPE_CRACKLE_START 0.80f

// DJ filter.
#define LANDSCAPE_FILTER_LEAK 0.0f     // 0 = stock. What leaks back at the start of
                                       // the sweep (fades out by the far end).
#define LANDSCAPE_FILTER_RES 0.0f      // 0 = stock. Extra Q when fully closed.
#define LANDSCAPE_FILTER_DRIVE 0.0f    // 0 = stock. Extra drive (saturation) at the ends.
#define LANDSCAPE_FILTER_DEAD 0.015f   // exactly nothing this close to noon
#define LANDSCAPE_FILTER_FULL 0.06f    // the filter is fully in from here

namespace clouds {

inline float LandscapeRamp(float x, float a, float b) {
  float r = (x - a) / (b - a);
  r = r < 0.0f ? 0.0f : (r > 1.0f ? 1.0f : r);
  return r * r * (3.0f - 2.0f * r);
}

// ---------------------------------------------------------------------------
// Drift: two slow signals, both about -1..1.
//   breath()  a slow, never quite regular swell (two sines).
//   wander()  drifts towards a target that moves every few seconds; the middle
//             of the targets itself moves every few minutes.
class Drift {
 public:
  void Init() {
    phase_a_ = 0.0f;
    phase_b_ = 0.31f;
    wander_ = 0.0f;
    centre_ = 0.0f;
    target_ = 0.0f;
    next_target_ = 2.0f;
    next_centre_ = 120.0f;
    breath_ = 0.0f;
  }

  // dt: seconds since the last call.
  void Advance(float dt) {
    phase_a_ += 0.071f * dt;
    phase_b_ += 0.113f * dt;
    if (phase_a_ >= 1.0f) phase_a_ -= 1.0f;
    if (phase_b_ >= 1.0f) phase_b_ -= 1.0f;
    breath_ = 0.5f * (std::sin(6.2831853f * phase_a_) +
                      std::sin(6.2831853f * phase_b_));

    next_target_ -= dt;
    if (next_target_ <= 0.0f) {
      target_ = centre_ + 0.5f * (2.0f * stmlib::Random::GetFloat() - 1.0f);
      next_target_ = 4.0f + 8.0f * stmlib::Random::GetFloat();
    }
    next_centre_ -= dt;
    if (next_centre_ <= 0.0f) {
      centre_ = 0.7f * (2.0f * stmlib::Random::GetFloat() - 1.0f);
      next_centre_ = 150.0f + 250.0f * stmlib::Random::GetFloat();
    }
    float k = dt / 6.0f;
    if (k > 1.0f) k = 1.0f;
    wander_ += (target_ - wander_) * k;
    if (wander_ > 1.0f) wander_ = 1.0f;
    if (wander_ < -1.0f) wander_ = -1.0f;
  }

  inline float breath() const { return breath_; }
  inline float wander() const { return wander_; }

 private:
  float phase_a_, phase_b_;
  float wander_, centre_, target_;
  float next_target_, next_centre_;
  float breath_;
};

// ---------------------------------------------------------------------------
// Pink-ish noise (a cheap three-pole approximation).
class PinkNoise {
 public:
  void Init() { b0_ = b1_ = b2_ = 0.0f; }
  inline float Next() {
    float w = 2.0f * stmlib::Random::GetFloat() - 1.0f;
    b0_ = 0.99765f * b0_ + w * 0.0990460f;
    b1_ = 0.96300f * b1_ + w * 0.2965164f;
    b2_ = 0.57000f * b2_ + w * 1.0526913f;
    return (b0_ + b1_ + b2_ + w * 0.1848f) * 0.25f;
  }
 private:
  float b0_, b1_, b2_;
};

inline float LandscapeWhite() {
  return 2.0f * stmlib::Random::GetFloat() - 1.0f;
}

// ---------------------------------------------------------------------------
class Atmosphere {
 public:
  void Init() {
    for (int c = 0; c < 2; ++c) {
      pink_air_[c].Init();
      pink_wind_[c].Init();
      air_bp_[c].Init();
      hiss_hp_[c].Init();
      wind_bp_[c].Init();
      rumble_lp_[c] = 0.0f;
      for (int k = 0; k < 3; ++k) metal_[c][k].Init();
      crackle_[c] = 0.0f;
      industrial_lp_[c] = 0.0f;
    }
    drift_.Init();
    for (int i = 0; i < kLayers; ++i) gain_[i] = 0.0f;
  }

  inline const Drift& drift() const { return drift_; }

  // Adds the atmosphere to 'io'. density: 0..1 (DENSITY knob), drift: 0..1.
  void Process(FloatFrame* io, size_t size, float density, float drift,
               float sample_rate) {
    drift_.Advance(static_cast<float>(size) / sample_rate);

    // Layer gains. The air starts at once, then wind and rumble, then the
    // industrial storm; none of them is heard below the dead zone.
    float d = (density - LANDSCAPE_DENSITY_DEAD) /
        (1.0f - LANDSCAPE_DENSITY_DEAD);
    if (d < 0.0f) d = 0.0f;
    float target[kLayers];
    {
      float r = d / LANDSCAPE_AIR_END;
      if (r > 1.0f) r = 1.0f;
      target[kAir] = r * LANDSCAPE_AIR_LEVEL;
      target[kHiss] = r * LANDSCAPE_HISS_LEVEL;
    }
    target[kWind] = LandscapeRamp(d, LANDSCAPE_WIND_START, LANDSCAPE_WIND_END)
        * LANDSCAPE_WIND_LEVEL;
    target[kRumble] = LandscapeRamp(
        d, LANDSCAPE_RUMBLE_START, LANDSCAPE_RUMBLE_END)
        * LANDSCAPE_RUMBLE_LEVEL;
    float storm = LandscapeRamp(
        d, LANDSCAPE_INDUSTRIAL_START, LANDSCAPE_INDUSTRIAL_END);
    target[kIndustrial] = storm * LANDSCAPE_INDUSTRIAL_LEVEL;
    target[kCrackle] = LandscapeRamp(d, LANDSCAPE_CRACKLE_START, 1.0f)
        * LANDSCAPE_CRACKLE_LEVEL;

    bool any = false;
    for (int i = 0; i < kLayers; ++i) {
      if (target[i] > 0.0f || gain_[i] > 0.0f) any = true;
    }
    if (!any) return;

    // Movement. 'breath' and 'wander' are scaled by the drift amount; the wind
    // always gusts a little, however still the drift is.
    const float breath = drift_.breath();
    const float wander = drift_.wander();
    const float octaves = drift * (1.2f * wander + 0.4f * breath);
    const float air_f = 1800.0f * Pow2(octaves);
    const float wind_f = 420.0f * Pow2(
        (0.5f + 1.2f * drift) * breath * 0.6f + drift * wander);
    const float gust = 1.0f + (0.25f + 0.5f * drift) * breath;
    const float inv_sr = 1.0f / sample_rate;

    const float air_g = Norm(air_f * inv_sr);
    const float wind_g = Norm(wind_f * inv_sr);
    const float hiss_g = Norm(5000.0f * inv_sr);
    // Metal: three inharmonic resonances. They shift a little with the drift.
    static const float kMetal[3] = { 612.0f, 1043.0f, 1789.0f };
    for (int c = 0; c < 2; ++c) {
      air_bp_[c].set_f_q<stmlib::FREQUENCY_FAST>(air_g, 0.7f);
      hiss_hp_[c].set_f_q<stmlib::FREQUENCY_FAST>(hiss_g, 0.7f);
      wind_bp_[c].set_f_q<stmlib::FREQUENCY_FAST>(wind_g, 1.8f);
      for (int k = 0; k < 3; ++k) {
        metal_[c][k].set_f_q<stmlib::FREQUENCY_FAST>(
            Norm(kMetal[k] * Pow2(0.15f * drift * wander) * inv_sr), 25.0f);
      }
    }
    // One-pole low-pass coefficients: rumble 80 Hz, industrial body 2.5 kHz.
    float rumble_a = 6.2831853f * 80.0f * inv_sr;
    float body_a = 6.2831853f * 2500.0f * inv_sr;
    if (rumble_a > 0.9f) rumble_a = 0.9f;
    if (body_a > 0.9f) body_a = 0.9f;

    // Crackle: clicks arrive at random, more of them near the top.
    const float crackle_rate = (2.0f + 28.0f * storm) * inv_sr;
    const uint32_t crackle_threshold = static_cast<uint32_t>(
        crackle_rate * 4294967295.0f);

    float g_old[kLayers];
    for (int i = 0; i < kLayers; ++i) g_old[i] = gain_[i];
    const float inv_size = 1.0f / static_cast<float>(size);

    for (size_t i = 0; i < size; ++i) {
      float t = static_cast<float>(i + 1) * inv_size;
      float g[kLayers];
      for (int k = 0; k < kLayers; ++k) {
        g[k] = g_old[k] + (target[k] - g_old[k]) * t;
      }
      float* channel[2] = { &io[i].l, &io[i].r };
      for (int c = 0; c < 2; ++c) {
        float x = 0.0f;
        if (g[kAir] > 0.0f || g[kHiss] > 0.0f) {
          float p = pink_air_[c].Next();
          x += g[kAir] * kAirScale *
              air_bp_[c].Process<stmlib::FILTER_MODE_BAND_PASS_NORMALIZED>(p);
          x += g[kHiss] * kHissScale *
              hiss_hp_[c].Process<stmlib::FILTER_MODE_HIGH_PASS>(LandscapeWhite());
        }
        if (g[kWind] > 0.0f) {
          float p = pink_wind_[c].Next();
          x += g[kWind] * gust * kWindScale *
              wind_bp_[c].Process<stmlib::FILTER_MODE_BAND_PASS_NORMALIZED>(p);
        }
        if (g[kRumble] > 0.0f) {
          rumble_lp_[c] += rumble_a * (LandscapeWhite() - rumble_lp_[c]);
          x += g[kRumble] * gust * kRumbleScale * rumble_lp_[c];
        }
        if (g[kIndustrial] > 0.0f) {
          float w = LandscapeWhite();
          float m = 0.0f;
          for (int k = 0; k < 3; ++k) {
            m += metal_[c][k].Process<stmlib::FILTER_MODE_BAND_PASS_NORMALIZED>(w);
          }
          // Noise body (darkened) plus the metal, then driven hard.
          industrial_lp_[c] += body_a * (w - industrial_lp_[c]);
          float s = 1.2f * industrial_lp_[c] + 0.9f * m;
          s *= 2.0f + 8.0f * storm;
          s = s < -1.0f ? -1.0f : (s > 1.0f ? 1.0f : s);
          x += g[kIndustrial] * kIndustrialScale * s;
        }
        if (g[kCrackle] > 0.0f) {
          // A click: a short burst that flips sign as it dies away (sharp,
          // without needing a filter whose state could linger).
          if (stmlib::Random::GetWord() < crackle_threshold) {
            crackle_[c] = (0.4f + 0.6f * stmlib::Random::GetFloat()) *
                (stmlib::Random::GetWord() & 1 ? 1.0f : -1.0f);
          }
          x += g[kCrackle] * 2.5f * crackle_[c];
          crackle_[c] *= -0.55f;
          if (crackle_[c] < 0.0001f && crackle_[c] > -0.0001f) {
            crackle_[c] = 0.0f;
          }
        } else {
          crackle_[c] = 0.0f;
        }
        *channel[c] += x;
      }
    }
    for (int k = 0; k < kLayers; ++k) gain_[k] = target[k];
  }

 private:
  enum { kAir, kHiss, kWind, kRumble, kIndustrial, kCrackle, kLayers };

  // Make the RMS of each layer match its #define (measured on the host).
  static constexpr float kAirScale = 7.3f;
  static constexpr float kHissScale = 2.1f;
  static constexpr float kWindScale = 7.7f;
  static constexpr float kRumbleScale = 18.7f;
  static constexpr float kIndustrialScale = 1.0f;

  static inline float Pow2(float octaves) {
    return stmlib::SemitonesToRatio(12.0f * octaves);
  }
  // Normalised frequency, kept away from Nyquist.
  static inline float Norm(float f) { return f > 0.45f ? 0.45f : f; }

  PinkNoise pink_air_[2];
  PinkNoise pink_wind_[2];
  stmlib::Svf air_bp_[2];
  stmlib::Svf hiss_hp_[2];
  stmlib::Svf wind_bp_[2];
  float rumble_lp_[2];
  stmlib::Svf metal_[2][3];
  float industrial_lp_[2];
  float crackle_[2];
  float gain_[kLayers];
  Drift drift_;
};

// ---------------------------------------------------------------------------
// The DJ filter. knob 0..1: counter-clockwise closes a low-pass, clockwise
// closes a high-pass, noon is exactly nothing.
class DjFilter {
 public:
  void Init() {
    for (int c = 0; c < 2; ++c) {
      lp_[c].Init();
      hp_[c].Init();
    }
    wet_ = 0.0f;
  }

  // 'shift' moves the knob a little (the drift does this).
  void Process(FloatFrame* io, size_t size, float knob, float shift) {
    float t = knob + shift;
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;
    const float away = std::fabs(knob - 0.5f);
    const float wet_target = LandscapeRamp(
        away, LANDSCAPE_FILTER_DEAD, LANDSCAPE_FILTER_FULL);
    if (wet_target <= 0.0f && wet_ <= 0.0f) return;

    // The same law as the stock filter of the other modes.
    float lp_cutoff = 0.5f * stmlib::SemitonesToRatio(
        (t < 0.5f ? t - 0.5f : 0.0f) * 216.0f);
    float hp_cutoff = 0.25f * stmlib::SemitonesToRatio(
        (t < 0.5f ? -0.5f : t - 1.0f) * 216.0f);
    if (lp_cutoff > 0.499f) lp_cutoff = 0.499f;
    if (hp_cutoff > 0.499f) hp_cutoff = 0.499f;

    const float closed = 2.0f * away > 1.0f ? 1.0f : 2.0f * away;
    const float q = 0.9f + LANDSCAPE_FILTER_RES * closed * closed;
    const float drive = 1.0f + LANDSCAPE_FILTER_DRIVE * closed;
    const float inv_drive = 1.0f / drive;
    const float open = 1.0f - closed;
    const float leak = LANDSCAPE_FILTER_LEAK * open * open;

    lp_[0].set_f_q<stmlib::FREQUENCY_FAST>(lp_cutoff, t < 0.5f ? q : 0.9f);
    lp_[1].set(lp_[0]);
    hp_[0].set_f_q<stmlib::FREQUENCY_FAST>(hp_cutoff, t < 0.5f ? 0.9f : q);
    hp_[1].set(hp_[0]);

    const float wet_old = wet_;
    const float inv_size = 1.0f / static_cast<float>(size);
    for (size_t i = 0; i < size; ++i) {
      float w = wet_old + (wet_target - wet_old) * static_cast<float>(i + 1)
          * inv_size;
      float* channel[2] = { &io[i].l, &io[i].r };
      for (int c = 0; c < 2; ++c) {
        float x = *channel[c];
        float lp = lp_[c].Process<stmlib::FILTER_MODE_LOW_PASS>(x);
        float y = lp + leak * (x - lp);              // highs leak back
        float hp = hp_[c].Process<stmlib::FILTER_MODE_HIGH_PASS>(y);
        y = hp + leak * (y - hp);                    // rumble leaks back
        if (LANDSCAPE_FILTER_DRIVE > 0.0f) {         // gentle saturation
          y = stmlib::SoftClip(y * drive) * inv_drive;
        }
        *channel[c] = x + w * (y - x);
      }
    }
    wet_ = wet_target;
  }

 private:
  stmlib::Svf lp_[2];
  stmlib::Svf hp_[2];
  float wet_;
};

// Everything Landscape owns, in one block (it is carved from the sample
// memory, next to the Warp engine).
struct Landscape {
  Atmosphere atmosphere;
  DjFilter filter;
  void Init() {
    atmosphere.Init();
    filter.Init();
  }
};

}  // namespace clouds

#endif  // CLOUDS_DSP_LANDSCAPE_H_
