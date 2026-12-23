// Clock detector for the chord mode: finds the rising edges of a clock or
// gate patched into the audio input, and measures the tempo.
//
// Clouds' input is an audio input: it is read through a codec (AC-coupled, I
// believe) and not through a gate comparator, so there is no "gate" flag as
// in Peaks. A rising edge is therefore found as a fast rise in level: the
// signal now minus the signal a few samples ago. That ignores any DC offset
// and the droop that a coupling capacitor puts on long gates, and works for
// triggers and for gates of any length.
//
// The tempo is then measured as in Peaks' tap LFO (peaks/modulations/lfo.cc,
// Emilie Gillet, MIT licence): very short gaps are averaged, longer ones go
// through stmlib's PatternPredictor, which learns repeating rhythms.
#ifndef CLOUDS_DSP_CHORD_CLOCK_H_
#define CLOUDS_DSP_CHORD_CLOCK_H_

#include "stmlib/stmlib.h"
#include "stmlib/algorithms/pattern_predictor.h"

#include "clouds/dsp/frame.h"

namespace clouds {

// true: the strum steps follow the clock found on the input, whenever there is
// one (each strummed note lands on a clock tick). The strum knob is used when
// there is none.
#ifndef CHORD_CLOCK_FOLLOW
#define CHORD_CLOCK_FOLLOW 1
#endif
const bool kChordClockStrum = (CHORD_CLOCK_FOLLOW != 0);

class ChordClock {
 public:
  ChordClock() { }
  ~ChordClock() { }

  // The input of Process() always runs at the codec rate, 32 kHz.
  static constexpr float kSampleRate = 32000.0f;
  // A rise of this much (1.0 = full scale) within kLookBack samples is an edge.
  static constexpr float kThreshold = 0.05f;
  static const int kLookBack = 4;
  // Dead time after an edge (8 ms), and the longest gap that still counts as a
  // clock (4 s, as the Parasites tap tempo and the Peaks LFO do).
  static const uint32_t kHoldOff = 256;
  static const uint32_t kMaxGap = 4 * 32000;
  // Gaps shorter than this (40 ms, as in Peaks) are averaged, not predicted.
  static const uint32_t kShortGap = 1280;
  // An edge must also be at least this fraction of the height of the edges
  // seen lately (the height decays by about half per second, so a lower input
  // level is accepted after a moment). The noise grows with the input level,
  // just as the clock does, and a fixed threshold alone then finds false edges
  // in the noise as the level goes up.
  static constexpr float kRelativeThreshold = 0.3f;
  static constexpr float kHeightDecay = 0.99998f;

  void Init() {
    for (int i = 0; i < kLookBack; ++i) {
      history_[i] = 0.0f;
      history_r_[i] = 0.0f;
    }
    primed_ = false;
    height_ = 0.0f;
    position_ = 0;
    armed_ = true;
    hold_off_ = 0;
    counter_ = kMaxGap;
    have_edge_ = false;
    period_ = 0;
    predictor_.Init();
  }

  // Looks at one block of the input (both channels).
  void Process(const FloatFrame* in, size_t size) {
    for (size_t i = 0; i < size; ++i) {
      if (!primed_) {
        // Start from the level that is there (a DC offset is not an edge).
        for (int k = 0; k < kLookBack; ++k) {
          history_[k] = in[i].l;
          history_r_[k] = in[i].r;
        }
        primed_ = true;
      }
      if (counter_ < kMaxGap) ++counter_;
      height_ *= kHeightDecay;
      if (height_ < 1.0e-6f) height_ = 0.0f;
      if (hold_off_) --hold_off_;

      // The strongest rise over the last kLookBack samples, on either channel.
      const float l = in[i].l;
      const float r = in[i].r;
      float rise_l = l - history_[position_];
      float rise_r = r - history_r_[position_];
      history_[position_] = l;
      history_r_[position_] = r;
      position_ = (position_ + 1) % kLookBack;
      const float rise = rise_l > rise_r ? rise_l : rise_r;
      // The strongest fall: the end of a gate. Whatever rings or recovers just
      // after it is not a clock edge, so the dead time starts again here.
      const float fall = -(rise_l < rise_r ? rise_l : rise_r);

      const float relative = kRelativeThreshold * height_;
      const float needed = relative > kThreshold ? relative : kThreshold;
      if (rise < 0.25f * kThreshold) {
        armed_ = true;  // the edge is over
      } else if (rise > needed && armed_ && hold_off_ == 0) {
        armed_ = false;
        hold_off_ = kHoldOff;
        OnEdge();
      }
      if (fall > needed) hold_off_ = kHoldOff;
      // Learn the height of the biggest rises (real edges), also while a
      // false edge's dead time is running, so that a real edge always teaches
      // the detector what to ignore.
      if (rise > height_) height_ = rise;
    }
  }

  // There is a clock: at least two edges, and the next one is not overdue.
  bool valid() const {
    return period_ > 0 && counter_ < kMaxGap && counter_ < 3 * period_ + 3200;
  }

  // Measured gap between two clock edges, in seconds (0 if no clock).
  float period_seconds() const {
    return valid() ? static_cast<float>(period_) * (1.0f / kSampleRate) : 0.0f;
  }

 private:
  void OnEdge() {
    if (have_edge_ && counter_ < kMaxGap) {
      if (period_ > 0 && counter_ < kShortGap) {
        period_ = (3 * period_ + counter_) >> 2;
      } else if (counter_ < kShortGap) {
        period_ = counter_;
      } else {
        period_ = predictor_.Predict(counter_);
      }
    }
    counter_ = 0;
    have_edge_ = true;
  }

  float history_[kLookBack];
  float history_r_[kLookBack];
  float height_;
  bool primed_;
  int position_;
  bool armed_;
  uint32_t hold_off_;
  uint32_t counter_;
  bool have_edge_;
  uint32_t period_;
  stmlib::PatternPredictor<32, 8> predictor_;

  DISALLOW_COPY_AND_ASSIGN(ChordClock);
};

}  // namespace clouds

#endif  // CLOUDS_DSP_CHORD_CLOCK_H_
