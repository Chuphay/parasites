// Stereo delay for the chord mode: an echo in time with the clock on the input.
//
// Memory: two int16 buffers (left, right) that the caller hands over. In chord
// mode the phase vocoder's memory is not used, so the sample buffers are free.
// The delay is a ping-pong: each side feeds the other, so the echoes go from
// left to right. Interpolated reads and a slewed delay time: when the clock
// changes, the echo glides to the new time (like a tape) instead of clicking.
#ifndef CLOUDS_DSP_CHORD_DELAY_H_
#define CLOUDS_DSP_CHORD_DELAY_H_

#include "stmlib/stmlib.h"

#include "clouds/dsp/frame.h"

namespace clouds {

// The delay time is this fraction of the clock gap (3/4 = a dotted note; with
// a quarter-note clock that is a dotted eighth). With no clock, the delay time
// is kChordDelayDefaultSeconds * this.
#ifndef CHORD_DELAY_RATIO
#define CHORD_DELAY_RATIO 0.75f
#endif
const float kChordDelayRatio = CHORD_DELAY_RATIO;
const float kChordDelayDefaultSeconds = 0.5f;
// Cross-feed between the sides (ping-pong). false: each side feeds itself.
#ifndef CHORD_DELAY_PING_PONG
#define CHORD_DELAY_PING_PONG 1
#endif
const bool kChordDelayPingPong = (CHORD_DELAY_PING_PONG != 0);
// Highest feedback (at the far right of the knob). Below 1, so it always dies.
const float kChordDelayMaxFeedback = 0.7f;
// The echoes are stored with this much headroom: float 1.0 = 16384.
const float kChordDelayScale = 16384.0f;
// The delay time never changes faster than this many samples per sample, which
// bounds the pitch bend of the echoes (0.05 = at most 5%, under a semitone).
// An exponential glide to a new clock reaches speeds of several hundred
// percent for a 10% change of tempo, and every wrong reading of the clock then
// sounded like a laser ("zap").
const float kChordDelayMaxSlew = 0.05f;

class ChordDelay {
 public:
  ChordDelay() { }
  ~ChordDelay() { }

  // left, right: 'length' int16 samples each (they may be in any state).
  void Init(int16_t* left, int16_t* right, size_t length, float sample_rate) {
    line_[0] = left;
    line_[1] = right;
    length_ = length;
    sample_rate_ = sample_rate;
    for (size_t i = 0; i < length_; ++i) {
      line_[0][i] = 0;
      line_[1][i] = 0;
    }
    write_ = 0;
    time_ = kChordDelayDefaultSeconds * kChordDelayRatio * sample_rate_;
    target_ = time_;
    damp_[0] = damp_[1] = 0.0f;
    amount_ = 0.0f;
    wet_ = 0.0f;
    feedback_ = 0.0f;
  }

  // amount: the knob, 0..1. 0 = no echo. The send and the feedback both grow
  // with it: wet reaches its full level at 1/3 of the knob, the feedback keeps
  // growing to the far right.
  void set_amount(float amount) {
    amount_ = amount < 0.0f ? 0.0f : (amount > 1.0f ? 1.0f : amount);
    float w = amount_ * 3.0f;
    wet_ = (w > 1.0f ? 1.0f : w) * 0.7f;
    feedback_ = amount_ * kChordDelayMaxFeedback;
  }

  // clock_seconds: gap between two clock ticks (0 = no clock).
  void set_clock_period(float clock_seconds) {
    const float period =
        clock_seconds > 0.0f ? clock_seconds : kChordDelayDefaultSeconds;
    float t = period * kChordDelayRatio * sample_rate_;
    const float longest = float(length_) - 4.0f;
    // Too long for the memory: use half of the time, as many times as needed.
    while (t > longest) t *= 0.5f;
    if (t < 8.0f) t = 8.0f;
    target_ = t;
  }

  void Process(FloatFrame* io, size_t size) {
    // Silent and empty: skip the work. (The memory keeps what it had, but
    // 'wet_ == 0 && feedback_ == 0' means nothing new goes in or comes out.)
    if (wet_ <= 0.0f && feedback_ <= 0.0f) {
      // Keep the write head moving so that old echoes are not replayed later.
      for (size_t i = 0; i < size; ++i) {
        line_[0][write_] = 0;
        line_[1][write_] = 0;
        if (++write_ >= length_) write_ = 0;
      }
      time_ = target_;
      return;
    }
    for (size_t i = 0; i < size; ++i) {
      // A glide towards the new time, with a speed limit.
      float step = (target_ - time_) * (1.0f / (0.05f * sample_rate_));
      if (step > kChordDelayMaxSlew) step = kChordDelayMaxSlew;
      if (step < -kChordDelayMaxSlew) step = -kChordDelayMaxSlew;
      time_ += step;
      float read_pos = float(write_) - time_;
      if (read_pos < 0.0f) read_pos += float(length_);
      size_t i0 = static_cast<size_t>(read_pos);
      const float frac = read_pos - float(i0);
      if (i0 >= length_) i0 -= length_;
      size_t i1 = i0 + 1;
      if (i1 >= length_) i1 = 0;
      float echo[2];
      for (int c = 0; c < 2; ++c) {
        const float a = float(line_[c][i0]);
        const float b = float(line_[c][i1]);
        echo[c] = (a + (b - a) * frac) * (1.0f / kChordDelayScale);
      }
      // A little low-pass in the loop: every echo is darker than the last.
      damp_[0] += 0.55f * (echo[0] - damp_[0]);
      damp_[1] += 0.55f * (echo[1] - damp_[1]);
      const float dl = damp_[0];
      const float dr = damp_[1];
      const float in_l = io[i].l;
      const float in_r = io[i].r;
      const float fb_l = kChordDelayPingPong ? dr : dl;
      const float fb_r = kChordDelayPingPong ? dl : dr;
      line_[0][write_] = Store(in_l + feedback_ * fb_l);
      line_[1][write_] = Store(in_r + feedback_ * fb_r);
      if (++write_ >= length_) write_ = 0;
      io[i].l = in_l + wet_ * dl;
      io[i].r = in_r + wet_ * dr;
    }
  }

 private:
  // Soft clip, so that a loud loop (a held chord adds up with its echoes)
  // saturates gently instead of wrapping around: unity gain near zero, and a
  // limit of 2.0 (stored as 32768).
  static int16_t Store(float x) {
    const float a = x < 0.0f ? -x : x;
    x = x / (1.0f + 0.5f * a);
    return static_cast<int16_t>(x * kChordDelayScale);
  }

  int16_t* line_[2];
  size_t length_;
  size_t write_;
  float sample_rate_;
  float time_;
  float target_;
  float damp_[2];
  float amount_;
  float wet_;
  float feedback_;

  DISALLOW_COPY_AND_ASSIGN(ChordDelay);
};

}  // namespace clouds

#endif  // CLOUDS_DSP_CHORD_DELAY_H_
