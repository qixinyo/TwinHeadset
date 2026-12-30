#include "audio/call/local_ringtone.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace twin_a2dp_sink {
namespace {

constexpr double kTwoPi = 6.28318530717958647692;
// Two tones of this amplitude cannot clip when they are added.
constexpr double kSineAmplitude = 5000.0;
constexpr double kPhaseScale = 4294967296.0;  // One period of the phase.
constexpr int kSineIndexShift = 24;           // Top 8 bits select the entry.
constexpr double kTone1Hz = 440.0;
constexpr double kTone2Hz = 480.0;
constexpr int kCycleMs = 600;
constexpr int kToneMs = 400;
constexpr int kChunkMs = 10;

uint32_t PhaseStep(double tone_hz, int sample_rate) {
  return static_cast<uint32_t>(
      tone_hz * kPhaseScale / static_cast<double>(sample_rate) + 0.5);
}

}  // namespace

void LocalRingtone::Configure(int sample_rate, int channels) {
  for (int i = 0; i < kSineTableSize; ++i) {
    const double radians =
        kTwoPi * static_cast<double>(i) / static_cast<double>(kSineTableSize);
    sine_table_[i] =
        static_cast<int16_t>(std::lround(std::sin(radians) * kSineAmplitude));
  }
  channels_ = channels;
  chunk_frames_ = std::max(1, sample_rate * kChunkMs / 1000);
  cycle_frames_ =
      static_cast<uint32_t>(std::max(1, sample_rate * kCycleMs / 1000));
  tone_frames_ =
      static_cast<uint32_t>(std::max(1, sample_rate * kToneMs / 1000));
  step1_ = PhaseStep(kTone1Hz, sample_rate);
  step2_ = PhaseStep(kTone2Hz, sample_rate);
  Reset();
}

void LocalRingtone::Reset() {
  frame_ = 0;
  phase1_ = 0;
  phase2_ = 0;
}

int LocalRingtone::Fill(int16_t* output, int capacity) {
  int produced = 0;
  for (int i = 0; i < chunk_frames_ && produced + channels_ <= capacity; ++i) {
    int16_t sample = 0;
    if (frame_ < tone_frames_) {
      phase1_ += step1_;
      phase2_ += step2_;
      sample = static_cast<int16_t>(sine_table_[phase1_ >> kSineIndexShift] +
                                    sine_table_[phase2_ >> kSineIndexShift]);
    }
    ++frame_;
    if (frame_ >= cycle_frames_) {
      frame_ = 0;
    }
    for (int ch = 0; ch < channels_; ++ch) {
      output[produced++] = sample;
    }
  }
  return produced;
}

}  // namespace twin_a2dp_sink
