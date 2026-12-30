#include "audio/processing/audio_resampler.h"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <new>

#include <esp_err.h>

namespace twin_a2dp_sink {
namespace {

constexpr int kMinRateHz = 8000;
constexpr int kMaxRateHz = 96000;
// Input is filtered in blocks of this size to keep the history buffer small.
constexpr int kBlockFrames = 128;
// Filter length at the lower of both rates. Music gets the steeper filter.
constexpr int kMusicTaps = 24;
constexpr int kVoiceTaps = 16;
constexpr int kMusicMinRateHz = 32000;
// Longest filter, for the largest rate reduction.
constexpr int kMaxTaps = kVoiceTaps * kMaxRateHz / kMinRateHz;
static_assert(kMaxTaps >= kMusicTaps * kMaxRateHz / kMusicMinRateHz,
              "the longest music filter must fit");
// Table rows per input frame. Coefficients between rows are interpolated. The
// longer filters used to reduce the rate are smoother and need fewer rows.
constexpr int kPhases = 64;
constexpr int kDecimationPhases = 32;
// Q14 leaves headroom, so a 32-bit sum cannot overflow.
constexpr int kCoefficientBits = 14;
constexpr int kFractionBits = 15;
// Cutoff relative to half of the lower rate.
constexpr float kCutoff = 0.92f;
constexpr float kKaiserBeta = 6.0f;
constexpr float kPi = 3.14159265f;

bool IsMonoOrStereo(int channels) { return channels == 1 || channels == 2; }

bool IsSupportedRate(int rate) {
  return rate >= kMinRateHz && rate <= kMaxRateHz;
}

// Zeroth-order modified Bessel function, for the Kaiser window.
float BesselI0(float x) {
  const float quarter = x * x / 4.0f;
  float term = 1.0f;
  float sum = 1.0f;
  for (int k = 1; k <= 16; ++k) {
    term *= quarter / static_cast<float>(k * k);
    sum += term;
  }
  return sum;
}

int16_t RoundToSample(int32_t sum) {
  const int32_t value =
      (sum + (1 << (kCoefficientBits - 1))) >> kCoefficientBits;
  if (value > INT16_MAX) {
    return INT16_MAX;
  }
  if (value < INT16_MIN) {
    return INT16_MIN;
  }
  return static_cast<int16_t>(value);
}

}  // namespace

esp_err_t AudioResampler::Configure(int input_rate, int input_channels,
                                    int output_rate, int output_channels) {
  if (configured_ && input_rate == input_rate_ &&
      input_channels == input_channels_ && output_rate == output_rate_ &&
      output_channels == output_channels_) {
    return ESP_OK;
  }
  Close();
  if (!IsSupportedRate(input_rate) || !IsSupportedRate(output_rate) ||
      !IsMonoOrStereo(input_channels) || !IsMonoOrStereo(output_channels)) {
    return ESP_ERR_INVALID_ARG;
  }

  input_rate_ = input_rate;
  input_channels_ = input_channels;
  output_rate_ = output_rate;
  output_channels_ = output_channels;
  // Filter the smaller channel count: downmix before, duplicate after.
  filter_channels_ =
      input_channels < output_channels ? input_channels : output_channels;

  if (input_rate != output_rate) {
    const int lower_rate = input_rate < output_rate ? input_rate : output_rate;
    taps_ = lower_rate >= kMusicMinRateHz ? kMusicTaps : kVoiceTaps;
    if (input_rate > output_rate) {
      taps_ = (taps_ * input_rate + output_rate - 1) / output_rate;
      taps_ += taps_ % 2;
    }
    phases_ = 2 * input_rate > 3 * output_rate ? kDecimationPhases : kPhases;
    coefficients_.reset(new (std::nothrow) int16_t[(phases_ + 1) * taps_]);
    history_.reset(new (std::nothrow)
                       int16_t[(taps_ + kBlockFrames) * filter_channels_]);
    if (coefficients_ == nullptr || history_ == nullptr) {
      Close();
      return ESP_ERR_NO_MEM;
    }
    BuildFilter();
  }
  configured_ = true;
  Reset();
  return ESP_OK;
}

void AudioResampler::BuildFilter() {
  const int half = taps_ / 2;
  float cutoff = kCutoff;
  if (input_rate_ > output_rate_) {
    cutoff *=
        static_cast<float>(output_rate_) / static_cast<float>(input_rate_);
  }
  for (int phase = 0; phase <= phases_; ++phase) {
    int16_t* row = &coefficients_[phase * taps_];
    const float center =
        static_cast<float>(half - 1) +
        static_cast<float>(phase) / static_cast<float>(phases_);
    float values[kMaxTaps];
    float sum = 0.0f;
    for (int tap = 0; tap < taps_; ++tap) {
      const float x = static_cast<float>(tap) - center;
      const float ratio = x / static_cast<float>(half);
      const float inside = 1.0f - ratio * ratio;
      const float window =
          inside > 0.0f ? BesselI0(kKaiserBeta * sqrtf(inside)) : 1.0f;
      const float angle = kPi * cutoff * x;
      const float sinc = fabsf(angle) < 1e-4f ? 1.0f : sinf(angle) / angle;
      values[tap] = sinc * window;
      sum += values[tap];
    }
    // Scale every row to the same gain of 1.0.
    const float scale = static_cast<float>(1 << kCoefficientBits) / sum;
    for (int tap = 0; tap < taps_; ++tap) {
      row[tap] = static_cast<int16_t>(lroundf(values[tap] * scale));
    }
  }
}

void AudioResampler::Reset() {
  position_ = 0;
  remainder_ = 0;
  history_frames_ = 0;
  if (history_ != nullptr) {
    // Silence before the first frame, which then is the center of the filter.
    history_frames_ = taps_ / 2 - 1;
    memset(history_.get(), 0,
           static_cast<size_t>(history_frames_ * filter_channels_) *
               sizeof(int16_t));
  }
}

void AudioResampler::Close() {
  coefficients_.reset();
  history_.reset();
  configured_ = false;
}

void AudioResampler::Append(const int16_t* input, int frames) {
  int16_t* target = &history_[history_frames_ * filter_channels_];
  if (input_channels_ > filter_channels_) {
    for (int i = 0; i < frames; ++i) {
      target[i] = static_cast<int16_t>(
          (static_cast<int32_t>(input[2 * i]) + input[2 * i + 1]) / 2);
    }
  } else {
    memcpy(target, input,
           static_cast<size_t>(frames * filter_channels_) * sizeof(int16_t));
  }
  history_frames_ += frames;
}

const int16_t* AudioResampler::CurrentRow(int32_t* fraction) const {
  const uint32_t rate = static_cast<uint32_t>(output_rate_);
  const uint32_t scaled = static_cast<uint32_t>(remainder_ * phases_);
  const uint32_t phase = scaled / rate;
  // Below 2^32, because the rate is below 2^17.
  *fraction =
      static_cast<int32_t>(((scaled - phase * rate) << kFractionBits) / rate);
  return &coefficients_[static_cast<int>(phase) * taps_];
}

void AudioResampler::Advance() {
  position_ += input_rate_ / output_rate_;
  remainder_ += input_rate_ % output_rate_;
  if (remainder_ >= output_rate_) {
    remainder_ -= output_rate_;
    ++position_;
  }
}

int16_t* AudioResampler::FilterMono(int16_t* output) {
  const int taps = taps_;
  while (position_ + taps <= history_frames_) {
    int32_t fraction = 0;
    const int16_t* row = CurrentRow(&fraction);
    const int16_t* next_row = row + taps;
    const int16_t* samples = &history_[position_];
    int32_t sum = 0;
    for (int i = 0; i < taps; ++i) {
      const int32_t coefficient =
          row[i] + (((next_row[i] - row[i]) * fraction) >> kFractionBits);
      sum += coefficient * samples[i];
    }
    const int16_t value = RoundToSample(sum);
    for (int ch = 0; ch < output_channels_; ++ch) {
      *output++ = value;
    }
    Advance();
  }
  return output;
}

int16_t* AudioResampler::FilterStereo(int16_t* output) {
  const int taps = taps_;
  while (position_ + taps <= history_frames_) {
    int32_t fraction = 0;
    const int16_t* row = CurrentRow(&fraction);
    const int16_t* next_row = row + taps;
    const int16_t* samples = &history_[2 * position_];
    int32_t left = 0;
    int32_t right = 0;
    for (int i = 0; i < taps; ++i) {
      const int32_t coefficient =
          row[i] + (((next_row[i] - row[i]) * fraction) >> kFractionBits);
      left += coefficient * samples[2 * i];
      right += coefficient * samples[2 * i + 1];
    }
    *output++ = RoundToSample(left);
    *output++ = RoundToSample(right);
    Advance();
  }
  return output;
}

void AudioResampler::DropConsumed() {
  if (position_ >= history_frames_) {
    position_ -= history_frames_;
    history_frames_ = 0;
    return;
  }
  history_frames_ -= position_;
  memmove(history_.get(), &history_[position_ * filter_channels_],
          static_cast<size_t>(history_frames_ * filter_channels_) *
              sizeof(int16_t));
  position_ = 0;
}

int AudioResampler::Process(const int16_t* input, int frames, int16_t* output,
                            int output_capacity) {
  if (!configured_ || input == nullptr || output == nullptr || frames <= 0 ||
      frames > kMaxInputFrames) {
    return -1;
  }

  if (coefficients_ == nullptr) {
    if (frames * output_channels_ > output_capacity) {
      return -1;
    }
    if (input_channels_ == output_channels_) {
      memcpy(output, input,
             static_cast<size_t>(frames * input_channels_) * sizeof(int16_t));
    } else if (input_channels_ == 1) {
      for (int i = 0; i < frames; ++i) {
        output[2 * i] = input[i];
        output[2 * i + 1] = input[i];
      }
    } else {
      for (int i = 0; i < frames; ++i) {
        output[i] = static_cast<int16_t>(
            (static_cast<int32_t>(input[2 * i]) + input[2 * i + 1]) / 2);
      }
    }
    return frames * output_channels_;
  }

  const int max_frames = frames * output_rate_ / input_rate_ + 2;
  if (max_frames * output_channels_ > output_capacity) {
    return -1;
  }
  int16_t* end = output;
  while (frames > 0) {
    const int block = frames < kBlockFrames ? frames : kBlockFrames;
    Append(input, block);
    end = filter_channels_ == 2 ? FilterStereo(end) : FilterMono(end);
    DropConsumed();
    input += block * input_channels_;
    frames -= block;
  }
  return static_cast<int>(end - output);
}

}  // namespace twin_a2dp_sink
