#ifndef TWIN_A2DP_SINK_MAIN_AUDIO_PROCESSING_AUDIO_RESAMPLER_H_
#define TWIN_A2DP_SINK_MAIN_AUDIO_PROCESSING_AUDIO_RESAMPLER_H_

#include <cstdint>
#include <memory>

#include <esp_err.h>

namespace twin_a2dp_sink {

// PCM format conversion shared by music, prompts and calls. Converts 16-bit
// interleaved PCM between sample rates and between mono and stereo. The filter
// history is kept across calls. An instance belongs to one task.
//
// This is a fixed-point polyphase FIR filter. Its table takes a few KB, so it
// fits in internal RAM and is built within milliseconds. Configure() uses the
// FPU, which ties an unpinned task to its current core.
class AudioResampler {
 public:
  // Largest input block accepted by one Process() call.
  static constexpr int kMaxInputFrames = 512;

  AudioResampler() = default;

  AudioResampler(const AudioResampler&) = delete;
  AudioResampler& operator=(const AudioResampler&) = delete;

  // Selects the formats. Does nothing when they are unchanged. Rates must be
  // 8000 to 96000 Hz.
  esp_err_t Configure(int input_rate, int input_channels, int output_rate,
                      int output_channels);

  // Clears the filter history before unrelated audio starts.
  void Reset();

  // Releases the filter. Configure() must be called before the next use.
  void Close();

  // Converts `frames` input frames. Returns the number of samples (over all
  // channels) written to `output`, or -1 on failure. `output` needs room for
  // frames * output_rate / input_rate + 2 frames.
  int Process(const int16_t* input, int frames, int16_t* output,
              int output_capacity);

 private:
  void BuildFilter();
  // Appends input to the history, downmixed to filter_channels_.
  void Append(const int16_t* input, int frames);
  // Filters all complete windows. Returns the end of the written output.
  int16_t* FilterMono(int16_t* output);
  int16_t* FilterStereo(int16_t* output);
  // Returns the table row at or before the position, and the distance to it.
  const int16_t* CurrentRow(int32_t* fraction) const;
  void Advance();
  void DropConsumed();

  bool configured_ = false;
  int input_rate_ = 0;
  int input_channels_ = 0;
  int output_rate_ = 0;
  int output_channels_ = 0;
  int filter_channels_ = 0;

  // (phases_ + 1) rows of taps_ coefficients. Null when the rates are equal.
  std::unique_ptr<int16_t[]> coefficients_;
  int phases_ = 0;
  int taps_ = 0;

  // Input frames that later output still needs.
  std::unique_ptr<int16_t[]> history_;
  int history_frames_ = 0;
  // Start of the next window: whole frames, plus remainder_ / output_rate_.
  int position_ = 0;
  int remainder_ = 0;
};

}  // namespace twin_a2dp_sink

#endif  // TWIN_A2DP_SINK_MAIN_AUDIO_PROCESSING_AUDIO_RESAMPLER_H_
