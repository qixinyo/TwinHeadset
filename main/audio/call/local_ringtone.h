#ifndef TWIN_A2DP_SINK_MAIN_AUDIO_CALL_LOCAL_RINGTONE_H_
#define TWIN_A2DP_SINK_MAIN_AUDIO_CALL_LOCAL_RINGTONE_H_

#include <cstdint>

namespace twin_a2dp_sink {

// Generates a 440/480 Hz dual-tone ringtone with silence gaps, for phones that
// do not send their own ringtone.
class LocalRingtone {
 public:
  // Selects the output format and restarts the ringtone.
  void Configure(int sample_rate, int channels);
  // Restarts the ringtone at the beginning of a tone.
  void Reset();
  // Writes about 10 ms of interleaved PCM. Returns the number of samples.
  int Fill(int16_t* output, int capacity);

 private:
  static constexpr int kSineTableSize = 256;

  int16_t sine_table_[kSineTableSize] = {};
  int channels_ = 2;
  int chunk_frames_ = 1;
  uint32_t cycle_frames_ = 1;
  uint32_t tone_frames_ = 1;
  uint32_t frame_ = 0;
  uint32_t phase1_ = 0;
  uint32_t phase2_ = 0;
  uint32_t step1_ = 0;
  uint32_t step2_ = 0;
};

}  // namespace twin_a2dp_sink

#endif  // TWIN_A2DP_SINK_MAIN_AUDIO_CALL_LOCAL_RINGTONE_H_
