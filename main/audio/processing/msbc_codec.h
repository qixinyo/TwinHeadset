#ifndef TWIN_A2DP_SINK_MAIN_AUDIO_PROCESSING_MSBC_CODEC_H_
#define TWIN_A2DP_SINK_MAIN_AUDIO_PROCESSING_MSBC_CODEC_H_

#include <cstdint>

#include <esp_err.h>

namespace twin_a2dp_sink {

constexpr int kMsbcSampleRateHz = 16000;
constexpr int kMsbcFrameSamples = 120;  // 7.5 ms mono.
constexpr int kMsbcFrameBytes = 57;
// Size of the PCM buffer that MsbcDecoder needs. One frame fills half of it.
constexpr int kMsbcDecodeCapacitySamples = 2 * kMsbcFrameSamples;

// mSBC encoder for the call uplink. An instance belongs to one task.
class MsbcEncoder {
 public:
  MsbcEncoder() = default;
  ~MsbcEncoder() { Close(); }

  MsbcEncoder(const MsbcEncoder&) = delete;
  MsbcEncoder& operator=(const MsbcEncoder&) = delete;

  // Encodes kMsbcFrameSamples samples into kMsbcFrameBytes bytes. Opens the
  // encoder on first use.
  esp_err_t Encode(const int16_t* pcm, uint8_t* out);
  void Close();

 private:
  void* handle_ = nullptr;
};

// mSBC decoder for the call downlink. An instance belongs to one task. Every
// `pcm` buffer must hold kMsbcDecodeCapacitySamples samples.
class MsbcDecoder {
 public:
  MsbcDecoder() = default;
  ~MsbcDecoder() { Close(); }

  MsbcDecoder(const MsbcDecoder&) = delete;
  MsbcDecoder& operator=(const MsbcDecoder&) = delete;

  // Decodes one frame into kMsbcFrameSamples samples. Opens the decoder on
  // first use. Falls back to Conceal() when the frame cannot be decoded, and
  // returns false in that case.
  bool Decode(const uint8_t* data, int len, int16_t* pcm);
  // Synthesizes one lost frame with packet loss concealment, or writes silence
  // when that is not possible.
  void Conceal(int16_t* pcm);
  void Close();

 private:
  bool Open();
  bool Run(const uint8_t* data, int len, bool lost, int16_t* pcm);

  void* handle_ = nullptr;
};

}  // namespace twin_a2dp_sink

#endif  // TWIN_A2DP_SINK_MAIN_AUDIO_PROCESSING_MSBC_CODEC_H_
