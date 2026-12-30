#ifndef TWIN_A2DP_SINK_MAIN_AUDIO_IO_AUDIO_INPUT_H_
#define TWIN_A2DP_SINK_MAIN_AUDIO_IO_AUDIO_INPUT_H_

#include <cstdint>

#include <esp_err.h>
#include <freertos/FreeRTOS.h>

#include "audio/codecs/audio_codec.h"

namespace twin_a2dp_sink {

// 10 ms of mono PCM at up to 48 kHz.
constexpr int kAudioInputMaxFrameSamples = 480;

struct AudioInputFrame {
  uint32_t generation = 0;  // Capture session the frame belongs to.
  int samples = 0;
  int16_t pcm[kAudioInputMaxFrameSamples] = {};
};

// Counters of the current or most recent capture session.
struct AudioInputStats {
  uint32_t frames = 0;
  // DMA buffers overwritten because the input task read too late.
  uint32_t dma_overruns = 0;
  // Frames dropped because the consumer was too slow.
  uint32_t dropped_frames = 0;
  uint32_t read_errors = 0;
  // Longest time between two finished reads. The nominal value is 10 ms.
  uint32_t max_read_interval_ms = 0;
};

// Starts the task that owns the microphone of `codec`. The task only reads PCM
// and queues it, so encoding or a slow consumer cannot delay capture. `codec`
// must outlive the task.
esp_err_t AudioInputStart(AudioCodec* codec);
void AudioInputStop();

// Turns capture on or off. Returns immediately; the input task switches the
// codec. Turning capture on discards frames of the previous session.
void AudioInputSetCapture(bool enable);

// Waits up to `timeout` ticks for a frame of the current session. Only one task
// may receive. Returns false on timeout.
bool AudioInputReceive(AudioInputFrame* frame, TickType_t timeout);

int AudioInputSampleRate();
AudioInputStats AudioInputGetStats();

}  // namespace twin_a2dp_sink

#endif  // TWIN_A2DP_SINK_MAIN_AUDIO_IO_AUDIO_INPUT_H_
