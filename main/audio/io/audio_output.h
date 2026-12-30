#ifndef TWIN_A2DP_SINK_MAIN_AUDIO_IO_AUDIO_OUTPUT_H_
#define TWIN_A2DP_SINK_MAIN_AUDIO_IO_AUDIO_OUTPUT_H_

#include <cstdint>

#include <esp_err.h>

#include "audio/codecs/audio_codec.h"

namespace twin_a2dp_sink {

// Producers of output PCM. A higher value wins when several are active.
enum class AudioOutputSource : uint8_t {
  kMusic = 0,  // Plays whenever no other source is active.
  kPrompt,
  kCall,
};

// Starts the only task that writes to `codec`. The task just moves PCM to the
// codec; decoding and resampling belong to the producers. `codec` must outlive
// the task.
esp_err_t AudioOutputStart(AudioCodec* codec);
void AudioOutputStop();

// Activates or releases the prompt or the call source. When this changes the
// playing source, queued PCM of the old source is dropped.
void AudioOutputSetSourceActive(AudioOutputSource source, bool active);

// Queues interleaved PCM that already has the codec sample rate and channel
// count. Blocks only the caller while the queue is full, which paces the
// producer. Returns ESP_ERR_INVALID_STATE when `source` is not the playing
// source, or when its PCM was flushed meanwhile; the rest of `data` is dropped.
esp_err_t AudioOutputSubmit(AudioOutputSource source, const int16_t* data,
                            int samples);

// Drops the queued PCM of `source`.
void AudioOutputFlush(AudioOutputSource source);

// Waits until the queued PCM of `source` was handed to the codec, the source is
// no longer playing, or `timeout_ms` has passed.
void AudioOutputDrain(AudioOutputSource source, int timeout_ms);

// Number of times since boot that a playing source delivered PCM too late.
uint32_t AudioOutputUnderruns();

}  // namespace twin_a2dp_sink

#endif  // TWIN_A2DP_SINK_MAIN_AUDIO_IO_AUDIO_OUTPUT_H_
