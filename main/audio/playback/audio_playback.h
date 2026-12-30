#ifndef TWIN_A2DP_SINK_MAIN_AUDIO_PLAYBACK_AUDIO_PLAYBACK_H_
#define TWIN_A2DP_SINK_MAIN_AUDIO_PLAYBACK_AUDIO_PLAYBACK_H_

#include <cstdint>

#include <esp_err.h>

#include "audio/codecs/audio_codec.h"

namespace twin_a2dp_sink {

// Starts the audio output task for `codec` and the playback task that resamples
// the A2DP stream. The codec stays owned by the caller and must outlive the
// playback path.
esp_err_t AudioPlaybackStart(AudioCodec* codec);

// Stops both tasks and releases the ring buffers.
void AudioPlaybackStop();

// Records the PCM format of the current A2DP stream.
void AudioPlaybackSetStreamFormat(int sample_rate, int channels);

// Drops old PCM and applies the next source format after the playback task
// has reset converter state. Same-rate switches still isolate the two sources.
void AudioPlaybackBeginSourceSwitch(int sample_rate, int channels);

// Copies one decoded PCM packet into the playback ring buffer.
esp_err_t AudioPlaybackPushPcm(const uint8_t* data, uint32_t len);

// Drops buffered PCM after the stream stops or disconnects.
void AudioPlaybackFlush();

// Pauses A2DP writes so a local prompt can use the codec.
void AudioPlaybackBeginPrompt();

// Waits for the queued end of the prompt, then resumes A2DP writes.
void AudioPlaybackEndPrompt();

// True between BeginPrompt and EndPrompt. Stream PCM is discarded meanwhile, so
// the caller should not spend CPU time on decoding it.
bool AudioPlaybackIsPromptActive();

// Queues prompt PCM that is already in the output sample rate and channel
// count. Accepted only between BeginPrompt and EndPrompt. Blocks the caller
// while the output queue is full.
esp_err_t AudioPlaybackWriteOutput(const int16_t* data, int samples);

// Enters or leaves the call audio route. While active, only the call audio
// module may write the codec: A2DP PCM and prompt output are dropped. Both
// transitions flush buffered media.
void AudioPlaybackSetCallRouteActive(bool active);
bool AudioPlaybackIsCallRouteActive();

// Writes call audio or local ringtone PCM at the output sample rate and
// channel count. Only accepted while the call route is active.
esp_err_t AudioPlaybackWriteCallOutput(const int16_t* data, int samples);

}  // namespace twin_a2dp_sink

#endif  // TWIN_A2DP_SINK_MAIN_AUDIO_PLAYBACK_AUDIO_PLAYBACK_H_
