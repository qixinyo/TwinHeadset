#ifndef TWIN_A2DP_SINK_MAIN_AUDIO_PROMPT_AUDIO_PROMPT_H_
#define TWIN_A2DP_SINK_MAIN_AUDIO_PROMPT_AUDIO_PROMPT_H_

#include <cstdint>

#include <esp_err.h>

#include "audio/codecs/audio_codec.h"

namespace twin_a2dp_sink {

// Starts the prompt player bound to `codec`. The codec stays owned by the
// caller and must outlive the prompt path. `AudioPlaybackStart` must already
// be running, because prompts share that output path.
esp_err_t AudioPromptStart(AudioCodec* codec);

// Stops the prompt player and drops queued prompts.
void AudioPromptStop();

// Queues "配对码为" followed by the six digits of `passkey`.
void AudioPromptAnnouncePasskey(uint32_t passkey);

// Queues "蓝牙已连接".
void AudioPromptPlayConnected();

// Queues "蓝牙已断开".
void AudioPromptPlayDisconnected();

}  // namespace twin_a2dp_sink

#endif  // TWIN_A2DP_SINK_MAIN_AUDIO_PROMPT_AUDIO_PROMPT_H_
