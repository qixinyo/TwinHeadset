#ifndef TWIN_A2DP_SINK_MAIN_AUDIO_CALL_AUDIO_H_
#define TWIN_A2DP_SINK_MAIN_AUDIO_CALL_AUDIO_H_

#include <esp_err.h>

namespace twin_a2dp_sink {

// Starts the call audio tasks: SCO downlink playback, microphone uplink and
// the local ringtone generator. Call after AudioPlaybackStart() and
// BtHfClientInit(). This binds the SCO downlink receiver to the HFP client.
esp_err_t CallAudioInit(void);

// Stops the call audio tasks and releases the microphone codec.
void CallAudioStop(void);

}  // namespace twin_a2dp_sink

#endif  // TWIN_A2DP_SINK_MAIN_AUDIO_CALL_AUDIO_H_
