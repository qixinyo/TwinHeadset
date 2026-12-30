#ifndef TWIN_A2DP_SINK_MAIN_AUDIO_CALL_CALL_AUDIO_H_
#define TWIN_A2DP_SINK_MAIN_AUDIO_CALL_CALL_AUDIO_H_

#include <esp_err.h>

namespace twin_a2dp_sink {

// Starts call audio: SCO downlink playback with the local ringtone, the
// microphone input task and the uplink. Call after AudioPlaybackStart() and
// BtHfClientInit(). Succeeds without the uplink when no microphone is usable.
esp_err_t CallAudioInit(void);

// Stops the call audio tasks and the microphone input task.
void CallAudioStop(void);

}  // namespace twin_a2dp_sink

#endif  // TWIN_A2DP_SINK_MAIN_AUDIO_CALL_CALL_AUDIO_H_
