#ifndef TWIN_A2DP_SINK_MAIN_AUDIO_CALL_CALL_UPLINK_H_
#define TWIN_A2DP_SINK_MAIN_AUDIO_CALL_CALL_UPLINK_H_

#include <esp_err.h>

namespace twin_a2dp_sink {

// Starts the task that turns microphone frames into HFP uplink audio: it
// resamples, encodes and sends. Requires a running audio input. The microphone
// is captured only while a call needs it.
esp_err_t CallUplinkStart();
void CallUplinkStop();

}  // namespace twin_a2dp_sink

#endif  // TWIN_A2DP_SINK_MAIN_AUDIO_CALL_CALL_UPLINK_H_
