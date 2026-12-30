#ifndef TWIN_A2DP_SINK_MAIN_AUDIO_CALL_CALL_DOWNLINK_H_
#define TWIN_A2DP_SINK_MAIN_AUDIO_CALL_CALL_DOWNLINK_H_

#include <esp_err.h>

namespace twin_a2dp_sink {

// Starts the task that plays the phone side of a call and the local ringtone,
// and registers the receiver of HFP downlink audio. `output_rate` and
// `output_channels` describe the PCM accepted by the audio output.
esp_err_t CallDownlinkStart(int output_rate, int output_channels);
void CallDownlinkStop();

}  // namespace twin_a2dp_sink

#endif  // TWIN_A2DP_SINK_MAIN_AUDIO_CALL_CALL_DOWNLINK_H_
