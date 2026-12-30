#ifndef TWIN_A2DP_SINK_MAIN_AUDIO_IO_AUDIO_TASK_CORE_H_
#define TWIN_A2DP_SINK_MAIN_AUDIO_IO_AUDIO_TASK_CORE_H_

#include <freertos/FreeRTOS.h>

namespace twin_a2dp_sink {

// Core of the audio tasks. Bluetooth runs on core 0. Audio tasks must be
// pinned: an unpinned task that uses the FPU stays on the core where it first
// did so, which can put all decoding next to Bluetooth.
constexpr BaseType_t kAudioTaskCore = portNUM_PROCESSORS > 1 ? 1 : 0;

// Core of the A2DP playback task. Decoding AAC takes most of kAudioTaskCore, so
// the stream is resampled on the other core, below the Bluetooth tasks.
constexpr BaseType_t kPlaybackTaskCore = 0;

}  // namespace twin_a2dp_sink

#endif  // TWIN_A2DP_SINK_MAIN_AUDIO_IO_AUDIO_TASK_CORE_H_
