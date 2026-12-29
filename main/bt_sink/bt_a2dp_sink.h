#ifndef TWIN_A2DP_SINK_MAIN_BT_SINK_BT_A2DP_SINK_H_
#define TWIN_A2DP_SINK_MAIN_BT_SINK_BT_A2DP_SINK_H_

#include <stdbool.h>
#include <stdint.h>

#include <esp_err.h>

#ifdef __cplusplus
namespace twin_a2dp_sink {
extern "C" {
#endif

// Registers the A2DP sink callbacks and starts the sink profile.
esp_err_t BtA2dpSinkInit(void);
// Disconnects and deinitializes the A2DP sink profile.
esp_err_t BtA2dpSinkDeinit(void);

bool BtA2dpSinkIsConnected(void);
bool BtA2dpSinkIsStreaming(void);
uint32_t BtA2dpSinkSampleRate(void);
uint32_t BtA2dpSinkPcmPackets(void);
uint32_t BtA2dpSinkPcmBytes(void);

// Enters the call route: pauses every connected A2DP/AVRCP peer and keeps
// incoming A2DP PCM out of the output. Links and streams stay up; no A2DP
// suspend or disconnect is sent.
void BtA2dpSinkEnterCallRoute(void);
// Leaves the call route: clears the PCM gate and resumes only the peers that
// were streaming when the call route entered and are still connected. The
// source that was rendered before the call is resumed first; the other paused
// sources follow once it is streaming again.
void BtA2dpSinkExitCallRoute(void);

#ifdef __cplusplus
}  // extern "C"
}  // namespace twin_a2dp_sink
#endif

#endif  // TWIN_A2DP_SINK_MAIN_BT_SINK_BT_A2DP_SINK_H_
