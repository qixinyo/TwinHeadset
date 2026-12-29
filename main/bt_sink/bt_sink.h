#ifndef TWIN_A2DP_SINK_MAIN_BT_SINK_BT_SINK_H_
#define TWIN_A2DP_SINK_MAIN_BT_SINK_BT_SINK_H_

#include <esp_err.h>

#ifdef __cplusplus
namespace twin_a2dp_sink {
extern "C" {
#endif

// Initializes GAP, HFP Client, AVRCP, and A2DP Sink, then makes the device
// discoverable.
esp_err_t BtSinkInit(void);
// Stops A2DP Sink, AVRCP, HFP Client, and the GAP stack.
esp_err_t BtSinkDeinit(void);

// Reports that one profile finished registering and set its own Class of
// Device. The headset class is applied once, after both HFP and A2DP report
// ready, so neither registration overwrites it afterwards.
void BtSinkNotifyHfpReady(void);
void BtSinkNotifyA2dpReady(void);

#ifdef __cplusplus
}  // extern "C"
}  // namespace twin_a2dp_sink
#endif

#endif  // TWIN_A2DP_SINK_MAIN_BT_SINK_BT_SINK_H_
