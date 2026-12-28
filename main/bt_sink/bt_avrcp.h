#ifndef TWIN_A2DP_SINK_MAIN_BT_SINK_BT_AVRCP_H_
#define TWIN_A2DP_SINK_MAIN_BT_SINK_BT_AVRCP_H_

#include <stdbool.h>
#include <stdint.h>

#include <esp_err.h>

#ifdef __cplusplus
namespace twin_a2dp_sink {
extern "C" {
#endif

// Initializes the AVRCP controller and target roles.
esp_err_t BtAvrcpInit(void);
// Deinitializes the AVRCP controller and target roles.
esp_err_t BtAvrcpDeinit(void);

bool BtAvrcpIsConnected(void);

// Sends the corresponding AVRCP passthrough command to the connected peer.
esp_err_t BtAvrcpPlay(void);
esp_err_t BtAvrcpPause(void);
// Plays or pauses one A2DP peer. `conn_hdl` is the handle from the A2DP
// connection event.
esp_err_t BtAvrcpPlayByHandle(uint16_t conn_hdl);
esp_err_t BtAvrcpPauseByHandle(uint16_t conn_hdl);
// Forgets the AVRCP peer of one A2DP handle. Called when A2DP disconnects,
// because a later AVRCP disconnect callback can report handle 0 after the
// stack has already dropped the address-to-handle mapping.
void BtAvrcpClearPeer(uint16_t conn_hdl);
// Selects the A2DP peer whose absolute volume drives the speaker. The volume
// of any other peer is only remembered until that peer is selected. Handle 0
// means no selection, and then every peer may set the volume.
void BtAvrcpSetOutputPeer(uint16_t conn_hdl);
esp_err_t BtAvrcpNext(void);
esp_err_t BtAvrcpPrev(void);
esp_err_t BtAvrcpVolumeUp(void);
esp_err_t BtAvrcpVolumeDown(void);
// Sets absolute volume to `volume`, clamped to the AVRCP range.
esp_err_t BtAvrcpSetAbsoluteVolume(uint8_t volume);

uint8_t BtAvrcpGetVolume(void);

#ifdef __cplusplus
}  // extern "C"
}  // namespace twin_a2dp_sink
#endif

#endif  // TWIN_A2DP_SINK_MAIN_BT_SINK_BT_AVRCP_H_
