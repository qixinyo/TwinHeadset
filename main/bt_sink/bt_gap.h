#ifndef TWIN_A2DP_SINK_MAIN_BT_SINK_BT_GAP_H_
#define TWIN_A2DP_SINK_MAIN_BT_SINK_BT_GAP_H_

#include <stdbool.h>
#include <stdint.h>

#include <esp_bt_defs.h>
#include <esp_err.h>
#include "sdkconfig.h"

#ifdef __cplusplus
namespace twin_a2dp_sink {
#endif

inline constexpr char kBtGapDeviceName[] = CONFIG_TWINHEADSET_BT_DEVICE_NAME;

#ifdef __cplusplus
extern "C" {
#endif

// Initializes NVS and the Classic Bluetooth GAP stack.
esp_err_t BtGapInit(void);
// Tears down the GAP stack.
esp_err_t BtGapDeinit(void);

// Sets the Class of Device to Audio/Video major and Wearable Headset minor.
// Call it once after every audio profile has registered, because HFP and A2DP
// registration overwrite the class. The service bits set by the stack are
// kept.
esp_err_t BtGapSetHeadsetClass(void);

// Sets scan mode. Connectable in both cases; discoverable only when `enable`.
esp_err_t BtGapSetDiscoverable(bool enable);
// Starts inquiry for `inquiry_len` units. Zero selects the default length.
esp_err_t BtGapStartDiscovery(uint8_t inquiry_len);
// Cancels an in-progress inquiry.
esp_err_t BtGapStopDiscovery(void);

bool BtGapIsStackReady(void);
bool BtGapIsConnected(void);
// Number of ACL links that completed with success.
int BtGapAclCount(void);
// Copies the first connected peer address into `out_bda`. `out_bda` may be
// null.
void BtGapGetPeerBda(esp_bd_addr_t out_bda);
// Plays the connected prompt for `bda` once per ACL link. Call it when the
// peer's audio profile is up. A profile that reconnects over the same link,
// as phones do to change the A2DP codec, stays silent. The disconnected prompt
// plays when the ACL link itself drops. Call it from Bluetooth callbacks only.
void BtGapAnnounceConnected(const uint8_t* bda);
// Discoverable only while no ACL link is up. Always remains connectable.
void BtGapRefreshScanMode(void);

#ifdef __cplusplus
}  // extern "C"
}  // namespace twin_a2dp_sink
#endif

#endif  // TWIN_A2DP_SINK_MAIN_BT_SINK_BT_GAP_H_
