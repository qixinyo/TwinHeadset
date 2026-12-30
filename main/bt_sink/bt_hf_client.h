#ifndef TWIN_A2DP_SINK_MAIN_BT_SINK_BT_HF_CLIENT_H_
#define TWIN_A2DP_SINK_MAIN_BT_SINK_BT_HF_CLIENT_H_

#include <stdbool.h>
#include <stdint.h>

#include <esp_err.h>

#ifdef __cplusplus
namespace twin_a2dp_sink {
extern "C" {
#endif

// Call state of the single phone that owns the HFP service level connection.
typedef enum {
  kHfCallStateIdle = 0,   // No call and no call setup.
  kHfCallStateRinging,    // Incoming call setup, not answered yet.
  kHfCallStateAnswering,  // Answer requested or outgoing call setup.
  kHfCallStateActive,     // An active call is in progress.
} BtHfCallState;

// Receives SCO downlink data from the phone. With narrowband CVSD this is 8 kHz
// mono 16-bit little-endian PCM, with mSBC it is one encoded frame. A bad frame
// marks lost audio; its data is unreliable and may be null. The data is only
// valid during the callback; copy it before returning. Runs in a Bluetooth
// task, so it must not block.
typedef void (*BtHfAudioDataCallback)(const uint8_t* data, uint16_t len,
                                      bool is_bad_frame);

// Initializes the Hands-Free Profile client (HF) role. Registering HFP lets
// phones classify the device as a headset with call audio, in addition to
// A2DP media audio. Only the first phone that establishes an SLC becomes the
// call device; later HFP connections are rejected.
esp_err_t BtHfClientInit(void);
// Deinitializes the HFP client role.
esp_err_t BtHfClientDeinit(void);
// Returns true while a Service Level Connection to the phone is up.
bool BtHfClientIsConnected(void);

// Call control. The functions send the AT command to the phone; the call state
// follows the phone indicators (and a short answer confirmation grace window).
esp_err_t BtHfClientAnswer(void);
esp_err_t BtHfClientReject(void);
esp_err_t BtHfClientHangup(void);

BtHfCallState BtHfClientGetCallState(void);
// True from the moment an incoming or outgoing call is seen until the call has
// ended or the HFP SLC disconnects. A2DP PCM is muted while this is true.
bool BtHfClientIsCallRouteActive(void);
bool BtHfClientIsRinging(void);
// True while the SCO audio link of the call device is connected.
bool BtHfClientIsAudioConnected(void);
// True when the phone provides the ringtone in-band over SCO.
bool BtHfClientIsInBandRing(void);
// True while the device should play its local ringtone: ringing, phone does
// not provide an in-band ringtone, and reject/hangup was not just requested.
bool BtHfClientIsLocalRingActive(void);
// Preferred uplink frame size in bytes reported when SCO audio connected.
uint16_t BtHfClientGetPreferredFrameSize(void);
// Returns the negotiated SCO PCM rate: 8000 for CVSD, 16000 for mSBC.
int BtHfClientGetAudioSampleRate(void);

// Registers the receiver of downlink SCO audio. `callback` may be null.
void BtHfClientSetAudioDataCallback(BtHfAudioDataCallback callback);
// Sends one uplink frame over the SCO audio path: PCM for CVSD, an encoded
// frame for mSBC. The data is copied into a buffer owned by Bluedroid on
// success.
esp_err_t BtHfClientSendAudio(const uint8_t* data, uint16_t len);

#ifdef __cplusplus
}  // extern "C"
}  // namespace twin_a2dp_sink
#endif

#endif  // TWIN_A2DP_SINK_MAIN_BT_SINK_BT_HF_CLIENT_H_
