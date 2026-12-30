#include "bt_sink/bt_avrcp.h"

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <mutex>

#include <esp_a2dp_api.h>
#include <esp_avrc_api.h>
#include <esp_bt_defs.h>
#include <esp_err.h>
#include <esp_log.h>

#include "audio/codecs/audio_codec.h"
#include "boards/board.h"
#include "bt_sink/bt_a2dp_sink.h"
#include "bt_sink/bt_gap.h"

namespace twin_a2dp_sink {

constexpr char kTag[] = "BtAvrcp";
constexpr int kMaxCtPeers = 2;
constexpr int kAvrcpVolumeMax = 127;
constexpr int kCodecVolumeMax = 100;

namespace {

struct CtPeer {
  bool used = false;
  esp_a2d_conn_hdl_t conn_hdl = ESP_A2D_INVALID_CONN_HDL;
  esp_bd_addr_t bda = {0};
  bool volume_valid = false;
  uint8_t volume = 0;
  // The peer waits for a volume change of this device. One registration is
  // good for one change, then the peer registers again.
  bool volume_ntf = false;
  // The peer registered at least once.
  bool volume_ntf_used = false;
  // `volume` was changed on this device and the peer does not know it yet.
  bool volume_dirty = false;
  // Playback notifications were requested from the peer.
  bool play_ntf = false;
  // ESP_AVRC_PLAYBACK_ERROR means unknown.
  esp_avrc_playback_stat_t playback = ESP_AVRC_PLAYBACK_ERROR;
};

bool inited = false;
std::atomic<uint8_t> tl{0};
std::atomic<uint8_t> current_volume{64};

// Guards the variables below, which the Bluetooth callbacks and the button
// task share. Never held while calling the Bluetooth stack or the codec.
std::mutex state_mutex;
bool ct_connected = false;
bool tg_connected = false;
esp_a2d_conn_hdl_t conn_hdl = ESP_A2D_INVALID_CONN_HDL;
// Peer being played, see BtAvrcpSetOutputPeer().
esp_a2d_conn_hdl_t output_hdl = ESP_A2D_INVALID_CONN_HDL;
CtPeer ct_peers[kMaxCtPeers];

// Returns the next AVRCP transaction label.
uint8_t NextTl(void) {
  return static_cast<uint8_t>(tl.fetch_add(1) %
                              (ESP_USER_AVRC_TRANS_LABEL_MAX + 1));
}

// The peer helpers from here to ClearCtPeerForDisconnect() need state_mutex.

void BdaToStr(const uint8_t* bda, char* out, size_t out_size) {
  if (bda == nullptr || out == nullptr || out_size < 18) {
    return;
  }
  snprintf(out, out_size, "%02x:%02x:%02x:%02x:%02x:%02x", bda[0], bda[1],
           bda[2], bda[3], bda[4], bda[5]);
}

bool BdaEqual(const uint8_t* left, const uint8_t* right) {
  return left != nullptr && right != nullptr &&
         memcmp(left, right, sizeof(esp_bd_addr_t)) == 0;
}

bool BdaIsZero(const uint8_t* bda) {
  const uint8_t zero[sizeof(esp_bd_addr_t)] = {0};
  return bda == nullptr || memcmp(bda, zero, sizeof(esp_bd_addr_t)) == 0;
}

CtPeer* FindCtPeer(esp_a2d_conn_hdl_t handle) {
  if (handle == ESP_A2D_INVALID_CONN_HDL) {
    return nullptr;
  }
  for (int i = 0; i < kMaxCtPeers; ++i) {
    if (ct_peers[i].used && ct_peers[i].conn_hdl == handle) {
      return &ct_peers[i];
    }
  }
  return nullptr;
}

CtPeer* FindCtPeerByBda(const uint8_t* bda) {
  if (BdaIsZero(bda)) {
    return nullptr;
  }
  for (int i = 0; i < kMaxCtPeers; ++i) {
    if (ct_peers[i].used && BdaEqual(ct_peers[i].bda, bda)) {
      return &ct_peers[i];
    }
  }
  return nullptr;
}

// Returns the peer the keys act on: the one being played, or the first
// connected one when no source is selected.
CtPeer* FindKeyTarget() {
  if (output_hdl != ESP_A2D_INVALID_CONN_HDL) {
    return FindCtPeer(output_hdl);
  }
  for (int i = 0; i < kMaxCtPeers; ++i) {
    if (ct_peers[i].used) {
      return &ct_peers[i];
    }
  }
  return nullptr;
}

// Resolves the CT peer for a disconnect event. The stack may report handle 0
// after A2DP has already dropped, while remote_bda is still valid.
CtPeer* FindCtPeerForDisconnect(esp_a2d_conn_hdl_t handle, const uint8_t* bda) {
  CtPeer* peer = FindCtPeer(handle);
  if (peer != nullptr) {
    return peer;
  }
  return FindCtPeerByBda(bda);
}

void RefreshCtConnected() {
  ct_connected = false;
  for (int i = 0; i < kMaxCtPeers; ++i) {
    if (ct_peers[i].used) {
      ct_connected = true;
      conn_hdl = ct_peers[i].conn_hdl;
      return;
    }
  }
  conn_hdl = ESP_A2D_INVALID_CONN_HDL;
}

void EnsureCtPeer(esp_a2d_conn_hdl_t handle, const uint8_t* bda) {
  if (handle == ESP_A2D_INVALID_CONN_HDL) {
    return;
  }
  CtPeer* peer = FindCtPeer(handle);
  if (peer == nullptr) {
    peer = FindCtPeerByBda(bda);
  }
  if (peer == nullptr) {
    for (int i = 0; i < kMaxCtPeers; ++i) {
      if (!ct_peers[i].used) {
        peer = &ct_peers[i];
        break;
      }
    }
  }
  if (peer == nullptr) {
    return;
  }
  peer->used = true;
  peer->conn_hdl = handle;
  if (!BdaIsZero(bda)) {
    memcpy(peer->bda, bda, sizeof(peer->bda));
  }
}

void ClearCtPeer(CtPeer* peer) {
  if (peer != nullptr) {
    *peer = CtPeer{};
  }
}

// Clears one CT peer and returns the handle that was actually removed.
esp_a2d_conn_hdl_t ClearCtPeerForDisconnect(esp_a2d_conn_hdl_t handle,
                                            const uint8_t* bda) {
  CtPeer* peer = FindCtPeerForDisconnect(handle, bda);
  if (peer == nullptr) {
    return handle;
  }
  const esp_a2d_conn_hdl_t cleared_hdl = peer->conn_hdl;
  ClearCtPeer(peer);
  return cleared_hdl;
}

// Sends a press-and-release passthrough command for `key_code`.
esp_err_t SendPassthroughByHandle(esp_a2d_conn_hdl_t handle, uint8_t key_code) {
  if (handle == ESP_A2D_INVALID_CONN_HDL) {
    return ESP_ERR_INVALID_ARG;
  }
  ESP_LOGI(kTag, "passthrough send handle=%u key=0x%x",
           static_cast<unsigned>(handle), key_code);
  esp_err_t err = esp_avrc_ct_send_passthrough_cmd_by_handle(
      handle, NextTl(), key_code, ESP_AVRC_PT_CMD_STATE_PRESSED);
  if (err != ESP_OK) {
    ESP_LOGW(kTag, "passthrough press handle=%u key=0x%x failed: %s",
             static_cast<unsigned>(handle), key_code, esp_err_to_name(err));
    return err;
  }
  err = esp_avrc_ct_send_passthrough_cmd_by_handle(
      handle, NextTl(), key_code, ESP_AVRC_PT_CMD_STATE_RELEASED);
  if (err != ESP_OK) {
    ESP_LOGW(kTag, "passthrough release handle=%u key=0x%x failed: %s",
             static_cast<unsigned>(handle), key_code, esp_err_to_name(err));
  }
  return err;
}

esp_err_t SendPassthrough(uint8_t key_code) {
  esp_a2d_conn_hdl_t handle = ESP_A2D_INVALID_CONN_HDL;
  {
    std::lock_guard<std::mutex> lock(state_mutex);
    if (!ct_connected) {
      return ESP_ERR_INVALID_STATE;
    }
    handle = conn_hdl;
  }
  return SendPassthroughByHandle(handle, key_code);
}

// Sends a passthrough key to the peer the keys act on.
esp_err_t SendPassthroughToKeyTarget(uint8_t key_code) {
  esp_a2d_conn_hdl_t handle = ESP_A2D_INVALID_CONN_HDL;
  {
    std::lock_guard<std::mutex> lock(state_mutex);
    const CtPeer* peer = FindKeyTarget();
    if (peer == nullptr) {
      return ESP_ERR_NOT_FOUND;
    }
    handle = peer->conn_hdl;
  }
  return SendPassthroughByHandle(handle, key_code);
}

// Asks which notifications the peer offers. The answer starts the playback
// tracking.
void RequestCapabilities(esp_a2d_conn_hdl_t handle) {
  if (handle == ESP_A2D_INVALID_CONN_HDL) {
    return;
  }
  const esp_err_t err =
      esp_avrc_ct_send_get_rn_capabilities_cmd_by_handle(handle, NextTl());
  if (err != ESP_OK) {
    ESP_LOGW(kTag, "get capabilities handle=%u failed: %s",
             static_cast<unsigned>(handle), esp_err_to_name(err));
  }
}

// Registers for the next playback change of the peer.
void RegisterPlaybackNotification(esp_a2d_conn_hdl_t handle) {
  const esp_err_t err = esp_avrc_ct_send_register_notification_cmd_by_handle(
      handle, NextTl(), ESP_AVRC_RN_PLAY_STATUS_CHANGE, 0);
  if (err != ESP_OK) {
    ESP_LOGW(kTag, "playback notification handle=%u failed: %s",
             static_cast<unsigned>(handle), esp_err_to_name(err));
  }
}

// Asks for the current playback state. The stack hides the state a peer sends
// when it accepts a registration, so it has to be queried as well.
void RequestPlayStatus(esp_a2d_conn_hdl_t handle) {
  const esp_err_t err =
      esp_avrc_ct_send_get_play_status_cmd_by_handle(handle, NextTl());
  if (err != ESP_OK) {
    ESP_LOGW(kTag, "get play status handle=%u failed: %s",
             static_cast<unsigned>(handle), esp_err_to_name(err));
  }
}

void HandleCapabilities(esp_a2d_conn_hdl_t handle,
                        esp_avrc_rn_evt_cap_mask_t events) {
  const bool offered = esp_avrc_rn_evt_bit_mask_operation(
      ESP_AVRC_BIT_MASK_OP_TEST, &events, ESP_AVRC_RN_PLAY_STATUS_CHANGE);
  bool subscribe = false;
  {
    std::lock_guard<std::mutex> lock(state_mutex);
    CtPeer* peer = FindCtPeer(handle);
    if (peer == nullptr) {
      return;
    }
    // Capabilities can be answered twice, see AvrcCtCb().
    subscribe = offered && !peer->play_ntf;
    peer->play_ntf = peer->play_ntf || offered;
  }
  if (subscribe) {
    RegisterPlaybackNotification(handle);
  }
  RequestPlayStatus(handle);
}

void SetPlayback(esp_a2d_conn_hdl_t handle, esp_avrc_playback_stat_t playback) {
  {
    std::lock_guard<std::mutex> lock(state_mutex);
    CtPeer* peer = FindCtPeer(handle);
    if (peer == nullptr || peer->playback == playback) {
      return;
    }
    peer->playback = playback;
  }
  ESP_LOGI(kTag, "playback handle=%u state=%d", static_cast<unsigned>(handle),
           static_cast<int>(playback));
}

// Handles AVRCP controller connection and response events.
void AvrcCtCb(esp_avrc_ct_cb_event_t event, esp_avrc_ct_cb_param_t* param) {
  switch (event) {
    case ESP_AVRC_CT_CONNECTION_STATE_EVT: {
      char bda_str[18] = {0};
      BdaToStr(param->conn_stat.remote_bda, bda_str, sizeof(bda_str));
      esp_a2d_conn_hdl_t logged_hdl = param->conn_stat.conn_hdl;
      {
        std::lock_guard<std::mutex> lock(state_mutex);
        if (param->conn_stat.connected) {
          EnsureCtPeer(param->conn_stat.conn_hdl, param->conn_stat.remote_bda);
        } else {
          logged_hdl = ClearCtPeerForDisconnect(param->conn_stat.conn_hdl,
                                                param->conn_stat.remote_bda);
        }
        RefreshCtConnected();
      }
      ESP_LOGI(kTag, "CT %s handle=%u [%s]",
               param->conn_stat.connected ? "connected" : "disconnected",
               static_cast<unsigned>(logged_hdl), bda_str);
      if (param->conn_stat.connected) {
        RequestCapabilities(param->conn_stat.conn_hdl);
      }
      break;
    }
    case ESP_AVRC_CT_REMOTE_FEATURES_EVT:
      // The stack drops commands until it knows the peer features, which may
      // be after the connected event. Ask again now.
      RequestCapabilities(param->rmt_feats.conn_hdl);
      break;
    case ESP_AVRC_CT_GET_RN_CAPABILITIES_RSP_EVT:
      HandleCapabilities(param->get_rn_caps_rsp.conn_hdl,
                         param->get_rn_caps_rsp.evt_set);
      break;
    case ESP_AVRC_CT_CHANGE_NOTIFY_EVT:
      if (param->change_ntf.event_id == ESP_AVRC_RN_PLAY_STATUS_CHANGE) {
        SetPlayback(param->change_ntf.conn_hdl,
                    param->change_ntf.event_parameter.playback);
        // Only final responses arrive here, so this cannot loop. The query
        // covers a change between this response and the new registration.
        RegisterPlaybackNotification(param->change_ntf.conn_hdl);
        RequestPlayStatus(param->change_ntf.conn_hdl);
      }
      break;
    case ESP_AVRC_CT_PLAY_STATUS_RSP_EVT:
      SetPlayback(param->play_status_rsp.conn_hdl,
                  param->play_status_rsp.play_status);
      break;
    case ESP_AVRC_CT_SET_ABSOLUTE_VOLUME_RSP_EVT:
      ESP_LOGI(kTag, "peer handle=%u accepted volume=%u",
               static_cast<unsigned>(param->set_volume_rsp.conn_hdl),
               static_cast<unsigned>(param->set_volume_rsp.volume));
      break;
    case ESP_AVRC_CT_PASSTHROUGH_RSP_EVT:
      ESP_LOGI(kTag, "passthrough rsp handle=%u key=0x%x state=%d rsp=%d",
               static_cast<unsigned>(param->psth_rsp.conn_hdl),
               param->psth_rsp.key_code, param->psth_rsp.key_state,
               param->psth_rsp.rsp_code);
      break;
    default:
      ESP_LOGD(kTag, "CT event %d", event);
      break;
  }
}

// Maps an AVRCP absolute volume in 0..127 onto the codec range 0..100.
int CodecVolumeFromAvrcp(uint8_t volume) {
  if (volume > kAvrcpVolumeMax) {
    volume = kAvrcpVolumeMax;
  }
  return (static_cast<int>(volume) * kCodecVolumeMax) / kAvrcpVolumeMax;
}

// Maps a codec volume in 0..100 onto 0..127. Rounds up, so that
// CodecVolumeFromAvrcp() gives back the same codec volume.
uint8_t AvrcpVolumeFromCodec(int volume) {
  if (volume < 0) {
    volume = 0;
  } else if (volume > kCodecVolumeMax) {
    volume = kCodecVolumeMax;
  }
  return static_cast<uint8_t>((volume * kAvrcpVolumeMax + kCodecVolumeMax - 1) /
                              kCodecVolumeMax);
}

// Applies the peer absolute volume to the speaker output.
void ApplyPeerVolume(uint8_t volume) {
  if (volume > kAvrcpVolumeMax) {
    volume = kAvrcpVolumeMax;
  }
  current_volume = volume;
  AudioCodec* codec = Board::GetInstance().GetAudioCodec();
  if (codec == nullptr) {
    ESP_LOGW(kTag, "volume apply skipped, codec missing");
    return;
  }
  const int codec_volume = CodecVolumeFromAvrcp(volume);
  esp_err_t err = codec->SetOutputVolume(codec_volume);
  if (err != ESP_OK) {
    ESP_LOGW(kTag, "volume apply failed avrcp=%u codec=%d: %s",
             static_cast<unsigned>(volume), codec_volume, esp_err_to_name(err));
  }
}

// Tells one peer about a volume change made on this device, so that its own
// volume follows. A peer that controls our volume registered for the change
// and is answered once per registration. While its next registration is still
// on the way, the change stays pending. A peer that never registered gets a
// set-volume command instead, which it may reject.
void ReportVolume(esp_a2d_conn_hdl_t handle) {
  bool notify = false;
  uint8_t volume = 0;
  {
    std::lock_guard<std::mutex> lock(state_mutex);
    CtPeer* peer = FindCtPeer(handle);
    if (peer == nullptr || !peer->volume_dirty) {
      return;
    }
    if (peer->volume_ntf_used && !peer->volume_ntf) {
      return;
    }
    notify = peer->volume_ntf;
    volume = peer->volume;
    peer->volume_ntf = false;
    peer->volume_dirty = false;
  }
  esp_err_t err = ESP_OK;
  if (notify) {
    esp_avrc_rn_param_t rn_param = {};
    rn_param.volume = volume;
    err = esp_avrc_tg_send_rn_rsp_by_handle(handle, ESP_AVRC_RN_VOLUME_CHANGE,
                                            ESP_AVRC_RN_RSP_CHANGED, &rn_param);
  } else {
    err = esp_avrc_ct_send_set_absolute_volume_cmd_by_handle(handle, NextTl(),
                                                             volume);
  }
  ESP_LOGI(kTag, "volume=%u sent to handle=%u by %s: %s",
           static_cast<unsigned>(volume), static_cast<unsigned>(handle),
           notify ? "notification" : "command", esp_err_to_name(err));
}

// Answers a peer that wants to follow the volume of this device.
void HandleVolumeRegistration(esp_a2d_conn_hdl_t handle) {
  esp_avrc_rn_param_t rn_param = {};
  {
    std::lock_guard<std::mutex> lock(state_mutex);
    if (handle == ESP_A2D_INVALID_CONN_HDL) {
      handle = conn_hdl;
    }
    const CtPeer* peer = FindCtPeer(handle);
    rn_param.volume = peer != nullptr && peer->volume_valid
                          ? peer->volume
                          : current_volume.load();
  }
  if (handle == ESP_A2D_INVALID_CONN_HDL) {
    return;
  }
  esp_avrc_tg_send_rn_rsp_by_handle(handle, ESP_AVRC_RN_VOLUME_CHANGE,
                                    ESP_AVRC_RN_RSP_INTERIM, &rn_param);
  {
    // Only now may a change be sent, it has to follow the interim response.
    std::lock_guard<std::mutex> lock(state_mutex);
    CtPeer* peer = FindCtPeer(handle);
    if (peer != nullptr) {
      peer->volume_ntf = true;
      peer->volume_ntf_used = true;
    }
  }
  ReportVolume(handle);
}

// Remembers the volume of one peer and applies it if that peer is played.
void HandlePeerVolume(esp_a2d_conn_hdl_t handle, uint8_t volume) {
  bool apply = false;
  {
    std::lock_guard<std::mutex> lock(state_mutex);
    CtPeer* peer = FindCtPeer(handle);
    if (peer != nullptr) {
      peer->volume = volume;
      peer->volume_valid = true;
      peer->volume_dirty = false;
    }
    apply = handle == ESP_A2D_INVALID_CONN_HDL ||
            output_hdl == ESP_A2D_INVALID_CONN_HDL || handle == output_hdl;
  }
  if (apply) {
    ApplyPeerVolume(volume);
  }
  ESP_LOGI(kTag, "peer handle=%u set volume=%u%s",
           static_cast<unsigned>(handle), static_cast<unsigned>(volume),
           apply ? "" : " (saved, not playing)");
}

// Handles AVRCP target connection and absolute-volume events.
void AvrcTgCb(esp_avrc_tg_cb_event_t event, esp_avrc_tg_cb_param_t* param) {
  switch (event) {
    case ESP_AVRC_TG_CONNECTION_STATE_EVT: {
      char bda_str[18] = {0};
      BdaToStr(param->conn_stat.remote_bda, bda_str, sizeof(bda_str));
      esp_a2d_conn_hdl_t logged_hdl = param->conn_stat.conn_hdl;
      {
        std::lock_guard<std::mutex> lock(state_mutex);
        if (logged_hdl == ESP_A2D_INVALID_CONN_HDL) {
          CtPeer* peer = FindCtPeerByBda(param->conn_stat.remote_bda);
          if (peer != nullptr) {
            logged_hdl = peer->conn_hdl;
          }
        }
        if (param->conn_stat.connected) {
          tg_connected = true;
          // A peer may set its volume before CT reports the connection. Keep
          // an entry from here on, so that this volume is remembered.
          EnsureCtPeer(logged_hdl, param->conn_stat.remote_bda);
          RefreshCtConnected();
        } else {
          // TG teardown is per peer. Keep the remaining source if the other
          // device is still CT-connected.
          ClearCtPeerForDisconnect(param->conn_stat.conn_hdl,
                                   param->conn_stat.remote_bda);
          RefreshCtConnected();
          tg_connected = ct_connected;
        }
      }
      ESP_LOGI(kTag, "TG %s handle=%u [%s]",
               param->conn_stat.connected ? "connected" : "disconnected",
               static_cast<unsigned>(logged_hdl), bda_str);
      break;
    }
    case ESP_AVRC_TG_SET_ABSOLUTE_VOLUME_CMD_EVT:
      HandlePeerVolume(param->set_abs_vol.conn_hdl, param->set_abs_vol.volume);
      break;
    case ESP_AVRC_TG_REGISTER_NOTIFICATION_EVT:
      if (param->reg_ntf.event_id == ESP_AVRC_RN_VOLUME_CHANGE) {
        HandleVolumeRegistration(param->reg_ntf.conn_hdl);
      }
      break;
    default:
      ESP_LOGD(kTag, "TG event %d", event);
      break;
  }
}

}  // namespace

esp_err_t BtAvrcpInit(void) {
  if (inited) {
    return ESP_OK;
  }
  if (!BtGapIsStackReady()) {
    ESP_LOGE(kTag, "GAP stack is not ready");
    return ESP_ERR_INVALID_STATE;
  }

  // Peers that ask before setting a volume are told the real one.
  const AudioCodec* codec = Board::GetInstance().GetAudioCodec();
  if (codec != nullptr) {
    current_volume = AvrcpVolumeFromCodec(codec->OutputVolume());
  }

  esp_err_t err = esp_avrc_ct_register_callback(AvrcCtCb);
  if (err != ESP_OK) {
    return err;
  }
  err = esp_avrc_ct_init();
  if (err != ESP_OK) {
    return err;
  }

  err = esp_avrc_tg_register_callback(AvrcTgCb);
  if (err != ESP_OK) {
    return err;
  }
  err = esp_avrc_tg_init();
  if (err != ESP_OK) {
    return err;
  }

  esp_avrc_rn_evt_cap_mask_t evt_set = {};
  esp_avrc_rn_evt_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_SET, &evt_set,
                                     ESP_AVRC_RN_VOLUME_CHANGE);
  err = esp_avrc_tg_set_rn_evt_cap(&evt_set);
  if (err != ESP_OK) {
    return err;
  }

  inited = true;
  ESP_LOGI(kTag, "AVRCP CT/TG ready");
  return ESP_OK;
}

esp_err_t BtAvrcpDeinit(void) {
  if (!inited) {
    return ESP_OK;
  }
  esp_avrc_ct_deinit();
  esp_avrc_tg_deinit();
  inited = false;
  std::lock_guard<std::mutex> lock(state_mutex);
  ct_connected = false;
  tg_connected = false;
  for (int i = 0; i < kMaxCtPeers; ++i) {
    ct_peers[i] = CtPeer{};
  }
  return ESP_OK;
}

bool BtAvrcpIsConnected(void) {
  std::lock_guard<std::mutex> lock(state_mutex);
  return ct_connected || tg_connected;
}

esp_err_t BtAvrcpPlay(void) { return SendPassthrough(ESP_AVRC_PT_CMD_PLAY); }

esp_err_t BtAvrcpPause(void) { return SendPassthrough(ESP_AVRC_PT_CMD_PAUSE); }

esp_err_t BtAvrcpPlayByHandle(uint16_t conn_hdl) {
  esp_err_t err = SendPassthroughByHandle(conn_hdl, ESP_AVRC_PT_CMD_PLAY);
  if (err != ESP_OK) {
    ESP_LOGW(kTag, "play handle=%u failed: %s", static_cast<unsigned>(conn_hdl),
             esp_err_to_name(err));
  } else {
    ESP_LOGI(kTag, "play sent handle=%u", static_cast<unsigned>(conn_hdl));
  }
  return err;
}

esp_err_t BtAvrcpPauseByHandle(uint16_t conn_hdl) {
  esp_err_t err = SendPassthroughByHandle(conn_hdl, ESP_AVRC_PT_CMD_PAUSE);
  if (err != ESP_OK) {
    ESP_LOGW(kTag, "pause handle=%u failed: %s",
             static_cast<unsigned>(conn_hdl), esp_err_to_name(err));
  } else {
    ESP_LOGI(kTag, "pause sent handle=%u", static_cast<unsigned>(conn_hdl));
  }
  return err;
}

void BtAvrcpClearPeer(uint16_t handle) {
  std::lock_guard<std::mutex> lock(state_mutex);
  ClearCtPeer(FindCtPeer(handle));
  RefreshCtConnected();
}

void BtAvrcpSetOutputPeer(uint16_t handle) {
  uint8_t volume = 0;
  {
    std::lock_guard<std::mutex> lock(state_mutex);
    if (output_hdl == handle) {
      return;
    }
    output_hdl = handle;
    const CtPeer* peer = FindCtPeer(handle);
    if (peer == nullptr || !peer->volume_valid) {
      return;
    }
    volume = peer->volume;
  }
  ApplyPeerVolume(volume);
}

esp_err_t BtAvrcpTogglePlayPauseActive(void) {
  esp_a2d_conn_hdl_t handle = ESP_A2D_INVALID_CONN_HDL;
  esp_avrc_playback_stat_t playback = ESP_AVRC_PLAYBACK_ERROR;
  {
    std::lock_guard<std::mutex> lock(state_mutex);
    const CtPeer* peer = FindKeyTarget();
    if (peer == nullptr) {
      return ESP_ERR_NOT_FOUND;
    }
    handle = peer->conn_hdl;
    playback = peer->playback;
  }
  // Without a known state, an open audio stream is the best hint.
  const bool playing = playback == ESP_AVRC_PLAYBACK_ERROR
                           ? BtA2dpSinkIsStreaming()
                           : playback != ESP_AVRC_PLAYBACK_STOPPED &&
                                 playback != ESP_AVRC_PLAYBACK_PAUSED;
  const esp_err_t err =
      playing ? BtAvrcpPauseByHandle(handle) : BtAvrcpPlayByHandle(handle);
  if (err == ESP_OK) {
    // Assume it worked, so that a quick second press does the opposite and
    // peers without notifications can be toggled too.
    SetPlayback(handle,
                playing ? ESP_AVRC_PLAYBACK_PAUSED : ESP_AVRC_PLAYBACK_PLAYING);
  }
  return err;
}

esp_err_t BtAvrcpNextActive(void) {
  return SendPassthroughToKeyTarget(ESP_AVRC_PT_CMD_FORWARD);
}

esp_err_t BtAvrcpPrevActive(void) {
  return SendPassthroughToKeyTarget(ESP_AVRC_PT_CMD_BACKWARD);
}

esp_err_t BtAvrcpAdjustVolumeActive(int delta) {
  AudioCodec* codec = Board::GetInstance().GetAudioCodec();
  if (codec == nullptr) {
    return ESP_ERR_INVALID_STATE;
  }
  int codec_volume = codec->OutputVolume() + delta;
  if (codec_volume < 0) {
    codec_volume = 0;
  } else if (codec_volume > kCodecVolumeMax) {
    codec_volume = kCodecVolumeMax;
  }
  const esp_err_t err = codec->SetOutputVolume(codec_volume);
  if (err != ESP_OK) {
    return err;
  }
  const uint8_t volume = AvrcpVolumeFromCodec(codec_volume);
  current_volume = volume;

  esp_a2d_conn_hdl_t handle = ESP_A2D_INVALID_CONN_HDL;
  {
    std::lock_guard<std::mutex> lock(state_mutex);
    CtPeer* peer = FindKeyTarget();
    if (peer != nullptr) {
      handle = peer->conn_hdl;
      if (!peer->volume_valid || peer->volume != volume) {
        peer->volume = volume;
        peer->volume_valid = true;
        peer->volume_dirty = true;
      }
    }
  }
  ESP_LOGI(kTag, "local volume=%d avrcp=%u handle=%u", codec_volume,
           static_cast<unsigned>(volume), static_cast<unsigned>(handle));
  ReportVolume(handle);
  return ESP_OK;
}

esp_err_t BtAvrcpNext(void) { return SendPassthrough(ESP_AVRC_PT_CMD_FORWARD); }

esp_err_t BtAvrcpPrev(void) {
  return SendPassthrough(ESP_AVRC_PT_CMD_BACKWARD);
}

esp_err_t BtAvrcpVolumeUp(void) {
  return SendPassthrough(ESP_AVRC_PT_CMD_VOL_UP);
}

esp_err_t BtAvrcpVolumeDown(void) {
  return SendPassthrough(ESP_AVRC_PT_CMD_VOL_DOWN);
}

esp_err_t BtAvrcpSetAbsoluteVolume(uint8_t volume) {
  esp_a2d_conn_hdl_t handle = ESP_A2D_INVALID_CONN_HDL;
  {
    std::lock_guard<std::mutex> lock(state_mutex);
    if (!ct_connected) {
      return ESP_ERR_INVALID_STATE;
    }
    handle = conn_hdl;
  }
  if (volume > 127) {
    volume = 127;
  }
  current_volume = volume;
  return esp_avrc_ct_send_set_absolute_volume_cmd_by_handle(handle, NextTl(),
                                                            volume);
}

uint8_t BtAvrcpGetVolume(void) { return current_volume; }

}  // namespace twin_a2dp_sink
