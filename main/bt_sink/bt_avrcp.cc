#include "bt_avrcp.h"

#include <cstdint>
#include <cstdio>
#include <cstring>

#include <esp_a2dp_api.h>
#include <esp_avrc_api.h>
#include <esp_bt_defs.h>
#include <esp_err.h>
#include <esp_log.h>

#include "board.h"
#include "bt_gap.h"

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
};

bool inited = false;
bool ct_connected = false;
bool tg_connected = false;
uint8_t tl = 0;
uint8_t current_volume = 64;
esp_a2d_conn_hdl_t conn_hdl = ESP_A2D_INVALID_CONN_HDL;
// Peer being played, see BtAvrcpSetOutputPeer().
esp_a2d_conn_hdl_t output_hdl = ESP_A2D_INVALID_CONN_HDL;
CtPeer ct_peers[kMaxCtPeers];

// Returns the next AVRCP transaction label.
uint8_t NextTl(void) {
  tl = static_cast<uint8_t>((tl + 1) % (ESP_USER_AVRC_TRANS_LABEL_MAX + 1));
  return tl;
}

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
  if (!ct_connected) {
    return ESP_ERR_INVALID_STATE;
  }
  return SendPassthroughByHandle(conn_hdl, key_code);
}

// Handles AVRCP controller connection and response events.
void AvrcCtCb(esp_avrc_ct_cb_event_t event, esp_avrc_ct_cb_param_t* param) {
  switch (event) {
    case ESP_AVRC_CT_CONNECTION_STATE_EVT: {
      char bda_str[18] = {0};
      BdaToStr(param->conn_stat.remote_bda, bda_str, sizeof(bda_str));
      esp_a2d_conn_hdl_t logged_hdl = param->conn_stat.conn_hdl;
      if (param->conn_stat.connected) {
        EnsureCtPeer(param->conn_stat.conn_hdl, param->conn_stat.remote_bda);
        if (param->conn_stat.conn_hdl != ESP_A2D_INVALID_CONN_HDL) {
          conn_hdl = param->conn_stat.conn_hdl;
        }
      } else {
        logged_hdl = ClearCtPeerForDisconnect(param->conn_stat.conn_hdl,
                                              param->conn_stat.remote_bda);
      }
      RefreshCtConnected();
      ESP_LOGI(kTag, "CT %s handle=%u [%s]",
               param->conn_stat.connected ? "connected" : "disconnected",
               static_cast<unsigned>(logged_hdl), bda_str);
      break;
    }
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

// Applies the peer absolute volume to the speaker output.
void ApplyPeerVolume(uint8_t volume) {
  current_volume = volume > kAvrcpVolumeMax ? kAvrcpVolumeMax : volume;
  AudioCodec* codec = Board::GetInstance().GetAudioCodec();
  if (codec == nullptr) {
    ESP_LOGW(kTag, "volume apply skipped, codec missing");
    return;
  }
  const int codec_volume = CodecVolumeFromAvrcp(current_volume);
  esp_err_t err = codec->SetOutputVolume(codec_volume);
  if (err != ESP_OK) {
    ESP_LOGW(kTag, "volume apply failed avrcp=%u codec=%d: %s",
             static_cast<unsigned>(current_volume), codec_volume,
             esp_err_to_name(err));
  }
}

// Remembers the volume of one peer and applies it if that peer is played.
void HandlePeerVolume(esp_a2d_conn_hdl_t handle, uint8_t volume) {
  CtPeer* peer = FindCtPeer(handle);
  if (peer != nullptr) {
    peer->volume = volume;
    peer->volume_valid = true;
  }
  const bool apply = handle == ESP_A2D_INVALID_CONN_HDL ||
                     output_hdl == ESP_A2D_INVALID_CONN_HDL ||
                     handle == output_hdl;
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
      if (logged_hdl == ESP_A2D_INVALID_CONN_HDL) {
        CtPeer* peer = FindCtPeerByBda(param->conn_stat.remote_bda);
        if (peer != nullptr) {
          logged_hdl = peer->conn_hdl;
        }
      }
      if (param->conn_stat.connected) {
        tg_connected = true;
        if (logged_hdl != ESP_A2D_INVALID_CONN_HDL) {
          conn_hdl = logged_hdl;
        }
      } else {
        // TG teardown is per peer. Keep the remaining source if the other
        // device is still CT-connected.
        ClearCtPeerForDisconnect(param->conn_stat.conn_hdl,
                                 param->conn_stat.remote_bda);
        RefreshCtConnected();
        tg_connected = ct_connected;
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
        const esp_a2d_conn_hdl_t vol_hdl =
            param->reg_ntf.conn_hdl != ESP_A2D_INVALID_CONN_HDL
                ? param->reg_ntf.conn_hdl
                : conn_hdl;
        if (vol_hdl == ESP_A2D_INVALID_CONN_HDL) {
          break;
        }
        esp_avrc_rn_param_t rn_param = {};
        const CtPeer* peer = FindCtPeer(vol_hdl);
        rn_param.volume = peer != nullptr && peer->volume_valid
                              ? peer->volume
                              : current_volume;
        esp_avrc_tg_send_rn_rsp_by_handle(vol_hdl, ESP_AVRC_RN_VOLUME_CHANGE,
                                          ESP_AVRC_RN_RSP_INTERIM, &rn_param);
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
  ct_connected = false;
  tg_connected = false;
  for (int i = 0; i < kMaxCtPeers; ++i) {
    ct_peers[i] = CtPeer{};
  }
  return ESP_OK;
}

bool BtAvrcpIsConnected(void) { return ct_connected || tg_connected; }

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
  ClearCtPeer(FindCtPeer(handle));
  RefreshCtConnected();
}

void BtAvrcpSetOutputPeer(uint16_t handle) {
  if (output_hdl == handle) {
    return;
  }
  output_hdl = handle;
  const CtPeer* peer = FindCtPeer(handle);
  if (peer != nullptr && peer->volume_valid) {
    ApplyPeerVolume(peer->volume);
  }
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
  if (!ct_connected) {
    return ESP_ERR_INVALID_STATE;
  }
  if (volume > 127) {
    volume = 127;
  }
  current_volume = volume;
  return esp_avrc_ct_send_set_absolute_volume_cmd_by_handle(conn_hdl, NextTl(),
                                                            volume);
}

uint8_t BtAvrcpGetVolume(void) { return current_volume; }

}  // namespace twin_a2dp_sink
