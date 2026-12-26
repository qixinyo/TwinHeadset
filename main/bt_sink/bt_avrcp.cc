#include "bt_avrcp.h"

#include <stdint.h>

#include <esp_a2dp_api.h>
#include <esp_avrc_api.h>
#include <esp_err.h>
#include <esp_log.h>
#include <esp_timer.h>

#include "board.h"
#include "bt_gap.h"

namespace twin_a2dp_sink {

constexpr char kTag[] = "BtAvrcp";
constexpr int kMaxCtPeers = 2;
constexpr uint64_t kPollPeriodUs = 500000;
constexpr int64_t kPauseConfirmUs = 2000000;
constexpr int kAvrcpVolumeMax = 127;
constexpr int kCodecVolumeMax = 100;

namespace {

struct CtPeer {
  bool used = false;
  bool playback_valid = false;
  // After a local pause, PLAYING is ignored until the peer reports a
  // non-playing status. A later PLAYING edge is then a new start.
  bool paused_pending = false;
  int64_t paused_us = 0;
  uint8_t playback = 0xff;
  esp_a2d_conn_hdl_t conn_hdl = ESP_A2D_INVALID_CONN_HDL;
};

bool inited = false;
bool ct_connected = false;
bool tg_connected = false;
uint8_t tl = 0;
uint8_t current_volume = 64;
esp_a2d_conn_hdl_t conn_hdl = ESP_A2D_INVALID_CONN_HDL;
CtPeer ct_peers[kMaxCtPeers];
BtAvrcpPlaybackCb playback_cb = nullptr;
esp_timer_handle_t poll_timer = nullptr;

// Returns the next AVRCP transaction label.
uint8_t NextTl(void) {
  tl = static_cast<uint8_t>((tl + 1) % (ESP_USER_AVRC_TRANS_LABEL_MAX + 1));
  return tl;
}

CtPeer* FindCtPeer(esp_a2d_conn_hdl_t handle) {
  for (int i = 0; i < kMaxCtPeers; ++i) {
    if (ct_peers[i].used && ct_peers[i].conn_hdl == handle) {
      return &ct_peers[i];
    }
  }
  return nullptr;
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

void EnsureCtPeer(esp_a2d_conn_hdl_t handle) {
  if (handle == ESP_A2D_INVALID_CONN_HDL || FindCtPeer(handle) != nullptr) {
    return;
  }
  for (int i = 0; i < kMaxCtPeers; ++i) {
    if (!ct_peers[i].used) {
      ct_peers[i].used = true;
      ct_peers[i].conn_hdl = handle;
      return;
    }
  }
}

void ClearCtPeer(esp_a2d_conn_hdl_t handle) {
  CtPeer* peer = FindCtPeer(handle);
  if (peer != nullptr) {
    *peer = CtPeer{};
  }
}

void MarkPauseSent(esp_a2d_conn_hdl_t handle) {
  CtPeer* peer = FindCtPeer(handle);
  if (peer == nullptr) {
    return;
  }
  // Pause is not confirmed until the peer reports a non-playing status.
  peer->paused_pending = true;
  peer->paused_us = esp_timer_get_time();
}

void ClearPausePending(esp_a2d_conn_hdl_t handle) {
  CtPeer* peer = FindCtPeer(handle);
  if (peer != nullptr) {
    peer->paused_pending = false;
  }
}

void NotifyPlayback(esp_a2d_conn_hdl_t handle, uint8_t playback) {
  CtPeer* peer = FindCtPeer(handle);
  if (peer != nullptr && peer->paused_pending) {
    if (playback == ESP_AVRC_PLAYBACK_PLAYING) {
      const int64_t age_us = esp_timer_get_time() - peer->paused_us;
      if (age_us < kPauseConfirmUs) {
        // Stale PLAYING right after pause must not reverse the new source.
        return;
      }
      // Pause was not confirmed. A later PLAYING is treated as a new start
      // so the second phone play is not swallowed forever.
      ESP_LOGW(kTag, "pause unconfirmed handle=%u, accept playing",
               static_cast<unsigned>(handle));
    }
    peer->paused_pending = false;
  }
  const bool changed =
      peer == nullptr || !peer->playback_valid || peer->playback != playback;
  if (peer != nullptr) {
    peer->playback_valid = true;
    peer->playback = playback;
  }
  if (changed) {
    ESP_LOGI(kTag, "playback handle=%u status=%u",
             static_cast<unsigned>(handle), playback);
  }
  // Unchanged PLAYING is forwarded so the sink can retry Play for the
  // already selected source. The sink ignores it for source switching.
  if (playback_cb != nullptr &&
      (changed || playback == ESP_AVRC_PLAYBACK_PLAYING)) {
    playback_cb(handle, playback);
  }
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

void QueryPlayStatus(esp_a2d_conn_hdl_t handle) {
  esp_err_t err =
      esp_avrc_ct_send_get_play_status_cmd_by_handle(handle, NextTl());
  if (err != ESP_OK) {
    ESP_LOGW(kTag, "play status query handle=%u failed: %s",
             static_cast<unsigned>(handle), esp_err_to_name(err));
  }
}

void PollPlayStatus(void* /*arg*/) {
  for (int i = 0; i < kMaxCtPeers; ++i) {
    if (ct_peers[i].used) {
      QueryPlayStatus(ct_peers[i].conn_hdl);
    }
  }
}

// Handles AVRCP controller connection and response events.
void AvrcCtCb(esp_avrc_ct_cb_event_t event, esp_avrc_ct_cb_param_t* param) {
  switch (event) {
    case ESP_AVRC_CT_CONNECTION_STATE_EVT:
      if (param->conn_stat.connected) {
        EnsureCtPeer(param->conn_stat.conn_hdl);
        conn_hdl = param->conn_stat.conn_hdl;
        esp_avrc_ct_send_get_rn_capabilities_cmd_by_handle(
            param->conn_stat.conn_hdl, NextTl());
      } else {
        ClearCtPeer(param->conn_stat.conn_hdl);
      }
      RefreshCtConnected();
      ESP_LOGI(kTag, "CT %s handle=%u",
               param->conn_stat.connected ? "connected" : "disconnected",
               static_cast<unsigned>(param->conn_stat.conn_hdl));
      break;
    case ESP_AVRC_CT_PASSTHROUGH_RSP_EVT:
      ESP_LOGI(kTag, "passthrough rsp handle=%u key=0x%x state=%d rsp=%d",
               static_cast<unsigned>(param->psth_rsp.conn_hdl),
               param->psth_rsp.key_code, param->psth_rsp.key_state,
               param->psth_rsp.rsp_code);
      break;
    case ESP_AVRC_CT_GET_RN_CAPABILITIES_RSP_EVT: {
      const bool supported = esp_avrc_rn_evt_bit_mask_operation(
          ESP_AVRC_BIT_MASK_OP_TEST, &param->get_rn_caps_rsp.evt_set,
          ESP_AVRC_RN_PLAY_STATUS_CHANGE);
      ESP_LOGI(kTag, "rn cap handle=%u play_status=%d",
               static_cast<unsigned>(param->get_rn_caps_rsp.conn_hdl),
               supported ? 1 : 0);
      if (supported) {
        esp_avrc_ct_send_register_notification_cmd_by_handle(
            param->get_rn_caps_rsp.conn_hdl, NextTl(),
            ESP_AVRC_RN_PLAY_STATUS_CHANGE, 0);
      }
      QueryPlayStatus(param->get_rn_caps_rsp.conn_hdl);
      break;
    }
    case ESP_AVRC_CT_CHANGE_NOTIFY_EVT:
      ESP_LOGI(kTag, "notify handle=%u event=%d playback=%u",
               static_cast<unsigned>(param->change_ntf.conn_hdl),
               param->change_ntf.event_id,
               param->change_ntf.event_parameter.playback);
      if (param->change_ntf.event_id == ESP_AVRC_RN_PLAY_STATUS_CHANGE) {
        NotifyPlayback(param->change_ntf.conn_hdl,
                       param->change_ntf.event_parameter.playback);
        esp_avrc_ct_send_register_notification_cmd_by_handle(
            param->change_ntf.conn_hdl, NextTl(),
            ESP_AVRC_RN_PLAY_STATUS_CHANGE, 0);
      }
      break;
    case ESP_AVRC_CT_PLAY_STATUS_RSP_EVT:
      NotifyPlayback(param->play_status_rsp.conn_hdl,
                     param->play_status_rsp.play_status);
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

// Handles AVRCP target connection and absolute-volume events.
void AvrcTgCb(esp_avrc_tg_cb_event_t event, esp_avrc_tg_cb_param_t* param) {
  switch (event) {
    case ESP_AVRC_TG_CONNECTION_STATE_EVT:
      tg_connected = param->conn_stat.connected;
      if (tg_connected) {
        conn_hdl = param->conn_stat.conn_hdl;
      }
      ESP_LOGI(kTag, "TG %s handle=%u",
               tg_connected ? "connected" : "disconnected",
               static_cast<unsigned>(param->conn_stat.conn_hdl));
      break;
    case ESP_AVRC_TG_SET_ABSOLUTE_VOLUME_CMD_EVT:
      ApplyPeerVolume(param->set_abs_vol.volume);
      ESP_LOGI(kTag, "peer set volume=%u", current_volume);
      break;
    case ESP_AVRC_TG_REGISTER_NOTIFICATION_EVT:
      if (param->reg_ntf.event_id == ESP_AVRC_RN_VOLUME_CHANGE) {
        esp_avrc_rn_param_t rn_param = {};
        rn_param.volume = current_volume;
        esp_avrc_tg_send_rn_rsp_by_handle(conn_hdl, ESP_AVRC_RN_VOLUME_CHANGE,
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

  const esp_timer_create_args_t timer_args = {
      .callback = PollPlayStatus,
      .arg = nullptr,
      .dispatch_method = ESP_TIMER_TASK,
      .name = "avrcp_poll",
      .skip_unhandled_events = true,
  };
  err = esp_timer_create(&timer_args, &poll_timer);
  if (err != ESP_OK) {
    return err;
  }
  err = esp_timer_start_periodic(poll_timer, kPollPeriodUs);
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
  if (poll_timer != nullptr) {
    esp_timer_stop(poll_timer);
    esp_timer_delete(poll_timer);
    poll_timer = nullptr;
  }
  esp_avrc_ct_deinit();
  esp_avrc_tg_deinit();
  inited = false;
  ct_connected = false;
  tg_connected = false;
  playback_cb = nullptr;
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
    // A new Play cancels the stale-PLAYING filter so an immediate replay
    // is not swallowed.
    ClearPausePending(conn_hdl);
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
    MarkPauseSent(conn_hdl);
  }
  return err;
}

void BtAvrcpSetPlaybackCallback(BtAvrcpPlaybackCb cb) { playback_cb = cb; }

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
