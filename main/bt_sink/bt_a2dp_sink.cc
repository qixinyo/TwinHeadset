#include "bt_a2dp_sink.h"

#include <cinttypes>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include <esp_a2dp_api.h>
#include <esp_avrc_api.h>
#include <esp_bt_defs.h>
#include <esp_err.h>
#include <esp_log.h>
#include <esp_timer.h>

#include "audio_playback.h"
#include "bt_avrcp.h"
#include "bt_gap.h"

namespace twin_a2dp_sink {

constexpr char kTag[] = "BtA2dpSink";
constexpr int kMaxA2dpPeers = 2;
constexpr int kMaxSwitchRetries = 3;
constexpr int64_t kSwitchRetryUs = 1000000;
constexpr int64_t kStartRetryUs = 1500000;

namespace {

struct A2dpPeer {
  bool used = false;
  bool streaming = false;
  bool format_valid = false;
  bool playback_valid = false;
  uint8_t playback = 0xff;
  uint32_t sample_rate = 44100;
  int channel_count = 2;
  esp_a2d_conn_hdl_t conn_hdl = ESP_A2D_INVALID_CONN_HDL;
  esp_bd_addr_t bda = {0};
};

bool inited = false;
bool connected = false;
bool streaming = false;
uint32_t sample_rate = 44100;
int channel_count = 2;
uint32_t pcm_packets = 0;
uint32_t pcm_bytes = 0;
// Confirmed rendered source. Updated only after the stack acknowledges it,
// or immediately when a single connection cannot emit an active-device event.
esp_a2d_conn_hdl_t active_hdl = ESP_A2D_INVALID_CONN_HDL;
esp_a2d_conn_hdl_t pending_hdl = ESP_A2D_INVALID_CONN_HDL;
esp_a2d_conn_hdl_t format_hdl = ESP_A2D_INVALID_CONN_HDL;
int switch_retries = 0;
int64_t start_retry_us = 0;
A2dpPeer peers[kMaxA2dpPeers];
esp_timer_handle_t retry_timer = nullptr;

// Formats `bda` as a colon-separated address into `out`.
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

int ConnectedPeerCount() {
  int count = 0;
  for (int i = 0; i < kMaxA2dpPeers; ++i) {
    if (peers[i].used) {
      ++count;
    }
  }
  return count;
}

A2dpPeer* FindPeerByHandle(esp_a2d_conn_hdl_t conn_hdl) {
  if (conn_hdl == ESP_A2D_INVALID_CONN_HDL) {
    return nullptr;
  }
  for (int i = 0; i < kMaxA2dpPeers; ++i) {
    if (peers[i].used && peers[i].conn_hdl == conn_hdl) {
      return &peers[i];
    }
  }
  return nullptr;
}

A2dpPeer* FindPeerByBda(const uint8_t* bda) {
  for (int i = 0; i < kMaxA2dpPeers; ++i) {
    if (peers[i].used && BdaEqual(peers[i].bda, bda)) {
      return &peers[i];
    }
  }
  return nullptr;
}

A2dpPeer* AllocPeer() {
  for (int i = 0; i < kMaxA2dpPeers; ++i) {
    if (!peers[i].used) {
      return &peers[i];
    }
  }
  return nullptr;
}

// Codec config can arrive before the connected event. Keep the handle and
// address as soon as either one is known so the cached format is not lost.
A2dpPeer* EnsurePeer(const uint8_t* bda, esp_a2d_conn_hdl_t conn_hdl) {
  A2dpPeer* peer = nullptr;
  if (conn_hdl != ESP_A2D_INVALID_CONN_HDL) {
    peer = FindPeerByHandle(conn_hdl);
  }
  if (peer == nullptr && bda != nullptr) {
    peer = FindPeerByBda(bda);
  }
  if (peer == nullptr) {
    peer = AllocPeer();
  }
  if (peer == nullptr) {
    return nullptr;
  }
  peer->used = true;
  if (conn_hdl != ESP_A2D_INVALID_CONN_HDL) {
    peer->conn_hdl = conn_hdl;
  }
  if (bda != nullptr) {
    memcpy(peer->bda, bda, sizeof(peer->bda));
  }
  return peer;
}

void ClearPeer(A2dpPeer* peer) {
  if (peer == nullptr) {
    return;
  }
  *peer = A2dpPeer{};
}

// Returns the SBC sample rate in Hz encoded by `sbc`.
int SbcSampleRate(const esp_a2d_cie_sbc_t& sbc) {
  if (sbc.samp_freq & ESP_A2D_SBC_CIE_SF_48K) {
    return 48000;
  }
  if (sbc.samp_freq & ESP_A2D_SBC_CIE_SF_44K) {
    return 44100;
  }
  if (sbc.samp_freq & ESP_A2D_SBC_CIE_SF_32K) {
    return 32000;
  }
  return 16000;
}

// Returns the PCM channel count encoded by `sbc`.
int SbcChannelCount(const esp_a2d_cie_sbc_t& sbc) {
  if (sbc.ch_mode & ESP_A2D_SBC_CIE_CH_MODE_MONO) {
    return 1;
  }
  return 2;
}

void RefreshConnectedFlag() { connected = ConnectedPeerCount() > 0; }

void StopRetryTimer() {
  if (retry_timer != nullptr) {
    esp_timer_stop(retry_timer);
  }
}

void ArmRetryTimer() {
  if (retry_timer == nullptr) {
    return;
  }
  StopRetryTimer();
  esp_timer_start_once(retry_timer, kSwitchRetryUs);
}

bool PeerWantsPlayback(const A2dpPeer& peer) {
  return peer.streaming ||
         (peer.playback_valid && peer.playback == ESP_AVRC_PLAYBACK_PLAYING);
}

void ClearPendingSwitch() {
  pending_hdl = ESP_A2D_INVALID_CONN_HDL;
  switch_retries = 0;
  StopRetryTimer();
}

// Applies the cached codec of the confirmed output source.
void ApplyPeerFormat(const A2dpPeer& peer) {
  char bda_str[18] = {0};
  BdaToStr(peer.bda, bda_str, sizeof(bda_str));
  if (!peer.format_valid) {
    ESP_LOGW(kTag, "active source %s handle=%u has no cached codec", bda_str,
             static_cast<unsigned>(peer.conn_hdl));
    return;
  }
  if (format_hdl == peer.conn_hdl && sample_rate == peer.sample_rate &&
      channel_count == peer.channel_count) {
    return;
  }
  sample_rate = peer.sample_rate;
  channel_count = peer.channel_count;
  format_hdl = peer.conn_hdl;
  AudioPlaybackBeginSourceSwitch(static_cast<int>(sample_rate), channel_count);
  ESP_LOGI(kTag, "active source %s handle=%u rate=%" PRIu32 " channels=%d",
           bda_str, static_cast<unsigned>(peer.conn_hdl), sample_rate,
           channel_count);
}

void ConfirmOutput(A2dpPeer* peer) {
  if (peer == nullptr) {
    return;
  }
  const bool switched = active_hdl != peer->conn_hdl;
  active_hdl = peer->conn_hdl;
  ClearPendingSwitch();
  streaming = peer->streaming;
  if (switched || format_hdl != peer->conn_hdl) {
    ApplyPeerFormat(*peer);
  }
}

void ClearOutput() {
  active_hdl = ESP_A2D_INVALID_CONN_HDL;
  format_hdl = ESP_A2D_INVALID_CONN_HDL;
  streaming = false;
  ClearPendingSwitch();
  AudioPlaybackFlush();
}

A2dpPeer* FindStreamingPeerExcept(esp_a2d_conn_hdl_t conn_hdl) {
  for (int i = 0; i < kMaxA2dpPeers; ++i) {
    if (peers[i].used && peers[i].streaming && peers[i].conn_hdl != conn_hdl) {
      return &peers[i];
    }
  }
  return nullptr;
}

A2dpPeer* FindConnectedPeerExcept(esp_a2d_conn_hdl_t conn_hdl) {
  for (int i = 0; i < kMaxA2dpPeers; ++i) {
    if (peers[i].used && peers[i].conn_hdl != ESP_A2D_INVALID_CONN_HDL &&
        peers[i].conn_hdl != conn_hdl) {
      return &peers[i];
    }
  }
  return nullptr;
}

void IssueSetActive(A2dpPeer* peer) {
  if (peer == nullptr || peer->conn_hdl == ESP_A2D_INVALID_CONN_HDL) {
    return;
  }
  esp_err_t err = esp_a2d_sink_set_active_device(peer->conn_hdl);
  if (err != ESP_OK) {
    ESP_LOGW(kTag, "set active request failed: %s handle=%u",
             esp_err_to_name(err), static_cast<unsigned>(peer->conn_hdl));
    ArmRetryTimer();
    return;
  }
  ESP_LOGI(kTag, "set active requested handle=%u",
           static_cast<unsigned>(peer->conn_hdl));
}

// Selects `peer` as the next rendered source. Format stays unchanged until
// the stack confirms the selection.
void RequestSwitch(A2dpPeer* peer) {
  if (peer == nullptr || peer->conn_hdl == ESP_A2D_INVALID_CONN_HDL) {
    return;
  }
  if (pending_hdl == peer->conn_hdl) {
    return;
  }
  if (active_hdl == peer->conn_hdl && pending_hdl == ESP_A2D_INVALID_CONN_HDL) {
    return;
  }
  pending_hdl = peer->conn_hdl;
  switch_retries = 0;
  start_retry_us = esp_timer_get_time();
  ESP_LOGI(kTag, "switch request handle=%u active=%u",
           static_cast<unsigned>(peer->conn_hdl),
           static_cast<unsigned>(active_hdl));
  IssueSetActive(peer);
}

void RetryPendingSwitch() {
  A2dpPeer* peer = FindPeerByHandle(pending_hdl);
  if (peer == nullptr || !PeerWantsPlayback(*peer)) {
    ClearPendingSwitch();
    return;
  }
  if (switch_retries >= kMaxSwitchRetries) {
    ESP_LOGW(kTag, "switch retries exhausted handle=%u",
             static_cast<unsigned>(pending_hdl));
    ClearPendingSwitch();
    return;
  }
  ++switch_retries;
  ESP_LOGW(kTag, "retry set active handle=%u attempt=%d",
           static_cast<unsigned>(peer->conn_hdl), switch_retries);
  IssueSetActive(peer);
}

// Asks one handle to start when AVRCP reports PLAYING but the stream has
// not started. The stack already sends Play for an idle set-active target,
// so this only fills a still-missing start.
void RequestStreamStart(A2dpPeer* peer) {
  if (peer == nullptr || peer->streaming) {
    return;
  }
  if (peer->conn_hdl != active_hdl && peer->conn_hdl != pending_hdl) {
    return;
  }
  const int64_t now_us = esp_timer_get_time();
  if (start_retry_us != 0 && (now_us - start_retry_us) < kStartRetryUs) {
    return;
  }
  start_retry_us = now_us;
  ESP_LOGI(kTag, "request stream start handle=%u",
           static_cast<unsigned>(peer->conn_hdl));
  BtAvrcpPlayByHandle(peer->conn_hdl);
  esp_err_t err =
      esp_a2d_media_ctrl_by_handle(peer->conn_hdl, ESP_A2D_MEDIA_CTRL_START);
  if (err != ESP_OK) {
    ESP_LOGW(kTag, "media start handle=%u failed: %s",
             static_cast<unsigned>(peer->conn_hdl), esp_err_to_name(err));
  }
}

void CancelPeerStart(A2dpPeer* peer) {
  if (peer == nullptr) {
    return;
  }
  if (pending_hdl == peer->conn_hdl) {
    ClearPendingSwitch();
  }
  if (peer->conn_hdl == active_hdl) {
    start_retry_us = 0;
  }
}

// AVRCP play-status fallback. Only a rising PLAYING edge is a new start.
void OnPeerPlayback(uint16_t conn_hdl, uint8_t playback) {
  A2dpPeer* peer = FindPeerByHandle(conn_hdl);
  if (peer == nullptr) {
    return;
  }
  const bool rising =
      playback == ESP_AVRC_PLAYBACK_PLAYING &&
      (!peer->playback_valid || peer->playback != ESP_AVRC_PLAYBACK_PLAYING);
  peer->playback_valid = true;
  peer->playback = playback;
  ESP_LOGI(kTag, "peer playback handle=%u status=%u active=%u streaming=%d",
           static_cast<unsigned>(conn_hdl), playback,
           static_cast<unsigned>(active_hdl), streaming ? 1 : 0);
  if (playback != ESP_AVRC_PLAYBACK_PLAYING) {
    // Manual pause or stop must not wake the other connected source.
    CancelPeerStart(peer);
    if (peer->conn_hdl == active_hdl) {
      streaming = false;
      if (!peer->streaming) {
        AudioPlaybackFlush();
      }
    }
    return;
  }
  if (peer->streaming && peer->conn_hdl == active_hdl) {
    return;
  }
  if (!rising) {
    RequestStreamStart(peer);
    return;
  }
  if (peer->conn_hdl != active_hdl) {
    RequestSwitch(peer);
    return;
  }
  RequestStreamStart(peer);
}

void OnRetryTimer(void* /*arg*/) {
  if (pending_hdl != ESP_A2D_INVALID_CONN_HDL) {
    RetryPendingSwitch();
  }
}

// Hands the playback path to the other connected source after a disconnect.
void HandOverFrom(esp_a2d_conn_hdl_t stopped_hdl) {
  A2dpPeer* other = FindStreamingPeerExcept(stopped_hdl);
  if (other == nullptr) {
    other = FindConnectedPeerExcept(stopped_hdl);
  }
  if (other == nullptr) {
    ClearOutput();
    return;
  }
  ESP_LOGI(kTag, "hand over to handle=%u streaming=%d",
           static_cast<unsigned>(other->conn_hdl), other->streaming ? 1 : 0);
  active_hdl = ESP_A2D_INVALID_CONN_HDL;
  streaming = other->streaming;
  RequestSwitch(other);
  if (ConnectedPeerCount() < 2) {
    ConfirmOutput(other);
  }
}

void HandleAudioStarted(A2dpPeer* peer) {
  if (peer == nullptr) {
    return;
  }
  peer->streaming = true;
  start_retry_us = 0;
  ESP_LOGI(kTag, "stream start handle=%u active=%u pending=%u",
           static_cast<unsigned>(peer->conn_hdl),
           static_cast<unsigned>(active_hdl),
           static_cast<unsigned>(pending_hdl));
  // An accepted START means the stack already rendered this source.
  ConfirmOutput(peer);
}

void HandleAudioStopped(A2dpPeer* peer) {
  if (peer == nullptr) {
    return;
  }
  peer->streaming = false;
  CancelPeerStart(peer);
  // A late stop from the displaced source must not clear the new source.
  if (peer->conn_hdl != active_hdl && peer->conn_hdl != pending_hdl) {
    return;
  }
  if (peer->conn_hdl == pending_hdl && peer->conn_hdl != active_hdl) {
    ClearPendingSwitch();
    return;
  }
  streaming = false;
  AudioPlaybackFlush();
}

// Handles A2DP connection, audio, codec, and active-source events.
void A2dpCb(esp_a2d_cb_event_t event, esp_a2d_cb_param_t* param) {
  switch (event) {
    case ESP_A2D_CONNECTION_STATE_EVT: {
      const uint8_t* bda = param->conn_stat.remote_bda;
      char bda_str[18] = {0};
      BdaToStr(bda, bda_str, sizeof(bda_str));
      ESP_LOGI(kTag, "connection state=%d handle=%u [%s]",
               param->conn_stat.state,
               static_cast<unsigned>(param->conn_stat.conn_hdl), bda_str);
      if (param->conn_stat.state == ESP_A2D_CONNECTION_STATE_CONNECTING ||
          param->conn_stat.state == ESP_A2D_CONNECTION_STATE_CONNECTED) {
        A2dpPeer* peer = EnsurePeer(bda, param->conn_stat.conn_hdl);
        if (peer == nullptr) {
          ESP_LOGW(kTag, "no free A2DP peer slot for %s", bda_str);
          break;
        }
        if (param->conn_stat.state == ESP_A2D_CONNECTION_STATE_CONNECTED) {
          RefreshConnectedFlag();
          if (active_hdl == ESP_A2D_INVALID_CONN_HDL) {
            ConfirmOutput(peer);
          } else if (peer->format_valid && peer->conn_hdl == active_hdl) {
            ApplyPeerFormat(*peer);
          }
        }
      } else if (param->conn_stat.state ==
                 ESP_A2D_CONNECTION_STATE_DISCONNECTED) {
        A2dpPeer* peer = FindPeerByHandle(param->conn_stat.conn_hdl);
        if (peer == nullptr) {
          peer = FindPeerByBda(bda);
        }
        const esp_a2d_conn_hdl_t left_hdl =
            peer != nullptr ? peer->conn_hdl : param->conn_stat.conn_hdl;
        const bool rendered_left =
            left_hdl == active_hdl || left_hdl == pending_hdl;
        if (left_hdl == pending_hdl) {
          ClearPendingSwitch();
        }
        ClearPeer(peer);
        RefreshConnectedFlag();
        if (!connected) {
          ClearOutput();
        } else if (rendered_left) {
          HandOverFrom(left_hdl);
        }
      }
      break;
    }
    case ESP_A2D_AUDIO_STATE_EVT: {
      const uint8_t* bda = param->audio_stat.remote_bda;
      char bda_str[18] = {0};
      BdaToStr(bda, bda_str, sizeof(bda_str));
      A2dpPeer* peer = EnsurePeer(bda, param->audio_stat.conn_hdl);
      const bool started =
          param->audio_stat.state == ESP_A2D_AUDIO_STATE_STARTED;
      ESP_LOGI(kTag, "audio state=%d handle=%u [%s] active=%u streaming=%d",
               param->audio_stat.state,
               static_cast<unsigned>(param->audio_stat.conn_hdl), bda_str,
               static_cast<unsigned>(active_hdl), streaming ? 1 : 0);
      if (started) {
        HandleAudioStarted(peer);
        pcm_packets = 0;
        pcm_bytes = 0;
      } else {
        HandleAudioStopped(peer);
      }
      break;
    }
    case ESP_A2D_AUDIO_CFG_EVT: {
      A2dpPeer* peer =
          EnsurePeer(param->audio_cfg.remote_bda, param->audio_cfg.conn_hdl);
      uint32_t cfg_rate = sample_rate;
      int cfg_channels = channel_count;
      if (param->audio_cfg.mcc.type == ESP_A2D_MCT_SBC) {
        cfg_rate = static_cast<uint32_t>(
            SbcSampleRate(param->audio_cfg.mcc.cie.sbc_info));
        cfg_channels = SbcChannelCount(param->audio_cfg.mcc.cie.sbc_info);
      }
      if (peer != nullptr) {
        peer->sample_rate = cfg_rate;
        peer->channel_count = cfg_channels;
        peer->format_valid = true;
      }
      char bda_str[18] = {0};
      BdaToStr(param->audio_cfg.remote_bda, bda_str, sizeof(bda_str));
      ESP_LOGI(kTag,
               "codec cfg handle=%u [%s] type=%d sample_rate=%" PRIu32
               " channels=%d",
               static_cast<unsigned>(param->audio_cfg.conn_hdl), bda_str,
               param->audio_cfg.mcc.type, cfg_rate, cfg_channels);
      // A later source only caches its format until it becomes active.
      if (peer != nullptr &&
          (active_hdl == ESP_A2D_INVALID_CONN_HDL ||
           peer->conn_hdl == active_hdl) &&
          pending_hdl == ESP_A2D_INVALID_CONN_HDL) {
        if (active_hdl == ESP_A2D_INVALID_CONN_HDL) {
          active_hdl = peer->conn_hdl;
        }
        ApplyPeerFormat(*peer);
      }
      break;
    }
    case ESP_A2D_SNK_ACTIVE_DEVICE_EVT: {
      const auto& active = param->a2d_snk_active_device;
      char bda_str[18] = {0};
      BdaToStr(active.remote_bda, bda_str, sizeof(bda_str));
      if (active.status != ESP_BT_STATUS_SUCCESS) {
        ESP_LOGW(kTag, "set active failed status=%d handle=%u [%s]",
                 active.status, static_cast<unsigned>(active.conn_hdl),
                 bda_str);
        if (pending_hdl == active.conn_hdl ||
            pending_hdl == ESP_A2D_INVALID_CONN_HDL) {
          if (pending_hdl == ESP_A2D_INVALID_CONN_HDL) {
            pending_hdl = active.conn_hdl;
          }
          ArmRetryTimer();
        }
        break;
      }
      if (!active.active) {
        ESP_LOGI(kTag, "no A2DP source is being rendered");
        // Manual pause, suspend, or a cleared selection must not select
        // the idle peer or send it Play.
        if (pending_hdl == ESP_A2D_INVALID_CONN_HDL) {
          streaming = false;
          AudioPlaybackFlush();
        }
        break;
      }
      A2dpPeer* peer = EnsurePeer(active.remote_bda, active.conn_hdl);
      ESP_LOGI(kTag, "rendered source handle=%u [%s]",
               static_cast<unsigned>(active.conn_hdl), bda_str);
      if (peer != nullptr && pending_hdl != ESP_A2D_INVALID_CONN_HDL &&
          pending_hdl != peer->conn_hdl && !peer->streaming) {
        // A newer switch is already in flight. Ignore a stale idle selection.
        break;
      }
      ConfirmOutput(peer);
      break;
    }
    case ESP_A2D_PROF_STATE_EVT:
      ESP_LOGI(kTag, "profile %s",
               param->a2d_prof_stat.init_state == ESP_A2D_INIT_SUCCESS
                   ? "init"
                   : "deinit");
      if (param->a2d_prof_stat.init_state == ESP_A2D_INIT_SUCCESS) {
        esp_a2d_sink_get_delay_value();
      }
      break;
    case ESP_A2D_SNK_GET_DELAY_VALUE_EVT:
      esp_a2d_sink_set_delay_value(param->a2d_get_delay_value_stat.delay_value +
                                   50);
      break;
    case ESP_A2D_MEDIA_CTRL_ACK_EVT:
      ESP_LOGI(kTag, "media ctrl ack handle=%u cmd=%d status=%d",
               static_cast<unsigned>(param->media_ctrl_stat.conn_hdl),
               param->media_ctrl_stat.cmd, param->media_ctrl_stat.status);
      break;
    default:
      ESP_LOGD(kTag, "A2DP event %d", event);
      break;
  }
}

// Copies decoded PCM into the playback path. The callback buffer is reused
// by the Bluetooth stack after this function returns. The stack only delivers
// PCM from the currently rendered source.
void A2dpDataCb(const uint8_t* data, uint32_t len) {
  if (data == nullptr || len == 0) {
    return;
  }

  ++pcm_packets;
  pcm_bytes += len;
  esp_err_t err = AudioPlaybackPushPcm(data, len);
  if (err != ESP_OK && err != ESP_ERR_NO_MEM) {
    ESP_LOGW(kTag, "playback push failed: %s", esp_err_to_name(err));
  }
  if ((pcm_packets % 100) == 0) {
    ESP_LOGI(kTag, "PCM packets=%" PRIu32 " bytes=%" PRIu32 " rate=%" PRIu32,
             pcm_packets, pcm_bytes, sample_rate);
  }
}

}  // namespace

esp_err_t BtA2dpSinkInit(void) {
  if (inited) {
    return ESP_OK;
  }
  if (!BtGapIsStackReady()) {
    ESP_LOGE(kTag, "GAP stack is not ready");
    return ESP_ERR_INVALID_STATE;
  }

  esp_err_t err = esp_a2d_register_callback(A2dpCb);
  if (err != ESP_OK) {
    return err;
  }

  err = esp_a2d_sink_init();
  if (err != ESP_OK) {
    ESP_LOGE(kTag, "sink init failed: %s", esp_err_to_name(err));
    return err;
  }

  err = esp_a2d_sink_register_data_callback(A2dpDataCb);
  if (err != ESP_OK) {
    return err;
  }

  const esp_timer_create_args_t timer_args = {
      .callback = OnRetryTimer,
      .arg = nullptr,
      .dispatch_method = ESP_TIMER_TASK,
      .name = "a2dp_retry",
      .skip_unhandled_events = true,
  };
  err = esp_timer_create(&timer_args, &retry_timer);
  if (err != ESP_OK) {
    ESP_LOGE(kTag, "retry timer create failed: %s", esp_err_to_name(err));
    return err;
  }

  BtAvrcpSetPlaybackCallback(OnPeerPlayback);
  inited = true;
  ESP_LOGI(kTag, "A2DP Sink ready");
  return ESP_OK;
}

esp_err_t BtA2dpSinkDeinit(void) {
  if (!inited) {
    return ESP_OK;
  }
  StopRetryTimer();
  if (retry_timer != nullptr) {
    esp_timer_delete(retry_timer);
    retry_timer = nullptr;
  }
  for (int i = 0; i < kMaxA2dpPeers; ++i) {
    if (peers[i].used && peers[i].conn_hdl != ESP_A2D_INVALID_CONN_HDL) {
      esp_a2d_sink_disconnect_by_handle(peers[i].conn_hdl);
    }
    ClearPeer(&peers[i]);
  }
  BtAvrcpSetPlaybackCallback(nullptr);
  esp_a2d_sink_deinit();
  inited = false;
  connected = false;
  streaming = false;
  active_hdl = ESP_A2D_INVALID_CONN_HDL;
  pending_hdl = ESP_A2D_INVALID_CONN_HDL;
  format_hdl = ESP_A2D_INVALID_CONN_HDL;
  AudioPlaybackFlush();
  return ESP_OK;
}

bool BtA2dpSinkIsConnected(void) { return connected; }

bool BtA2dpSinkIsStreaming(void) { return streaming; }

uint32_t BtA2dpSinkSampleRate(void) { return sample_rate; }

uint32_t BtA2dpSinkPcmPackets(void) { return pcm_packets; }

uint32_t BtA2dpSinkPcmBytes(void) { return pcm_bytes; }

}  // namespace twin_a2dp_sink
