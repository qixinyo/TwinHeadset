// Hands-Free Profile client state machine, call control, and SCO audio bridge.

#include "bt_hf_client.h"

#include <atomic>
#include <cinttypes>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <mutex>

#include <esp_bt_defs.h>
#include <esp_err.h>
#include <esp_hf_client_api.h>
#include <esp_log.h>
#include <esp_timer.h>

#include "bt_a2dp_sink.h"
#include "bt_sink.h"

namespace twin_a2dp_sink {

constexpr char kTag[] = "BtHfp";
constexpr esp_hf_sync_conn_hdl_t kInvalidSyncHandle = 0xFFFF;
// How long to wait for the phone to confirm an answer with call=1 after ATA,
// or after callsetup returns to idle before call=1 arrives.
constexpr int64_t kAnswerGraceUs = 1500LL * 1000LL;

namespace {

// State shared with the Bluetooth callbacks. All fields are guarded by
// g_state_mutex; audio tasks read the atomics without taking the lock.
struct HfCallState {
  bool inited = false;
  bool slc_connected = false;
  esp_bd_addr_t peer_bda = {};
  esp_hf_call_status_t call_status = ESP_HF_CALL_STATUS_NO_CALLS;
  esp_hf_call_setup_status_t call_setup = ESP_HF_CALL_SETUP_STATUS_IDLE;
  bool answering = false;
  bool in_band_ring = false;
  bool ring_suppressed = false;
  bool audio_connected = false;
  esp_hf_sync_conn_hdl_t sync_handle = kInvalidSyncHandle;
  uint16_t preferred_frame_size = 0;
  int audio_sample_rate = 8000;
  BtHfCallState call_state = kHfCallStateIdle;
  bool route_active = false;
  uint32_t ring_count = 0;
  esp_timer_handle_t answer_timer = nullptr;
};

std::mutex g_state_mutex;
HfCallState g_state;

std::atomic<bool> g_slc_connected{false};
std::atomic<BtHfCallState> g_call_state{kHfCallStateIdle};
std::atomic<bool> g_route_active{false};
std::atomic<bool> g_audio_connected{false};
std::atomic<bool> g_in_band_ring{false};
std::atomic<bool> g_local_ring_active{false};
std::atomic<uint16_t> g_preferred_frame_size{0};
std::atomic<int> g_audio_sample_rate{8000};
std::atomic<esp_hf_sync_conn_hdl_t> g_sync_handle{kInvalidSyncHandle};
std::atomic<BtHfAudioDataCallback> g_audio_data_callback{nullptr};

// Formats `bda` as a colon-separated address into `out`.
void FormatBda(const uint8_t* bda, char* out, size_t out_size) {
  if (out == nullptr || out_size == 0) {
    return;
  }
  if (bda == nullptr || out_size < 18) {
    out[0] = '\0';
    return;
  }
  snprintf(out, out_size, "%02x:%02x:%02x:%02x:%02x:%02x",
           static_cast<unsigned>(bda[0]), static_cast<unsigned>(bda[1]),
           static_cast<unsigned>(bda[2]), static_cast<unsigned>(bda[3]),
           static_cast<unsigned>(bda[4]), static_cast<unsigned>(bda[5]));
}

bool BdaEqual(const uint8_t* left, const uint8_t* right) {
  return left != nullptr && right != nullptr &&
         memcmp(left, right, sizeof(esp_bd_addr_t)) == 0;
}

const char* StateName(BtHfCallState state) {
  switch (state) {
    case kHfCallStateIdle:
      return "idle";
    case kHfCallStateRinging:
      return "ringing";
    case kHfCallStateAnswering:
      return "answering";
    case kHfCallStateActive:
      return "active";
  }
  return "unknown";
}

void PublishStateLocked() {
  g_slc_connected.store(g_state.slc_connected);
  g_call_state.store(g_state.call_state);
  g_route_active.store(g_state.route_active);
  g_audio_connected.store(g_state.audio_connected);
  g_in_band_ring.store(g_state.in_band_ring);
  g_local_ring_active.store(g_state.slc_connected &&
                            g_state.call_state == kHfCallStateRinging &&
                            !g_state.in_band_ring && !g_state.ring_suppressed);
  g_preferred_frame_size.store(g_state.preferred_frame_size);
  g_audio_sample_rate.store(g_state.audio_sample_rate);
  g_sync_handle.store(g_state.sync_handle);
}

void StopAnswerGraceTimerLocked() {
  if (g_state.answer_timer != nullptr) {
    esp_timer_stop(g_state.answer_timer);
  }
}

void StartAnswerGraceTimerLocked() {
  if (g_state.answer_timer == nullptr) {
    return;
  }
  esp_timer_stop(g_state.answer_timer);
  const esp_err_t err =
      esp_timer_start_once(g_state.answer_timer, kAnswerGraceUs);
  if (err != ESP_OK) {
    ESP_LOGW(kTag, "answer grace timer start failed: %s", esp_err_to_name(err));
  }
}

BtHfCallState ComputeStateLocked() {
  if (!g_state.slc_connected) {
    return kHfCallStateIdle;
  }
  // An active call wins over a lingering callsetup indicator, and confirms
  // that an answer request has completed.
  if (g_state.call_status == ESP_HF_CALL_STATUS_CALL_IN_PROGRESS) {
    return kHfCallStateActive;
  }
  if (g_state.answering) {
    return kHfCallStateAnswering;
  }
  if (g_state.call_setup == ESP_HF_CALL_SETUP_STATUS_INCOMING) {
    return kHfCallStateRinging;
  }
  if (g_state.call_setup == ESP_HF_CALL_SETUP_STATUS_OUTGOING_DIALING ||
      g_state.call_setup == ESP_HF_CALL_SETUP_STATUS_OUTGOING_ALERTING) {
    return kHfCallStateAnswering;
  }
  return kHfCallStateIdle;
}

// Recomputes the call state and runs media preemption on route transitions.
// HFP events arrive on the Bluetooth host task, the same task as the A2DP
// callbacks, so the A2DP peer table is accessed on that task. The answer grace
// timer is the only other caller and A2DP route hooks are protected by their
// own lock.
void ApplyStateLocked(const char* reason) {
  if (g_state.call_status == ESP_HF_CALL_STATUS_CALL_IN_PROGRESS &&
      g_state.answering) {
    g_state.answering = false;
  }
  const BtHfCallState previous = g_state.call_state;
  const bool previous_route = g_state.route_active;
  g_state.call_state = ComputeStateLocked();
  g_state.route_active = g_state.call_state != kHfCallStateIdle;
  if (g_state.call_state == kHfCallStateIdle) {
    g_state.ring_suppressed = false;
  }
  PublishStateLocked();

  if (g_state.call_state != previous ||
      g_state.route_active != previous_route) {
    ESP_LOGI(kTag, "call state %s -> %s route=%s (%s)", StateName(previous),
             StateName(g_state.call_state), g_state.route_active ? "on" : "off",
             reason);
    if (g_state.route_active && !previous_route) {
      BtA2dpSinkEnterCallRoute();
    } else if (!g_state.route_active && previous_route) {
      BtA2dpSinkExitCallRoute();
    }
  }

  if (g_state.route_active && g_state.answering) {
    StartAnswerGraceTimerLocked();
  } else {
    StopAnswerGraceTimerLocked();
  }
}

void HandleRingIndication() {
  std::lock_guard<std::mutex> lock(g_state_mutex);
  if (!g_state.slc_connected) {
    return;
  }
  ++g_state.ring_count;
  if (g_state.ring_count == 1 || (g_state.ring_count % 20) == 0) {
    ESP_LOGI(kTag, "ring indication count=%" PRIu32 " state=%s",
             g_state.ring_count, StateName(g_state.call_state));
  }
}

void HandleConnectionState(const esp_hf_client_cb_param_t* param) {
  char bda[18] = {0};
  FormatBda(param->conn_stat.remote_bda, bda, sizeof(bda));
  const esp_hf_client_connection_state_t state = param->conn_stat.state;
  std::lock_guard<std::mutex> lock(g_state_mutex);

  if (state == ESP_HF_CLIENT_CONNECTION_STATE_SLC_CONNECTED) {
    if (g_state.slc_connected &&
        !BdaEqual(g_state.peer_bda, param->conn_stat.remote_bda)) {
      char owner[18] = {0};
      FormatBda(g_state.peer_bda, owner, sizeof(owner));
      ESP_LOGW(kTag, "second HFP SLC from %s rejected, call device is %s", bda,
               owner);
      esp_bd_addr_t reject_bda = {};
      memcpy(reject_bda, param->conn_stat.remote_bda, sizeof(reject_bda));
      esp_hf_client_disconnect(reject_bda);
      return;
    }
    if (!g_state.slc_connected) {
      g_state.slc_connected = true;
      memcpy(g_state.peer_bda, param->conn_stat.remote_bda,
             sizeof(g_state.peer_bda));
      g_state.call_status = ESP_HF_CALL_STATUS_NO_CALLS;
      g_state.call_setup = ESP_HF_CALL_SETUP_STATUS_IDLE;
      g_state.answering = false;
      g_state.in_band_ring = false;
      g_state.ring_suppressed = false;
      g_state.ring_count = 0;
      ESP_LOGI(kTag, "HFP call device is %s", bda);
    }
    PublishStateLocked();
    ApplyStateLocked("slc connected");
    return;
  }

  if (state == ESP_HF_CLIENT_CONNECTION_STATE_DISCONNECTED) {
    if (!g_state.slc_connected ||
        !BdaEqual(g_state.peer_bda, param->conn_stat.remote_bda)) {
      ESP_LOGI(kTag, "HFP non-owner peer %s disconnected", bda);
      return;
    }
    ESP_LOGI(kTag, "HFP call device %s disconnected", bda);
    g_state.slc_connected = false;
    memset(g_state.peer_bda, 0, sizeof(g_state.peer_bda));
    g_state.call_status = ESP_HF_CALL_STATUS_NO_CALLS;
    g_state.call_setup = ESP_HF_CALL_SETUP_STATUS_IDLE;
    g_state.answering = false;
    g_state.in_band_ring = false;
    g_state.ring_suppressed = false;
    g_state.ring_count = 0;
    g_state.audio_connected = false;
    g_state.sync_handle = kInvalidSyncHandle;
    g_state.preferred_frame_size = 0;
    g_state.audio_sample_rate = 8000;
    StopAnswerGraceTimerLocked();
    ApplyStateLocked("slc disconnected");
    return;
  }

  ESP_LOGI(kTag,
           "peer %s state=%d peer_feat=0x%" PRIx32 " chld_feat=0x%" PRIx32, bda,
           static_cast<int>(state), param->conn_stat.peer_feat,
           param->conn_stat.chld_feat);
}

void HandleAudioState(const esp_hf_client_cb_param_t* param) {
  char bda[18] = {0};
  FormatBda(param->audio_stat.remote_bda, bda, sizeof(bda));
  const esp_hf_client_audio_state_t state = param->audio_stat.state;
  std::lock_guard<std::mutex> lock(g_state_mutex);

  if (state == ESP_HF_CLIENT_AUDIO_STATE_CONNECTED) {
    if (!g_state.slc_connected ||
        !BdaEqual(g_state.peer_bda, param->audio_stat.remote_bda)) {
      ESP_LOGW(kTag, "ignoring SCO audio from non-call peer %s", bda);
      return;
    }
    g_state.sync_handle = param->audio_stat.sync_conn_handle;
    g_state.preferred_frame_size = param->audio_stat.preferred_frame_size;
    g_state.audio_connected = true;
    g_state.audio_sample_rate = 8000;
    PublishStateLocked();
    ESP_LOGI(kTag,
             "audio connected peer=%s sync_handle=%u preferred_frame_size=%u",
             bda, static_cast<unsigned>(g_state.sync_handle),
             static_cast<unsigned>(g_state.preferred_frame_size));
    const esp_err_t err = esp_hf_client_register_audio_data_callback(
        [](esp_hf_sync_conn_hdl_t /*sync_conn_hdl*/,
           esp_hf_audio_buff_t* audio_buf, bool is_bad_frame) {
          if (audio_buf == nullptr) {
            return;
          }
          BtHfAudioDataCallback callback = g_audio_data_callback.load();
          if (callback != nullptr && audio_buf->data != nullptr &&
              audio_buf->data_len > 0) {
            callback(audio_buf->data, audio_buf->data_len, is_bad_frame);
          }
          esp_hf_client_audio_buff_free(audio_buf);
        });
    if (err != ESP_OK) {
      ESP_LOGE(kTag, "register audio data callback failed: %s",
               esp_err_to_name(err));
    }
    return;
  }

  if (state == ESP_HF_CLIENT_AUDIO_STATE_CONNECTED_MSBC ||
      state == ESP_HF_CLIENT_AUDIO_STATE_CONNECTED_LC3) {
    if (state == ESP_HF_CLIENT_AUDIO_STATE_CONNECTED_MSBC) {
      g_state.sync_handle = param->audio_stat.sync_conn_handle;
      g_state.preferred_frame_size = param->audio_stat.preferred_frame_size;
      g_state.audio_connected = true;
      g_state.audio_sample_rate = 16000;
      PublishStateLocked();
      ESP_LOGI(kTag, "mSBC wideband audio connected, frame_size=%u",
               static_cast<unsigned>(g_state.preferred_frame_size));
      const esp_err_t err = esp_hf_client_register_audio_data_callback(
          [](esp_hf_sync_conn_hdl_t, esp_hf_audio_buff_t* audio_buf,
             bool is_bad_frame) {
            if (audio_buf == nullptr) return;
            BtHfAudioDataCallback callback = g_audio_data_callback.load();
            if (callback && audio_buf->data && audio_buf->data_len > 0)
              callback(audio_buf->data, audio_buf->data_len, is_bad_frame);
            esp_hf_client_audio_buff_free(audio_buf);
          });
      if (err != ESP_OK) ESP_LOGE(kTag, "register mSBC callback failed: %s", esp_err_to_name(err));
    } else {
      ESP_LOGW(kTag, "LC3 wideband SCO audio state is not supported");
    }
    return;
  }

  if (state == ESP_HF_CLIENT_AUDIO_STATE_DISCONNECTED) {
    g_state.sync_handle = kInvalidSyncHandle;
    g_state.preferred_frame_size = 0;
    if (g_state.audio_connected) {
      g_state.audio_connected = false;
      PublishStateLocked();
      ESP_LOGI(kTag, "audio disconnected peer=%s", bda);
    } else {
      PublishStateLocked();
    }
  }
}

void HandleCallIndicator(const esp_hf_client_cb_param_t* param) {
  std::lock_guard<std::mutex> lock(g_state_mutex);
  if (!g_state.slc_connected) {
    return;
  }
  g_state.call_status = param->call.status;
  ESP_LOGI(kTag, "call indicator=%d", static_cast<int>(g_state.call_status));
  ApplyStateLocked("call indicator");
}

void HandleCallSetupIndicator(const esp_hf_client_cb_param_t* param) {
  std::lock_guard<std::mutex> lock(g_state_mutex);
  if (!g_state.slc_connected) {
    return;
  }
  const esp_hf_call_setup_status_t previous = g_state.call_setup;
  g_state.call_setup = param->call_setup.status;
  if (g_state.call_setup != ESP_HF_CALL_SETUP_STATUS_INCOMING) {
    g_state.ring_suppressed = false;
  }
  if (g_state.call_setup == ESP_HF_CALL_SETUP_STATUS_INCOMING &&
      previous != ESP_HF_CALL_SETUP_STATUS_INCOMING) {
    g_state.ring_count = 0;
  }
  ESP_LOGI(kTag, "call setup indicator=%d",
           static_cast<int>(g_state.call_setup));
  ApplyStateLocked("call setup indicator");
}

void HandleInBandRing(const esp_hf_client_cb_param_t* param) {
  std::lock_guard<std::mutex> lock(g_state_mutex);
  const bool provided =
      param->bsir.state == ESP_HF_CLIENT_IN_BAND_RINGTONE_PROVIDED;
  if (g_state.in_band_ring == provided) {
    return;
  }
  g_state.in_band_ring = provided;
  PublishStateLocked();
  ESP_LOGI(kTag, "in-band ringtone %s",
           provided ? "provided" : "not provided, using local tone");
}

void AnswerGraceTimerCallback(void* /*arg*/) {
  std::lock_guard<std::mutex> lock(g_state_mutex);
  if (!g_state.inited || !g_state.answering) {
    return;
  }
  if (g_state.call_status == ESP_HF_CALL_STATUS_CALL_IN_PROGRESS) {
    return;
  }
  ESP_LOGW(kTag, "answer not confirmed in time, setup=%d call=%d",
           static_cast<int>(g_state.call_setup),
           static_cast<int>(g_state.call_status));
  g_state.answering = false;
  ApplyStateLocked("answer grace timeout");
}

void HfClientCallback(esp_hf_client_cb_event_t event,
                      esp_hf_client_cb_param_t* param) {
  // Bluedroid sends RING_IND with a null param; handle it before the check.
  if (event == ESP_HF_CLIENT_RING_IND_EVT) {
    HandleRingIndication();
    return;
  }
  if (param == nullptr) {
    return;
  }
  switch (event) {
    case ESP_HF_CLIENT_PROF_STATE_EVT: {
      const esp_hf_prof_state_t state = param->prof_stat.state;
      if (state == ESP_HF_INIT_SUCCESS || state == ESP_HF_INIT_ALREADY) {
        ESP_LOGI(kTag, "HFP client ready");
        BtSinkNotifyHfpReady();
      } else if (state == ESP_HF_DEINIT_SUCCESS) {
        ESP_LOGI(kTag, "HFP client stopped");
      } else {
        ESP_LOGW(kTag, "HFP client state=%d", static_cast<int>(state));
      }
      break;
    }
    case ESP_HF_CLIENT_CONNECTION_STATE_EVT:
      HandleConnectionState(param);
      break;
    case ESP_HF_CLIENT_AUDIO_STATE_EVT:
      HandleAudioState(param);
      break;
    case ESP_HF_CLIENT_CIND_CALL_EVT:
      HandleCallIndicator(param);
      break;
    case ESP_HF_CLIENT_CIND_CALL_SETUP_EVT:
      HandleCallSetupIndicator(param);
      break;
    case ESP_HF_CLIENT_BSIR_EVT:
      HandleInBandRing(param);
      break;
    case ESP_HF_CLIENT_AT_RESPONSE_EVT:
      ESP_LOGD(kTag, "AT response code=%d cme=%d",
               static_cast<int>(param->at_response.code),
               static_cast<int>(param->at_response.cme));
      break;
    default:
      break;
  }
}

}  // namespace

esp_err_t BtHfClientInit(void) {
  if (g_state.inited) {
    return ESP_OK;
  }

  esp_timer_handle_t timer = nullptr;
  esp_timer_create_args_t timer_args = {};
  timer_args.callback = AnswerGraceTimerCallback;
  timer_args.arg = nullptr;
  timer_args.dispatch_method = ESP_TIMER_TASK;
  timer_args.name = "hf_answer";
  esp_err_t err = esp_timer_create(&timer_args, &timer);
  if (err != ESP_OK) {
    ESP_LOGE(kTag, "answer timer create failed: %s", esp_err_to_name(err));
    return err;
  }

  {
    std::lock_guard<std::mutex> lock(g_state_mutex);
    g_state.slc_connected = false;
    memset(g_state.peer_bda, 0, sizeof(g_state.peer_bda));
    g_state.call_status = ESP_HF_CALL_STATUS_NO_CALLS;
    g_state.call_setup = ESP_HF_CALL_SETUP_STATUS_IDLE;
    g_state.answering = false;
    g_state.in_band_ring = false;
    g_state.ring_suppressed = false;
    g_state.audio_connected = false;
    g_state.sync_handle = kInvalidSyncHandle;
    g_state.preferred_frame_size = 0;
    g_state.call_state = kHfCallStateIdle;
    g_state.route_active = false;
    g_state.ring_count = 0;
    g_state.answer_timer = timer;
    g_state.inited = true;
    PublishStateLocked();
  }

  err = esp_hf_client_register_callback(HfClientCallback);
  if (err != ESP_OK) {
    ESP_LOGE(kTag, "register callback failed: %s", esp_err_to_name(err));
    std::lock_guard<std::mutex> lock(g_state_mutex);
    g_state.inited = false;
    g_state.answer_timer = nullptr;
    esp_timer_delete(timer);
    return err;
  }

  err = esp_hf_client_init();
  if (err != ESP_OK) {
    ESP_LOGE(kTag, "init failed: %s", esp_err_to_name(err));
    std::lock_guard<std::mutex> lock(g_state_mutex);
    g_state.inited = false;
    g_state.answer_timer = nullptr;
    esp_timer_delete(timer);
    return err;
  }
  return ESP_OK;
}

esp_err_t BtHfClientDeinit(void) {
  esp_timer_handle_t timer = nullptr;
  {
    std::lock_guard<std::mutex> lock(g_state_mutex);
    if (!g_state.inited) {
      return ESP_OK;
    }
    g_state.inited = false;
    StopAnswerGraceTimerLocked();
    g_state.slc_connected = false;
    memset(g_state.peer_bda, 0, sizeof(g_state.peer_bda));
    g_state.call_status = ESP_HF_CALL_STATUS_NO_CALLS;
    g_state.call_setup = ESP_HF_CALL_SETUP_STATUS_IDLE;
    g_state.answering = false;
    g_state.in_band_ring = false;
    g_state.ring_suppressed = false;
    g_state.audio_connected = false;
    g_state.sync_handle = kInvalidSyncHandle;
    g_state.preferred_frame_size = 0;
    g_state.call_state = kHfCallStateIdle;
    g_state.route_active = false;
    g_state.ring_count = 0;
    timer = g_state.answer_timer;
    g_state.answer_timer = nullptr;
    PublishStateLocked();
  }
  g_audio_data_callback.store(nullptr);
  if (timer != nullptr) {
    esp_timer_stop(timer);
    esp_timer_delete(timer);
  }
  return esp_hf_client_deinit();
}

bool BtHfClientIsConnected(void) { return g_slc_connected.load(); }

esp_err_t BtHfClientAnswer(void) {
  std::lock_guard<std::mutex> lock(g_state_mutex);
  if (!g_state.slc_connected) {
    return ESP_ERR_INVALID_STATE;
  }
  if (ComputeStateLocked() != kHfCallStateRinging) {
    return ESP_ERR_INVALID_STATE;
  }
  const esp_err_t err = esp_hf_client_answer_call();
  if (err != ESP_OK) {
    ESP_LOGW(kTag, "answer failed: %s", esp_err_to_name(err));
    return err;
  }
  g_state.answering = true;
  ApplyStateLocked("answer requested");
  ESP_LOGI(kTag, "answer sent");
  return ESP_OK;
}

esp_err_t BtHfClientReject(void) {
  std::lock_guard<std::mutex> lock(g_state_mutex);
  if (!g_state.slc_connected) {
    return ESP_ERR_INVALID_STATE;
  }
  if (ComputeStateLocked() != kHfCallStateRinging) {
    return ESP_ERR_INVALID_STATE;
  }
  const esp_err_t err = esp_hf_client_reject_call();
  if (err != ESP_OK) {
    ESP_LOGW(kTag, "reject failed: %s", esp_err_to_name(err));
    return err;
  }
  g_state.ring_suppressed = true;
  ApplyStateLocked("reject requested");
  ESP_LOGI(kTag, "reject sent");
  return ESP_OK;
}

esp_err_t BtHfClientHangup(void) {
  std::lock_guard<std::mutex> lock(g_state_mutex);
  if (!g_state.slc_connected) {
    return ESP_ERR_INVALID_STATE;
  }
  if (ComputeStateLocked() == kHfCallStateIdle) {
    return ESP_ERR_INVALID_STATE;
  }
  const esp_err_t err = esp_hf_client_reject_call();
  if (err != ESP_OK) {
    ESP_LOGW(kTag, "hangup failed: %s", esp_err_to_name(err));
    return err;
  }
  g_state.answering = false;
  g_state.ring_suppressed = true;
  ApplyStateLocked("hangup requested");
  ESP_LOGI(kTag, "hangup sent");
  return ESP_OK;
}

BtHfCallState BtHfClientGetCallState(void) { return g_call_state.load(); }

bool BtHfClientIsCallRouteActive(void) { return g_route_active.load(); }

bool BtHfClientIsRinging(void) {
  return g_call_state.load() == kHfCallStateRinging;
}

bool BtHfClientIsAudioConnected(void) { return g_audio_connected.load(); }

bool BtHfClientIsInBandRing(void) { return g_in_band_ring.load(); }

bool BtHfClientIsLocalRingActive(void) { return g_local_ring_active.load(); }

uint16_t BtHfClientGetPreferredFrameSize(void) {
  return g_preferred_frame_size.load();
}

int BtHfClientGetAudioSampleRate(void) { return g_audio_sample_rate.load(); }

void BtHfClientSetAudioDataCallback(BtHfAudioDataCallback callback) {
  g_audio_data_callback.store(callback);
}

esp_err_t BtHfClientSendAudio(const uint8_t* data, uint16_t len) {
  if (data == nullptr || len == 0) {
    return ESP_ERR_INVALID_ARG;
  }
  const esp_hf_sync_conn_hdl_t handle = g_sync_handle.load();
  if (!g_audio_connected.load() || handle == kInvalidSyncHandle) {
    return ESP_ERR_INVALID_STATE;
  }
  // Bluedroid's send path takes the data length as a byte.
  if (len > 0xFF) {
    return ESP_ERR_INVALID_ARG;
  }
  esp_hf_audio_buff_t* audio_buf = esp_hf_client_audio_buff_alloc(len);
  if (audio_buf == nullptr) {
    return ESP_ERR_NO_MEM;
  }
  memcpy(audio_buf->data, data, len);
  audio_buf->data_len = len;
  const esp_err_t err = esp_hf_client_audio_data_send(handle, audio_buf);
  if (err != ESP_OK) {
    esp_hf_client_audio_buff_free(audio_buf);
  }
  return err;
}

}  // namespace twin_a2dp_sink
