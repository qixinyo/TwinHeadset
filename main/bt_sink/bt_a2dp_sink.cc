#include "bt_a2dp_sink.h"

#include <atomic>
#include <cinttypes>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>

#include <esp_a2dp_api.h>
#include <esp_aac_dec.h>
#include <esp_audio_dec.h>
#include <esp_bt_defs.h>
#include <esp_err.h>
#include <esp_log.h>
#include <esp_sbc_dec.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

#include "audio/io/audio_task_core.h"
#include "audio/playback/audio_playback.h"
#include "bt_avrcp.h"
#include "bt_gap.h"
#include "bt_hf_client.h"
#include "bt_sink.h"

namespace twin_a2dp_sink {

constexpr char kTag[] = "BtA2dpSink";
constexpr int kMaxA2dpPeers = 2;
// Encoded A2DP packets waiting for the decoder task.
constexpr int kRawQueueDepth = 24;
constexpr int kDecodeTaskStackBytes = 8192;
constexpr int kDecodeTaskPriority = 12;
// Media packets between two progress logs, about 32 s at 48 kHz.
constexpr uint32_t kPcmLogPackets = 2400;
// Dropped encoded packets between two queue-full logs.
constexpr uint32_t kRawDropLogPackets = 200;
// Some sources, mostly computers, keep streaming silence after a pause. Once
// the output has been silent this long, a waiting source may take its place.
constexpr uint32_t kSilentHandoverMs = 2000;
// A source that has just asked to stream does not wait that long. For the
// first kFreshRequestMs of its request, the shorter limits below apply: one
// for an output that was heard before, one for an output never heard since it
// was selected.
constexpr uint32_t kFreshRequestMs = 1000;
constexpr uint32_t kFreshHandoverMs = 500;
constexpr uint32_t kFreshUnheardHandoverMs = 100;
// Largest 16-bit sample that still counts as silence, about -72 dBFS.
constexpr int kSilentPeak = 8;
// Dropped A2DP packets between two "call route active" drop logs.
constexpr uint32_t kCallDropLogPackets = 500;
// Longest time the source rendered before a call may take to start again
// before the other paused sources are resumed anyway.
constexpr uint32_t kPreferredResumeTimeoutMs = 2000;

namespace {

struct A2dpPeer {
  bool used = false;
  bool linked = false;
  bool streaming = false;
  bool format_valid = false;
  uint32_t sample_rate = 44100;
  int channel_count = 2;
  esp_audio_type_t codec_type = ESP_AUDIO_TYPE_UNSUPPORT;
  bool aac_plus = false;
  esp_a2d_conn_hdl_t conn_hdl = ESP_A2D_INVALID_CONN_HDL;
  esp_bd_addr_t bda = {0};
};

// One encoded media packet received from the Bluetooth stack. The stack
// allocates the audio buffer and lets the application free it after decoding.
struct EncodedPacket {
  esp_a2d_conn_hdl_t conn_hdl = ESP_A2D_INVALID_CONN_HDL;
  uint32_t generation = 0;
  esp_a2d_audio_buff_t* audio_buf = nullptr;
};

// Snapshot of the peers at the moment the call route entered. The media
// pause/resume logic runs on the Bluetooth host task like the A2DP callbacks,
// but the HFP answer grace timer can also trigger an exit, so protect the peer
// table with a recursive lock shared by the callbacks and the route hooks.
struct CallPeerSnapshot {
  bool valid = false;
  bool was_playing = false;
  bool was_active = false;
  esp_a2d_conn_hdl_t conn_hdl = ESP_A2D_INVALID_CONN_HDL;
  esp_bd_addr_t bda = {0};
};

// A peer that was playing before the call and waits for the preferred source.
struct DeferredResume {
  bool valid = false;
  esp_a2d_conn_hdl_t conn_hdl = ESP_A2D_INVALID_CONN_HDL;
  esp_bd_addr_t bda = {0};
};

std::recursive_mutex g_peers_mutex;

bool inited = false;
bool connected = false;
bool streaming = false;
uint32_t sample_rate = 44100;
int channel_count = 2;
uint32_t pcm_packets = 0;
uint32_t pcm_bytes = 0;
// Consecutive silent frames from the rendered source.
uint32_t silent_frames = 0;
// True once the rendered source produced sound since it was selected.
bool output_heard = false;
// Frames left in which a waiting source still counts as a fresh request.
uint32_t fresh_request_frames = 0;
// Rendered source. The source that is already streaming keeps the output; a
// later one waits, connected and streaming, until the first one stops.
esp_a2d_conn_hdl_t active_hdl = ESP_A2D_INVALID_CONN_HDL;
esp_a2d_conn_hdl_t format_hdl = ESP_A2D_INVALID_CONN_HDL;
esp_audio_type_t format_codec = ESP_AUDIO_TYPE_UNSUPPORT;
bool format_aac_plus = false;
// Incremented whenever the rendered codec or format changes. Encoded packets
// carry the generation they were received in so stale packets are discarded.
uint32_t format_generation = 0;
A2dpPeer peers[kMaxA2dpPeers];
CallPeerSnapshot g_call_paused_peers[kMaxA2dpPeers];
bool g_call_snapshot_active = false;
std::atomic<uint32_t> g_call_dropped_packets{0};
// The source rendered before the call is resumed first. The peers that were
// also playing are only asked to play after it starts streaming again, so the
// A2DP arbitration keeps it on the output. Guarded by g_peers_mutex.
bool g_resume_waiting = false;
esp_bd_addr_t g_resume_preferred_bda = {0};
DeferredResume g_resume_deferred[kMaxA2dpPeers];
esp_timer_handle_t g_resume_timer = nullptr;

QueueHandle_t g_raw_queue = nullptr;
TaskHandle_t g_decode_task = nullptr;
std::atomic<bool> g_decode_running{false};
std::atomic<bool> g_raw_enabled{false};
std::mutex g_raw_queue_mutex;
uint32_t g_raw_dropped = 0;
uint32_t g_decode_errors = 0;

// The external A2DP codec path delivers encoded SBC or AAC packets. One
// shared decoder is opened for the rendered source and replaced on switches.
std::mutex g_decoder_mutex;
esp_audio_dec_handle_t g_decoder_handle = nullptr;
esp_audio_type_t g_decoder_type = ESP_AUDIO_TYPE_UNSUPPORT;
int g_decoder_rate = 0;
int g_decoder_channels = 0;
bool g_decoder_aac_plus = false;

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

// Returns the linked handle of `bda`, or the invalid handle when the peer is
// gone. Caller holds g_peers_mutex.
esp_a2d_conn_hdl_t ResolveLinkedHandle(const uint8_t* bda,
                                       esp_a2d_conn_hdl_t fallback_hdl) {
  const A2dpPeer* peer = FindPeerByBda(bda);
  if (peer == nullptr) {
    peer = FindPeerByHandle(fallback_hdl);
  }
  if (peer != nullptr && peer->linked &&
      peer->conn_hdl != ESP_A2D_INVALID_CONN_HDL) {
    return peer->conn_hdl;
  }
  return ESP_A2D_INVALID_CONN_HDL;
}

// Clears the pending preferred-source resume without resuming anyone. Caller
// holds g_peers_mutex.
void CancelResumeWaitLocked(void) {
  g_resume_waiting = false;
  memset(g_resume_preferred_bda, 0, sizeof(g_resume_preferred_bda));
  for (int i = 0; i < kMaxA2dpPeers; ++i) {
    g_resume_deferred[i] = DeferredResume{};
  }
  if (g_resume_timer != nullptr) {
    esp_timer_stop(g_resume_timer);
  }
}

// Sends PLAY to the peers that waited for the preferred source. Caller holds
// g_peers_mutex.
void FinishResumeWaitLocked(const char* reason, bool stop_timer) {
  if (!g_resume_waiting) {
    return;
  }
  g_resume_waiting = false;
  memset(g_resume_preferred_bda, 0, sizeof(g_resume_preferred_bda));
  esp_a2d_conn_hdl_t handles[kMaxA2dpPeers];
  int count = 0;
  for (int i = 0; i < kMaxA2dpPeers; ++i) {
    if (!g_resume_deferred[i].valid) {
      continue;
    }
    const esp_a2d_conn_hdl_t hdl = ResolveLinkedHandle(
        g_resume_deferred[i].bda, g_resume_deferred[i].conn_hdl);
    if (hdl != ESP_A2D_INVALID_CONN_HDL) {
      handles[count++] = hdl;
    }
    g_resume_deferred[i] = DeferredResume{};
  }
  if (stop_timer && g_resume_timer != nullptr) {
    esp_timer_stop(g_resume_timer);
  }
  for (int i = 0; i < count; ++i) {
    BtAvrcpPlayByHandle(handles[i]);
  }
  ESP_LOGI(kTag, "call resume: %s, resumed %d deferred peer(s)", reason, count);
}

// Gives up waiting for the preferred source and resumes the others.
void ResumeTimeoutCallback(void* /*arg*/) {
  std::lock_guard<std::recursive_mutex> lock(g_peers_mutex);
  if (!g_resume_waiting) {
    return;
  }
  FinishResumeWaitLocked("preferred source start timeout", false);
}

// Starts the fallback timer. Caller holds g_peers_mutex.
void StartResumeTimerLocked(void) {
  if (g_resume_timer == nullptr) {
    ESP_LOGW(kTag, "resume timer missing");
    FinishResumeWaitLocked("resume timer missing", false);
    return;
  }
  esp_timer_stop(g_resume_timer);
  const esp_err_t err = esp_timer_start_once(
      g_resume_timer, static_cast<uint64_t>(kPreferredResumeTimeoutMs) * 1000);
  if (err != ESP_OK) {
    ESP_LOGW(kTag, "resume timer start failed: %s", esp_err_to_name(err));
    FinishResumeWaitLocked("resume timer start failed", false);
  }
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

// Returns the AAC sample rate in Hz encoded by `m24`.
int M24SampleRate(const esp_a2d_cie_m24_t& m24) {
  if (m24.samp_freq2 & ESP_A2D_M24_CIE_SF2_96K) {
    return 96000;
  }
  if (m24.samp_freq2 & ESP_A2D_M24_CIE_SF2_88K) {
    return 88200;
  }
  if (m24.samp_freq2 & ESP_A2D_M24_CIE_SF2_64K) {
    return 64000;
  }
  if (m24.samp_freq2 & ESP_A2D_M24_CIE_SF2_48K) {
    return 48000;
  }
  if (m24.samp_freq1 & ESP_A2D_M24_CIE_SF1_44K) {
    return 44100;
  }
  if (m24.samp_freq1 & ESP_A2D_M24_CIE_SF1_32K) {
    return 32000;
  }
  if (m24.samp_freq1 & ESP_A2D_M24_CIE_SF1_24K) {
    return 24000;
  }
  if (m24.samp_freq1 & ESP_A2D_M24_CIE_SF1_22K) {
    return 22050;
  }
  if (m24.samp_freq1 & ESP_A2D_M24_CIE_SF1_16K) {
    return 16000;
  }
  if (m24.samp_freq1 & ESP_A2D_M24_CIE_SF1_12K) {
    return 12000;
  }
  if (m24.samp_freq1 & ESP_A2D_M24_CIE_SF1_11K) {
    return 11025;
  }
  if (m24.samp_freq1 & ESP_A2D_M24_CIE_SF1_8K) {
    return 8000;
  }
  return 44100;
}

// Returns the PCM channel count encoded by `m24`.
int M24ChannelCount(const esp_a2d_cie_m24_t& m24) {
  if (m24.ch & ESP_A2D_M24_CIE_CH_1) {
    return 1;
  }
  return 2;
}

// Returns whether the negotiated AAC object type needs HE-AAC decoding.
bool M24AacPlus(const esp_a2d_cie_m24_t& m24) {
  return (m24.obj_type & (ESP_A2D_M24_CIE_OBJ_TYPE_4_HE_AAC |
                          ESP_A2D_M24_CIE_OBJ_TYPE_4_HE_AAC_V2)) != 0;
}

const char* CodecName(esp_audio_type_t type) {
  if (type == ESP_AUDIO_TYPE_AAC) {
    return "AAC";
  }
  if (type == ESP_AUDIO_TYPE_SBC) {
    return "SBC";
  }
  return "unsupported";
}

void CloseDecoder() {
  std::lock_guard<std::mutex> lock(g_decoder_mutex);
  if (g_decoder_handle != nullptr) {
    esp_audio_dec_close(g_decoder_handle);
    g_decoder_handle = nullptr;
  }
  g_decoder_type = ESP_AUDIO_TYPE_UNSUPPORT;
  g_decoder_rate = 0;
  g_decoder_channels = 0;
  g_decoder_aac_plus = false;
}

void ResetDecoder() {
  std::lock_guard<std::mutex> lock(g_decoder_mutex);
  if (g_decoder_handle != nullptr) {
    esp_audio_dec_reset(g_decoder_handle);
  }
}

// Opens the decoder matching `peer`. Reuses the open decoder when the codec
// and format have not changed.
void ConfigureDecoder(const A2dpPeer& peer) {
  std::lock_guard<std::mutex> lock(g_decoder_mutex);
  const int rate = static_cast<int>(peer.sample_rate);
  if (g_decoder_handle != nullptr && g_decoder_type == peer.codec_type &&
      g_decoder_rate == rate && g_decoder_channels == peer.channel_count &&
      g_decoder_aac_plus == peer.aac_plus) {
    return;
  }
  if (g_decoder_handle != nullptr) {
    esp_audio_dec_close(g_decoder_handle);
    g_decoder_handle = nullptr;
  }
  g_decoder_type = ESP_AUDIO_TYPE_UNSUPPORT;
  g_decoder_rate = 0;
  g_decoder_channels = 0;
  g_decoder_aac_plus = false;

  esp_audio_dec_cfg_t config = {};
  esp_sbc_dec_cfg_t sbc_cfg = {};
  esp_aac_dec_cfg_t aac_cfg = {};
  if (peer.codec_type == ESP_AUDIO_TYPE_SBC) {
    sbc_cfg.sbc_mode = ESP_SBC_MODE_STD;
    sbc_cfg.ch_num = static_cast<uint8_t>(peer.channel_count);
    sbc_cfg.enable_plc = true;
    config.type = ESP_AUDIO_TYPE_SBC;
    config.cfg = &sbc_cfg;
    config.cfg_sz = sizeof(sbc_cfg);
    if (esp_audio_dec_check_audio_type(ESP_AUDIO_TYPE_SBC) !=
        ESP_AUDIO_ERR_OK) {
      esp_sbc_dec_register();
    }
  } else if (peer.codec_type == ESP_AUDIO_TYPE_AAC) {
    aac_cfg.sample_rate = static_cast<int32_t>(peer.sample_rate);
    aac_cfg.channel = static_cast<uint8_t>(peer.channel_count);
    aac_cfg.bits_per_sample = ESP_AUDIO_BIT16;
    aac_cfg.no_adts_header = true;
    aac_cfg.aac_plus_enable = peer.aac_plus;
    config.type = ESP_AUDIO_TYPE_AAC;
    config.cfg = &aac_cfg;
    config.cfg_sz = sizeof(aac_cfg);
    if (esp_audio_dec_check_audio_type(ESP_AUDIO_TYPE_AAC) !=
        ESP_AUDIO_ERR_OK) {
      esp_aac_dec_register();
    }
  } else {
    ESP_LOGW(kTag, "unsupported A2DP decoder codec=%d",
             static_cast<int>(peer.codec_type));
    return;
  }

  const esp_audio_err_t ret = esp_audio_dec_open(&config, &g_decoder_handle);
  if (ret != ESP_AUDIO_ERR_OK) {
    g_decoder_handle = nullptr;
    ESP_LOGE(kTag, "decoder open failed codec=%s rate=%d channels=%d err=%d",
             CodecName(peer.codec_type), rate, peer.channel_count,
             static_cast<int>(ret));
    return;
  }
  g_decoder_type = peer.codec_type;
  g_decoder_rate = rate;
  g_decoder_channels = peer.channel_count;
  g_decoder_aac_plus = peer.aac_plus;
  ESP_LOGI(kTag, "decoder open codec=%s rate=%d channels=%d aac_plus=%d",
           CodecName(peer.codec_type), rate, peer.channel_count,
           peer.aac_plus ? 1 : 0);
}

// Drops every encoded packet waiting in the decoder input queue. Caller may
// hold g_peers_mutex.
void FlushRawQueue() {
  std::lock_guard<std::mutex> lock(g_raw_queue_mutex);
  if (g_raw_queue == nullptr) {
    return;
  }
  EncodedPacket packet = {};
  while (xQueueReceive(g_raw_queue, &packet, 0) == pdTRUE) {
    if (packet.audio_buf != nullptr) {
      esp_a2d_audio_buff_free(packet.audio_buf);
    }
  }
}

bool EnqueueRawPacket(const EncodedPacket& packet) {
  std::lock_guard<std::mutex> lock(g_raw_queue_mutex);
  if (!g_raw_enabled.load() || g_raw_queue == nullptr) {
    return false;
  }
  return xQueueSend(g_raw_queue, &packet, 0) == pdTRUE;
}

void RefreshConnectedFlag() { connected = ConnectedPeerCount() > 0; }

// Applies the cached codec of the confirmed output source.
void ApplyPeerFormat(const A2dpPeer& peer) {
  char bda_str[18] = {0};
  BdaToStr(peer.bda, bda_str, sizeof(bda_str));
  if (!peer.format_valid) {
    ESP_LOGW(kTag, "active source %s handle=%u has no cached codec", bda_str,
             static_cast<unsigned>(peer.conn_hdl));
    return;
  }
  const bool changed =
      format_hdl != peer.conn_hdl || sample_rate != peer.sample_rate ||
      channel_count != peer.channel_count || format_codec != peer.codec_type ||
      format_aac_plus != peer.aac_plus;
  if (changed) {
    sample_rate = peer.sample_rate;
    channel_count = peer.channel_count;
    format_hdl = peer.conn_hdl;
    format_codec = peer.codec_type;
    format_aac_plus = peer.aac_plus;
    ++format_generation;
    FlushRawQueue();
    AudioPlaybackBeginSourceSwitch(static_cast<int>(sample_rate),
                                   channel_count);
    ESP_LOGI(kTag,
             "active source %s handle=%u codec=%s rate=%" PRIu32
             " channels=%d aac_plus=%d",
             bda_str, static_cast<unsigned>(peer.conn_hdl),
             CodecName(peer.codec_type), sample_rate, channel_count,
             peer.aac_plus ? 1 : 0);
  }
  ConfigureDecoder(peer);
}

void ConfirmOutput(A2dpPeer* peer) {
  if (peer == nullptr) {
    return;
  }
  const bool switched = active_hdl != peer->conn_hdl;
  active_hdl = peer->conn_hdl;
  streaming = peer->streaming;
  if (switched) {
    silent_frames = 0;
    output_heard = false;
    fresh_request_frames = 0;
  }
  BtAvrcpSetOutputPeer(peer->conn_hdl);
  if (switched || format_hdl != peer->conn_hdl) {
    ApplyPeerFormat(*peer);
  }
}

void ClearOutput() {
  active_hdl = ESP_A2D_INVALID_CONN_HDL;
  format_hdl = ESP_A2D_INVALID_CONN_HDL;
  format_codec = ESP_AUDIO_TYPE_UNSUPPORT;
  format_aac_plus = false;
  ++format_generation;
  streaming = false;
  silent_frames = 0;
  output_heard = false;
  fresh_request_frames = 0;
  BtAvrcpSetOutputPeer(ESP_A2D_INVALID_CONN_HDL);
  FlushRawQueue();
  CloseDecoder();
  AudioPlaybackFlush();
}

uint32_t MsToFrames(uint32_t ms) { return sample_rate / 100 * ms / 10; }

A2dpPeer* FindStreamingPeerExcept(esp_a2d_conn_hdl_t conn_hdl) {
  for (int i = 0; i < kMaxA2dpPeers; ++i) {
    if (peers[i].used && peers[i].streaming && peers[i].conn_hdl != conn_hdl) {
      return &peers[i];
    }
  }
  return nullptr;
}

// Follows the stack after the rendered source disconnects. The stack only
// moves on to a source that is still streaming. An idle source is left alone
// and becomes the output once it starts by itself.
void HandOverFrom(esp_a2d_conn_hdl_t stopped_hdl) {
  A2dpPeer* other = FindStreamingPeerExcept(stopped_hdl);
  if (other == nullptr) {
    ClearOutput();
    return;
  }
  ESP_LOGI(kTag, "hand over to handle=%u",
           static_cast<unsigned>(other->conn_hdl));
  ConfirmOutput(other);
}

void HandleAudioStarted(A2dpPeer* peer) {
  if (peer == nullptr) {
    return;
  }
  peer->streaming = true;
  const A2dpPeer* active = FindPeerByHandle(active_hdl);
  if (active != nullptr && active != peer && active->streaming) {
    ESP_LOGI(kTag, "stream start handle=%u waiting, handle=%u is playing",
             static_cast<unsigned>(peer->conn_hdl),
             static_cast<unsigned>(active_hdl));
    fresh_request_frames = MsToFrames(kFreshRequestMs);
    return;
  }
  ESP_LOGI(kTag, "stream start handle=%u active=%u",
           static_cast<unsigned>(peer->conn_hdl),
           static_cast<unsigned>(active_hdl));
  ConfirmOutput(peer);
  silent_frames = 0;
  pcm_packets = 0;
  pcm_bytes = 0;
  // The pre-call source is streaming again, so the other paused sources may
  // resume behind it.
  if (g_resume_waiting && BdaEqual(g_resume_preferred_bda, peer->bda)) {
    FinishResumeWaitLocked("preferred source started", true);
  }
}

void HandleAudioStopped(A2dpPeer* peer) {
  if (peer == nullptr) {
    return;
  }
  peer->streaming = false;
  // A waiting source that stops must not disturb the one being played.
  if (peer->conn_hdl != active_hdl) {
    return;
  }
  streaming = false;
  FlushRawQueue();
  ResetDecoder();
  AudioPlaybackFlush();
}

// Registers the sink codecs offered to A2DP sources. SEID 0 advertises AAC
// followed by SBC on SEID 1, so AAC is preferred when both sides support it.
void RegisterSinkEndpoints() {
  esp_a2d_mcc_t aac = {};
  aac.type = ESP_A2D_MCT_M24;
  aac.cie.m24_info.drc = ESP_A2D_M24_CIE_DRC_NS;
  aac.cie.m24_info.obj_type =
      ESP_A2D_M24_CIE_OBJ_TYPE_2_AAC_LC | ESP_A2D_M24_CIE_OBJ_TYPE_4_AAC_LC |
      ESP_A2D_M24_CIE_OBJ_TYPE_4_HE_AAC | ESP_A2D_M24_CIE_OBJ_TYPE_4_HE_AAC_V2;
  aac.cie.m24_info.samp_freq1 =
      ESP_A2D_M24_CIE_SF1_8K | ESP_A2D_M24_CIE_SF1_11K |
      ESP_A2D_M24_CIE_SF1_12K | ESP_A2D_M24_CIE_SF1_16K |
      ESP_A2D_M24_CIE_SF1_22K | ESP_A2D_M24_CIE_SF1_24K |
      ESP_A2D_M24_CIE_SF1_32K | ESP_A2D_M24_CIE_SF1_44K;
  aac.cie.m24_info.samp_freq2 =
      ESP_A2D_M24_CIE_SF2_48K | ESP_A2D_M24_CIE_SF2_64K |
      ESP_A2D_M24_CIE_SF2_88K | ESP_A2D_M24_CIE_SF2_96K;
  aac.cie.m24_info.ch = ESP_A2D_M24_CIE_CH_1 | ESP_A2D_M24_CIE_CH_2;
  aac.cie.m24_info.vbr = ESP_A2D_M24_CIE_VBR_SUPPORT;
  aac.cie.m24_info.br1 = 0x7F & ESP_A2D_M24_CIE_BR1_MSK;
  aac.cie.m24_info.br2 = 0xFF & ESP_A2D_M24_CIE_BR2_MSK;
  aac.cie.m24_info.br3 = 0xFF & ESP_A2D_M24_CIE_BR3_MSK;
  esp_err_t err = esp_a2d_sink_register_stream_endpoint(0, &aac);
  if (err != ESP_OK) {
    ESP_LOGE(kTag, "register AAC SEP failed: %s", esp_err_to_name(err));
  }

  esp_a2d_mcc_t sbc = {};
  sbc.type = ESP_A2D_MCT_SBC;
  sbc.cie.sbc_info.samp_freq = ESP_A2D_SBC_CIE_SF_16K | ESP_A2D_SBC_CIE_SF_32K |
                               ESP_A2D_SBC_CIE_SF_44K | ESP_A2D_SBC_CIE_SF_48K;
  sbc.cie.sbc_info.ch_mode =
      ESP_A2D_SBC_CIE_CH_MODE_MONO | ESP_A2D_SBC_CIE_CH_MODE_DUAL_CHANNEL |
      ESP_A2D_SBC_CIE_CH_MODE_STEREO | ESP_A2D_SBC_CIE_CH_MODE_JOINT_STEREO;
  sbc.cie.sbc_info.block_len =
      ESP_A2D_SBC_CIE_BLOCK_LEN_4 | ESP_A2D_SBC_CIE_BLOCK_LEN_8 |
      ESP_A2D_SBC_CIE_BLOCK_LEN_12 | ESP_A2D_SBC_CIE_BLOCK_LEN_16;
  sbc.cie.sbc_info.num_subbands =
      ESP_A2D_SBC_CIE_NUM_SUBBANDS_4 | ESP_A2D_SBC_CIE_NUM_SUBBANDS_8;
  sbc.cie.sbc_info.alloc_mthd =
      ESP_A2D_SBC_CIE_ALLOC_MTHD_SNR | ESP_A2D_SBC_CIE_ALLOC_MTHD_LOUDNESS;
  sbc.cie.sbc_info.min_bitpool = 2;
  sbc.cie.sbc_info.max_bitpool = 250;
  err = esp_a2d_sink_register_stream_endpoint(1, &sbc);
  if (err != ESP_OK) {
    ESP_LOGE(kTag, "register SBC SEP failed: %s", esp_err_to_name(err));
  }
}

// Handles A2DP connection, audio, codec, and active-source events.
void A2dpCb(esp_a2d_cb_event_t event, esp_a2d_cb_param_t* param) {
  std::lock_guard<std::recursive_mutex> lock(g_peers_mutex);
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
          peer->linked = true;
          RefreshConnectedFlag();
          BtGapAnnounceConnected(bda);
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
        const bool rendered_left = left_hdl == active_hdl;
        const bool preferred_left =
            g_resume_waiting &&
            ((peer != nullptr && BdaEqual(g_resume_preferred_bda, peer->bda)) ||
             BdaEqual(g_resume_preferred_bda, bda));
        // A2DP may drop before AVRCP, and the later AVRCP callback can
        // report handle 0. Forget this handle while it is still known.
        BtAvrcpClearPeer(left_hdl);
        ClearPeer(peer);
        // No prompt here: phones drop and reopen A2DP on the same ACL link to
        // change the codec. GAP announces the real disconnection.
        RefreshConnectedFlag();
        if (!connected) {
          ClearOutput();
        } else if (rendered_left) {
          HandOverFrom(left_hdl);
        }
        if (preferred_left) {
          FinishResumeWaitLocked("preferred source disconnected", true);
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
      if (started) {
        HandleAudioStarted(peer);
      } else {
        HandleAudioStopped(peer);
      }
      ESP_LOGI(kTag, "audio state=%d handle=%u [%s] active=%u streaming=%d",
               param->audio_stat.state,
               static_cast<unsigned>(param->audio_stat.conn_hdl), bda_str,
               static_cast<unsigned>(active_hdl), streaming ? 1 : 0);
      break;
    }
    case ESP_A2D_AUDIO_CFG_EVT: {
      A2dpPeer* peer =
          EnsurePeer(param->audio_cfg.remote_bda, param->audio_cfg.conn_hdl);
      uint32_t cfg_rate = sample_rate;
      int cfg_channels = channel_count;
      esp_audio_type_t cfg_codec = ESP_AUDIO_TYPE_UNSUPPORT;
      bool cfg_aac_plus = false;
      if (param->audio_cfg.mcc.type == ESP_A2D_MCT_SBC) {
        cfg_rate = static_cast<uint32_t>(
            SbcSampleRate(param->audio_cfg.mcc.cie.sbc_info));
        cfg_channels = SbcChannelCount(param->audio_cfg.mcc.cie.sbc_info);
        cfg_codec = ESP_AUDIO_TYPE_SBC;
      } else if (param->audio_cfg.mcc.type == ESP_A2D_MCT_M24) {
        cfg_rate = static_cast<uint32_t>(
            M24SampleRate(param->audio_cfg.mcc.cie.m24_info));
        cfg_channels = M24ChannelCount(param->audio_cfg.mcc.cie.m24_info);
        cfg_codec = ESP_AUDIO_TYPE_AAC;
        cfg_aac_plus = M24AacPlus(param->audio_cfg.mcc.cie.m24_info);
      }
      if (peer != nullptr && cfg_codec != ESP_AUDIO_TYPE_UNSUPPORT) {
        peer->sample_rate = cfg_rate;
        peer->channel_count = cfg_channels;
        peer->codec_type = cfg_codec;
        peer->aac_plus = cfg_aac_plus;
        peer->format_valid = true;
      }
      char bda_str[18] = {0};
      BdaToStr(param->audio_cfg.remote_bda, bda_str, sizeof(bda_str));
      ESP_LOGI(kTag,
               "codec cfg handle=%u [%s] type=%d codec=%s sample_rate=%" PRIu32
               " channels=%d aac_plus=%d",
               static_cast<unsigned>(param->audio_cfg.conn_hdl), bda_str,
               param->audio_cfg.mcc.type, CodecName(cfg_codec), cfg_rate,
               cfg_channels, cfg_aac_plus ? 1 : 0);
      // A later source only caches its format until it becomes active.
      if (peer != nullptr && (active_hdl == ESP_A2D_INVALID_CONN_HDL ||
                              peer->conn_hdl == active_hdl)) {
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
        // If the stack rejected the preferred resume request, ask the peer
        // to play directly so it can still start.
        if (g_resume_waiting &&
            BdaEqual(g_resume_preferred_bda, active.remote_bda)) {
          BtAvrcpPlayByHandle(active.conn_hdl);
        }
        break;
      }
      if (!active.active) {
        ESP_LOGI(kTag, "no A2DP source is being rendered");
        streaming = false;
        FlushRawQueue();
        ResetDecoder();
        AudioPlaybackFlush();
        break;
      }
      A2dpPeer* peer = EnsurePeer(active.remote_bda, active.conn_hdl);
      ESP_LOGI(kTag, "rendered source handle=%u [%s]",
               static_cast<unsigned>(active.conn_hdl), bda_str);
      ConfirmOutput(peer);
      break;
    }
    case ESP_A2D_PROF_STATE_EVT:
      ESP_LOGI(kTag, "profile %s",
               param->a2d_prof_stat.init_state == ESP_A2D_INIT_SUCCESS
                   ? "init"
                   : "deinit");
      if (param->a2d_prof_stat.init_state == ESP_A2D_INIT_SUCCESS) {
        RegisterSinkEndpoints();
        esp_a2d_sink_get_delay_value();
      }
      break;
    case ESP_A2D_SEP_REG_STATE_EVT:
      ESP_LOGI(kTag, "SEP register seid=%u state=%d",
               static_cast<unsigned>(param->a2d_sep_reg_stat.seid),
               static_cast<int>(param->a2d_sep_reg_stat.reg_state));
      break;
    case ESP_A2D_SNK_GET_DELAY_VALUE_EVT:
      // Requested once at profile init, after A2DP registration set its CoD.
      esp_a2d_sink_set_delay_value(param->a2d_get_delay_value_stat.delay_value +
                                   50);
      BtSinkNotifyA2dpReady();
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

bool IsSilent(const int16_t* samples, uint32_t count) {
  for (uint32_t i = 0; i < count; ++i) {
    if (samples[i] > kSilentPeak || samples[i] < -kSilentPeak) {
      return false;
    }
  }
  return true;
}

// Lets a waiting source take over from one that only streams silence. Runs on
// the decoder task with g_peers_mutex held.
void CheckSilentHandover(const uint8_t* data, uint32_t len) {
  const uint32_t samples = len / sizeof(int16_t);
  const uint32_t frames = samples / static_cast<uint32_t>(channel_count);
  const bool fresh_request = fresh_request_frames > 0;
  fresh_request_frames -=
      frames < fresh_request_frames ? frames : fresh_request_frames;

  if (!IsSilent(reinterpret_cast<const int16_t*>(data), samples)) {
    silent_frames = 0;
    output_heard = true;
    return;
  }
  uint32_t limit = MsToFrames(kSilentHandoverMs);
  if (silent_frames < limit) {
    silent_frames += frames;
  }
  if (fresh_request) {
    limit =
        MsToFrames(output_heard ? kFreshHandoverMs : kFreshUnheardHandoverMs);
  }
  if (silent_frames < limit) {
    return;
  }
  const A2dpPeer* waiting = FindStreamingPeerExcept(active_hdl);
  if (waiting == nullptr) {
    return;
  }
  silent_frames = 0;
  fresh_request_frames = 0;
  ESP_LOGI(kTag, "handle=%u is silent, hand over to handle=%u",
           static_cast<unsigned>(active_hdl),
           static_cast<unsigned>(waiting->conn_hdl));
  const esp_err_t err = esp_a2d_sink_set_active_device(waiting->conn_hdl);
  if (err != ESP_OK) {
    ESP_LOGW(kTag, "hand over failed: %s", esp_err_to_name(err));
  }
}

// Copies decoded PCM into the playback path. Stale packets from a previous
// source or codec generation are dropped.
void PushDecodedPcm(esp_a2d_conn_hdl_t conn_hdl, uint32_t generation,
                    const uint8_t* data, uint32_t len) {
  if (data == nullptr || len == 0) {
    return;
  }
  if (BtHfClientIsCallRouteActive()) {
    return;
  }
  std::lock_guard<std::recursive_mutex> lock(g_peers_mutex);
  if (generation != format_generation) {
    return;
  }
  if (active_hdl != ESP_A2D_INVALID_CONN_HDL &&
      conn_hdl != ESP_A2D_INVALID_CONN_HDL && conn_hdl != active_hdl) {
    return;
  }
  ++pcm_packets;
  pcm_bytes += len;
  esp_err_t err = AudioPlaybackPushPcm(data, len);
  if (err != ESP_OK && err != ESP_ERR_NO_MEM) {
    ESP_LOGW(kTag, "playback push failed: %s", esp_err_to_name(err));
  }
  if ((pcm_packets % kPcmLogPackets) == 0) {
    ESP_LOGI(kTag, "PCM packets=%" PRIu32 " bytes=%" PRIu32 " rate=%" PRIu32,
             pcm_packets, pcm_bytes, sample_rate);
  }
  CheckSilentHandover(data, len);
}

// Decodes one encoded SBC or AAC packet and pushes each decoded frame to the
// playback path. The decoder mutex is released before PushDecodedPcm() takes
// g_peers_mutex, keeping the lock order consistent with A2dpCb().
void DecodeEncodedPacket(const EncodedPacket& packet, uint8_t** out_buf,
                         uint32_t* out_size) {
  esp_audio_dec_in_raw_t in_raw = {};
  in_raw.buffer = packet.audio_buf->data;
  in_raw.len = packet.audio_buf->data_len;
  while (in_raw.len > 0) {
    if (!g_decode_running.load() || BtHfClientIsCallRouteActive()) {
      break;
    }
    uint32_t decoded_size = 0;
    {
      std::lock_guard<std::mutex> lock(g_decoder_mutex);
      if (g_decoder_handle == nullptr) {
        break;
      }
      esp_audio_dec_out_frame_t out_frame = {};
      out_frame.buffer = *out_buf;
      out_frame.len = *out_size;
      const esp_audio_err_t ret =
          esp_audio_dec_process(g_decoder_handle, &in_raw, &out_frame);
      if (ret == ESP_AUDIO_ERR_BUFF_NOT_ENOUGH) {
        uint32_t needed = out_frame.needed_size;
        if (needed <= *out_size) {
          needed = *out_size * 2;
        }
        uint8_t* grown = static_cast<uint8_t*>(realloc(*out_buf, needed));
        if (grown == nullptr) {
          ESP_LOGE(kTag, "decoder buffer grow to %" PRIu32 " failed", needed);
          break;
        }
        *out_buf = grown;
        *out_size = needed;
        continue;
      }
      if (ret != ESP_AUDIO_ERR_OK) {
        ++g_decode_errors;
        if (g_decode_errors == 1 || (g_decode_errors % 100) == 0) {
          ESP_LOGW(kTag, "decode failed: %d (%" PRIu32 " errors)",
                   static_cast<int>(ret), g_decode_errors);
        }
        break;
      }
      decoded_size = out_frame.decoded_size;
    }
    if (decoded_size > 0) {
      PushDecodedPcm(packet.conn_hdl, packet.generation, *out_buf,
                     decoded_size);
    }
    if (in_raw.consumed == 0) {
      break;
    }
    in_raw.buffer += in_raw.consumed;
    in_raw.len -= in_raw.consumed;
  }
}

void DecoderTask(void* /*arg*/) {
  constexpr uint32_t kInitialBufferBytes = 8192;
  uint32_t buffer_bytes = kInitialBufferBytes;
  uint8_t* out_buf = static_cast<uint8_t*>(malloc(buffer_bytes));
  if (out_buf == nullptr) {
    ESP_LOGE(kTag, "decoder buffer alloc failed");
  }
  while (g_decode_running.load()) {
    EncodedPacket packet = {};
    if (g_raw_queue == nullptr ||
        xQueueReceive(g_raw_queue, &packet, pdMS_TO_TICKS(20)) != pdTRUE) {
      continue;
    }
    if (packet.audio_buf == nullptr) {
      continue;
    }
    // Decoding music that is discarded anyway would starve the prompt decoder.
    bool usable = out_buf != nullptr && !BtHfClientIsCallRouteActive() &&
                  !AudioPlaybackIsPromptActive();
    if (usable) {
      std::lock_guard<std::recursive_mutex> lock(g_peers_mutex);
      if (packet.generation != format_generation) {
        usable = false;
      }
      if (active_hdl != ESP_A2D_INVALID_CONN_HDL &&
          packet.conn_hdl != ESP_A2D_INVALID_CONN_HDL &&
          packet.conn_hdl != active_hdl) {
        usable = false;
      }
    }
    if (usable && packet.audio_buf->data != nullptr &&
        packet.audio_buf->data_len > 0) {
      DecodeEncodedPacket(packet, &out_buf, &buffer_bytes);
    }
    esp_a2d_audio_buff_free(packet.audio_buf);
  }
  free(out_buf);
  g_decode_task = nullptr;
  vTaskDelete(nullptr);
}

// Receives an encoded packet from the external A2DP codec path. The buffer
// stays owned by the application until the decoder task frees it.
void A2dpRawAudioDataCb(esp_a2d_conn_hdl_t conn_hdl,
                        esp_a2d_audio_buff_t* audio_buf) {
  if (audio_buf == nullptr) {
    return;
  }
  if (audio_buf->data == nullptr || audio_buf->data_len == 0) {
    esp_a2d_audio_buff_free(audio_buf);
    return;
  }
  // The stream and link stay up during a call; only the media packets are
  // dropped so the phone cannot mix media into the call.
  if (BtHfClientIsCallRouteActive()) {
    const uint32_t dropped = g_call_dropped_packets.fetch_add(1) + 1;
    if (dropped == 1 || (dropped % kCallDropLogPackets) == 0) {
      ESP_LOGI(kTag, "call route active, dropped %" PRIu32 " A2DP packets",
               dropped);
    }
    esp_a2d_audio_buff_free(audio_buf);
    return;
  }
  if (!g_raw_enabled.load()) {
    esp_a2d_audio_buff_free(audio_buf);
    return;
  }
  EncodedPacket packet = {};
  packet.conn_hdl = conn_hdl;
  packet.audio_buf = audio_buf;
  {
    std::lock_guard<std::recursive_mutex> lock(g_peers_mutex);
    if (active_hdl != ESP_A2D_INVALID_CONN_HDL &&
        conn_hdl != ESP_A2D_INVALID_CONN_HDL && conn_hdl != active_hdl) {
      esp_a2d_audio_buff_free(audio_buf);
      return;
    }
    packet.generation = format_generation;
  }
  if (!EnqueueRawPacket(packet)) {
    ++g_raw_dropped;
    if (g_raw_dropped == 1 || (g_raw_dropped % kRawDropLogPackets) == 0) {
      ESP_LOGW(kTag, "raw audio queue full, dropped %" PRIu32 " packets",
               g_raw_dropped);
    }
    esp_a2d_audio_buff_free(audio_buf);
  }
}

esp_err_t StartDecoderPipeline() {
  g_raw_queue = xQueueCreate(kRawQueueDepth, sizeof(EncodedPacket));
  if (g_raw_queue == nullptr) {
    return ESP_ERR_NO_MEM;
  }
  g_decode_running.store(true);
  g_raw_enabled.store(true);
  if (xTaskCreatePinnedToCore(DecoderTask, "a2dp_decode",
                              kDecodeTaskStackBytes, nullptr,
                              kDecodeTaskPriority, &g_decode_task,
                              kAudioTaskCore) != pdPASS) {
    g_decode_running.store(false);
    g_raw_enabled.store(false);
    vQueueDelete(g_raw_queue);
    g_raw_queue = nullptr;
    return ESP_ERR_NO_MEM;
  }
  return ESP_OK;
}

void StopDecoderPipeline() {
  g_raw_enabled.store(false);
  g_decode_running.store(false);
  for (int i = 0; i < 100 && g_decode_task != nullptr; ++i) {
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  FlushRawQueue();
  {
    std::lock_guard<std::mutex> lock(g_raw_queue_mutex);
    if (g_raw_queue != nullptr) {
      vQueueDelete(g_raw_queue);
      g_raw_queue = nullptr;
    }
  }
  CloseDecoder();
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

  g_raw_dropped = 0;
  g_decode_errors = 0;
  err = StartDecoderPipeline();
  if (err != ESP_OK) {
    ESP_LOGE(kTag, "decoder pipeline start failed: %s", esp_err_to_name(err));
    return err;
  }

  err = esp_a2d_sink_register_audio_data_callback(A2dpRawAudioDataCb);
  if (err != ESP_OK) {
    StopDecoderPipeline();
    return err;
  }

  esp_timer_create_args_t timer_args = {};
  timer_args.callback = ResumeTimeoutCallback;
  timer_args.name = "a2dp_resume";
  esp_timer_handle_t resume_timer = nullptr;
  err = esp_timer_create(&timer_args, &resume_timer);
  if (err != ESP_OK) {
    ESP_LOGE(kTag, "resume timer create failed: %s", esp_err_to_name(err));
    StopDecoderPipeline();
    return err;
  }
  g_resume_timer = resume_timer;

  inited = true;
  ESP_LOGI(kTag, "A2DP Sink ready");
  return ESP_OK;
}

esp_err_t BtA2dpSinkDeinit(void) {
  if (!inited) {
    return ESP_OK;
  }
  StopDecoderPipeline();
  esp_timer_handle_t resume_timer = nullptr;
  {
    std::lock_guard<std::recursive_mutex> lock(g_peers_mutex);
    for (int i = 0; i < kMaxA2dpPeers; ++i) {
      if (peers[i].used && peers[i].conn_hdl != ESP_A2D_INVALID_CONN_HDL) {
        esp_a2d_sink_disconnect_by_handle(peers[i].conn_hdl);
      }
      ClearPeer(&peers[i]);
    }
    for (int i = 0; i < kMaxA2dpPeers; ++i) {
      g_call_paused_peers[i] = CallPeerSnapshot{};
    }
    g_call_snapshot_active = false;
    CancelResumeWaitLocked();
    resume_timer = g_resume_timer;
    g_resume_timer = nullptr;
  }
  if (resume_timer != nullptr) {
    esp_timer_delete(resume_timer);
  }
  esp_a2d_sink_deinit();
  inited = false;
  connected = false;
  std::lock_guard<std::recursive_mutex> lock(g_peers_mutex);
  ClearOutput();
  return ESP_OK;
}

void BtA2dpSinkEnterCallRoute(void) {
  CallPeerSnapshot snapshots[kMaxA2dpPeers];
  {
    std::lock_guard<std::recursive_mutex> lock(g_peers_mutex);
    if (g_call_snapshot_active) {
      return;
    }
    CancelResumeWaitLocked();
    g_call_snapshot_active = true;
    g_call_dropped_packets.store(0);
    for (int i = 0; i < kMaxA2dpPeers; ++i) {
      snapshots[i] = CallPeerSnapshot{};
      g_call_paused_peers[i] = CallPeerSnapshot{};
      if (!peers[i].used || peers[i].conn_hdl == ESP_A2D_INVALID_CONN_HDL) {
        continue;
      }
      snapshots[i].valid = true;
      snapshots[i].conn_hdl = peers[i].conn_hdl;
      memcpy(snapshots[i].bda, peers[i].bda, sizeof(snapshots[i].bda));
      snapshots[i].was_playing =
          peers[i].streaming || (peers[i].conn_hdl == active_hdl && streaming);
      snapshots[i].was_active = peers[i].conn_hdl == active_hdl;
      g_call_paused_peers[i] = snapshots[i];
    }
  }

  // Gate the output before the pause requests so no new A2DP PCM reaches the
  // codec, and drop whatever is still queued.
  AudioPlaybackSetCallRouteActive(true);
  AudioPlaybackFlush();
  FlushRawQueue();
  ResetDecoder();

  int paused = 0;
  for (int i = 0; i < kMaxA2dpPeers; ++i) {
    if (!snapshots[i].valid) {
      continue;
    }
    // Pause every connected peer, including one connected only for A2DP.
    BtAvrcpPauseByHandle(snapshots[i].conn_hdl);
    ++paused;
  }
  ESP_LOGI(kTag, "call route entered, paused %d peer(s)", paused);
}

void BtA2dpSinkExitCallRoute(void) {
  CallPeerSnapshot snapshots[kMaxA2dpPeers];
  {
    std::lock_guard<std::recursive_mutex> lock(g_peers_mutex);
    if (!g_call_snapshot_active) {
      return;
    }
    g_call_snapshot_active = false;
    for (int i = 0; i < kMaxA2dpPeers; ++i) {
      snapshots[i] = g_call_paused_peers[i];
      g_call_paused_peers[i] = CallPeerSnapshot{};
    }
  }

  const uint32_t dropped = g_call_dropped_packets.exchange(0);
  AudioPlaybackSetCallRouteActive(false);
  AudioPlaybackFlush();
  FlushRawQueue();
  ResetDecoder();

  DeferredResume targets[kMaxA2dpPeers];
  int target_count = 0;
  int preferred_index = -1;
  bool preferred_streaming = false;
  int skipped = 0;
  {
    std::lock_guard<std::recursive_mutex> lock(g_peers_mutex);
    for (int i = 0; i < kMaxA2dpPeers; ++i) {
      if (!snapshots[i].valid) {
        continue;
      }
      if (!snapshots[i].was_playing) {
        ++skipped;
        continue;
      }
      char bda_str[18] = {0};
      BdaToStr(snapshots[i].bda, bda_str, sizeof(bda_str));
      const esp_a2d_conn_hdl_t hdl =
          ResolveLinkedHandle(snapshots[i].bda, snapshots[i].conn_hdl);
      if (hdl == ESP_A2D_INVALID_CONN_HDL) {
        ESP_LOGI(kTag, "call ended, peer %s disconnected, not resumed",
                 bda_str);
        ++skipped;
        continue;
      }
      targets[target_count].valid = true;
      targets[target_count].conn_hdl = hdl;
      memcpy(targets[target_count].bda, snapshots[i].bda,
             sizeof(targets[target_count].bda));
      if (snapshots[i].was_active && preferred_index < 0) {
        preferred_index = target_count;
        const A2dpPeer* peer = FindPeerByBda(snapshots[i].bda);
        preferred_streaming = peer != nullptr && peer->streaming;
      }
      ++target_count;
    }
  }

  int restored = 0;
  int deferred = 0;
  if (preferred_index >= 0) {
    const DeferredResume& preferred = targets[preferred_index];
    DeferredResume others[kMaxA2dpPeers];
    int other_count = 0;
    for (int i = 0; i < target_count; ++i) {
      if (i != preferred_index) {
        others[other_count++] = targets[i];
      }
    }
    if (preferred_streaming) {
      // Select the pre-call source before letting the other streams start,
      // so the stack keeps rendering it.
      const esp_err_t err = esp_a2d_sink_set_active_device(preferred.conn_hdl);
      if (err != ESP_OK) {
        ESP_LOGW(kTag, "select preferred handle=%u failed: %s",
                 static_cast<unsigned>(preferred.conn_hdl),
                 esp_err_to_name(err));
      }
      for (int i = 0; i < other_count; ++i) {
        BtAvrcpPlayByHandle(others[i].conn_hdl);
        ++restored;
      }
    } else {
      if (other_count > 0) {
        std::lock_guard<std::recursive_mutex> lock(g_peers_mutex);
        CancelResumeWaitLocked();
        g_resume_waiting = true;
        memcpy(g_resume_preferred_bda, preferred.bda,
               sizeof(g_resume_preferred_bda));
        for (int i = 0; i < kMaxA2dpPeers; ++i) {
          g_resume_deferred[i] = i < other_count ? others[i] : DeferredResume{};
        }
        deferred = other_count;
        StartResumeTimerLocked();
      }
      // Select the pre-call source and let the stack ask it to play when it
      // is idle.
      const esp_err_t err = esp_a2d_sink_set_active_device(preferred.conn_hdl);
      if (err != ESP_OK) {
        ESP_LOGW(
            kTag, "select preferred handle=%u failed: %s, playing directly",
            static_cast<unsigned>(preferred.conn_hdl), esp_err_to_name(err));
        BtAvrcpPlayByHandle(preferred.conn_hdl);
      }
    }
  } else {
    for (int i = 0; i < target_count; ++i) {
      BtAvrcpPlayByHandle(targets[i].conn_hdl);
      ++restored;
    }
  }
  const esp_a2d_conn_hdl_t preferred_hdl =
      preferred_index >= 0 ? targets[preferred_index].conn_hdl
                           : ESP_A2D_INVALID_CONN_HDL;
  ESP_LOGI(kTag,
           "call route exited, dropped %" PRIu32
           " packets, preferred=%u, resumed %d peer(s), deferred %d,"
           " skipped %d",
           dropped, static_cast<unsigned>(preferred_hdl), restored, deferred,
           skipped);
}

bool BtA2dpSinkIsConnected(void) { return connected; }

bool BtA2dpSinkIsStreaming(void) { return streaming; }

uint32_t BtA2dpSinkSampleRate(void) { return sample_rate; }

uint32_t BtA2dpSinkPcmPackets(void) { return pcm_packets; }

uint32_t BtA2dpSinkPcmBytes(void) { return pcm_bytes; }

}  // namespace twin_a2dp_sink
