#include "audio/call/call_downlink.h"

#include <algorithm>
#include <atomic>
#include <cinttypes>
#include <cstdint>
#include <cstring>

#include <esp_err.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "audio/call/local_ringtone.h"
#include "audio/io/audio_output.h"
#include "audio/io/audio_task_core.h"
#include "audio/io/drop_oldest_queue.h"
#include "audio/playback/audio_playback.h"
#include "audio/processing/audio_resampler.h"
#include "audio/processing/msbc_codec.h"
#include "bt_sink/bt_hf_client.h"

namespace twin_a2dp_sink {
namespace {

constexpr char kTag[] = "CallDownlink";
constexpr int kTaskStackBytes = 8192;
constexpr int kTaskPriority = 11;
constexpr int kIdlePollMs = 20;
constexpr int kBufferPollMs = 10;
constexpr int kStopTimeoutMs = 2000;
constexpr TickType_t kLogIntervalTicks = pdMS_TO_TICKS(2000);
constexpr int kNarrowbandRateHz = 8000;
// Bluedroid reports the SCO packet length in one byte.
constexpr int kMaxPacketBytes = 256;
constexpr int kDefaultPacketBytes = 120;
constexpr int kQueueDepth = 32;  // 240 ms of 7.5 ms packets.
// Audio collected before playback starts. It fills the output queue and the
// I2S DMA queue, which then absorb the SCO scheduling jitter.
constexpr int kPrebufferMs = 60;
constexpr int kMaxPrebufferPackets = kQueueDepth - 8;
// Wait this long for a late packet, then replace the same duration. It must
// stay below kPrebufferMs, or the output runs dry while waiting.
constexpr int kGapMs = 20;
// Collect kPrebufferMs again after 300 ms without packets.
constexpr int kMaxGaps = 300 / kGapMs;
constexpr int kMaxMonoSamples = kMsbcSampleRateHz * kGapMs / 1000;
// kGapMs of 48 kHz stereo, plus margin for the resampler.
constexpr int kMaxOutputSamples = 2304;

static_assert(kMaxMonoSamples >= kMsbcDecodeCapacitySamples &&
                  kMaxMonoSamples >= kMaxPacketBytes / 2,
              "the mono buffer must hold any decoded packet");

struct DownlinkPacket {
  uint16_t len;
  bool wideband;
  bool lost;
  uint8_t data[kMaxPacketBytes];
};

enum class Mode {
  kIdle,     // No call.
  kWaiting,  // Call without audio yet.
  kLocalRing,
  kSco,
};

std::atomic<bool> g_running{false};
std::atomic<TaskHandle_t> g_task{nullptr};
std::atomic<uint32_t> g_dropped{0};
DropOldestQueue<DownlinkPacket> g_queue;
int g_output_rate = 0;
int g_output_channels = 0;

// The state below is used only by the downlink task.
DownlinkPacket g_packet;
AudioResampler g_resampler;
MsbcDecoder g_decoder;
LocalRingtone g_ringtone;
int16_t g_mono[kMaxMonoSamples];
int16_t g_output[kMaxOutputSamples];
bool g_playing = false;
bool g_wideband = false;
int g_gaps_in_row = 0;
uint32_t g_packets = 0;
uint32_t g_lost = 0;
uint32_t g_gaps = 0;
uint32_t g_underrun_base = 0;
uint32_t g_logged_problems = 0;
TickType_t g_last_log = 0;

// Runs in the Bluetooth host task, so it only copies the packet.
void OnDownlinkAudio(const uint8_t* data, uint16_t len, bool is_bad_frame) {
  if (!g_running.load() || !BtHfClientIsCallRouteActive()) {
    return;
  }
  const bool wideband = BtHfClientGetAudioSampleRate() == kMsbcSampleRateHz;
  const bool lost = is_bad_frame || data == nullptr || len < sizeof(int16_t) ||
                    len > kMaxPacketBytes;
  const int dropped = g_queue.Push([=](DownlinkPacket* packet) {
    packet->len = len;
    packet->wideband = wideband;
    packet->lost = lost;
    if (!lost) {
      memcpy(packet->data, data, len);
    }
  });
  if (dropped > 0) {
    g_dropped.fetch_add(static_cast<uint32_t>(dropped));
  }
}

const char* ModeName(Mode mode) {
  switch (mode) {
    case Mode::kIdle:
      return "idle";
    case Mode::kWaiting:
      return "waiting";
    case Mode::kLocalRing:
      return "local-ring";
    case Mode::kSco:
      return "sco";
  }
  return "unknown";
}

Mode CurrentMode() {
  if (!BtHfClientIsCallRouteActive()) {
    return Mode::kIdle;
  }
  if (BtHfClientIsLocalRingActive()) {
    return Mode::kLocalRing;
  }
  // While ringing, SCO carries audio only when the phone rings in-band.
  if (BtHfClientIsAudioConnected() &&
      (BtHfClientGetCallState() != kHfCallStateRinging ||
       BtHfClientIsInBandRing())) {
    return Mode::kSco;
  }
  return Mode::kWaiting;
}

int NarrowbandPacketSamples() {
  const int bytes = BtHfClientGetPreferredFrameSize();
  return (bytes >= 2 && bytes <= kMaxPacketBytes ? bytes
                                                 : kDefaultPacketBytes) /
         2;
}

int PrebufferPackets() {
  int rate = kMsbcSampleRateHz;
  int packet_samples = kMsbcFrameSamples;
  if (BtHfClientGetAudioSampleRate() != kMsbcSampleRateHz) {
    rate = kNarrowbandRateHz;
    packet_samples = NarrowbandPacketSamples();
  }
  const int samples = rate * kPrebufferMs / 1000;
  const int packets = (samples + packet_samples - 1) / packet_samples;
  return std::min(packets, kMaxPrebufferPackets);
}

uint32_t OutputUnderruns() { return AudioOutputUnderruns() - g_underrun_base; }

void LogProblems() {
  const uint32_t problems =
      g_lost + g_gaps + g_dropped.load() + OutputUnderruns();
  const TickType_t now = xTaskGetTickCount();
  if (problems == g_logged_problems || now - g_last_log < kLogIntervalTicks) {
    return;
  }
  g_logged_problems = problems;
  g_last_log = now;
  ESP_LOGW(kTag,
           "packets=%" PRIu32 " lost=%" PRIu32 " late=%" PRIu32
           " dropped=%" PRIu32 " output_underruns=%" PRIu32,
           g_packets, g_lost, g_gaps, g_dropped.load(), OutputUnderruns());
}

void ChangeMode(Mode from, Mode to) {
  if (from == Mode::kIdle) {
    g_packets = 0;
    g_lost = 0;
    g_gaps = 0;
    g_dropped.store(0);
    g_underrun_base = AudioOutputUnderruns();
    g_logged_problems = 0;
    g_last_log = xTaskGetTickCount();
  }
  g_queue.Clear();
  g_resampler.Reset();
  g_ringtone.Reset();
  g_playing = false;
  g_gaps_in_row = 0;
  ESP_LOGI(kTag, "mode %s -> %s, rate=%d frame_size=%u", ModeName(from),
           ModeName(to), BtHfClientGetAudioSampleRate(),
           static_cast<unsigned>(BtHfClientGetPreferredFrameSize()));
  if (to == Mode::kIdle) {
    g_decoder.Close();
    g_resampler.Close();
    ESP_LOGI(kTag,
             "downlink stopped, packets=%" PRIu32 " lost=%" PRIu32
             " late=%" PRIu32 " dropped=%" PRIu32
             " output_underruns=%" PRIu32,
             g_packets, g_lost, g_gaps, g_dropped.load(), OutputUnderruns());
  }
}

// Queues PCM for the output task, which paces this task. A failure means the
// output does not play the call yet or anymore.
void SubmitOutput(int samples) {
  if (samples > 0 &&
      AudioPlaybackWriteCallOutput(g_output, samples) != ESP_OK) {
    vTaskDelay(pdMS_TO_TICKS(kBufferPollMs));
  }
}

void PlayMono(int samples) {
  const int rate = g_wideband ? kMsbcSampleRateHz : kNarrowbandRateHz;
  if (g_resampler.Configure(rate, 1, g_output_rate, g_output_channels) !=
      ESP_OK) {
    vTaskDelay(pdMS_TO_TICKS(kBufferPollMs));
    return;
  }
  SubmitOutput(
      g_resampler.Process(g_mono, samples, g_output, kMaxOutputSamples));
}

// Decodes g_packet into g_mono. Returns the number of samples.
int DecodePacket() {
  ++g_packets;
  g_wideband = g_packet.wideband;
  if (g_wideband) {
    if (g_packet.lost) {
      ++g_lost;
      g_decoder.Conceal(g_mono);
    } else if (!g_decoder.Decode(g_packet.data, g_packet.len, g_mono)) {
      ++g_lost;
    }
    return kMsbcFrameSamples;
  }
  if (g_packet.lost) {
    ++g_lost;
    const int samples = NarrowbandPacketSamples();
    memset(g_mono, 0, static_cast<size_t>(samples) * sizeof(int16_t));
    return samples;
  }
  const int samples = g_packet.len / static_cast<int>(sizeof(int16_t));
  memcpy(g_mono, g_packet.data, static_cast<size_t>(samples) * sizeof(int16_t));
  return samples;
}

// Fills kGapMs, so the output keeps its cushion while packets are late.
int FillGap() {
  ++g_gaps;
  ++g_gaps_in_row;
  const int rate = g_wideband ? kMsbcSampleRateHz : kNarrowbandRateHz;
  const int samples = rate * kGapMs / 1000;
  int filled = 0;
  if (g_wideband && g_gaps_in_row == 1) {
    g_decoder.Conceal(g_mono);
    filled = kMsbcFrameSamples;
  }
  memset(g_mono + filled, 0,
         static_cast<size_t>(samples - filled) * sizeof(int16_t));
  return samples;
}

void PlaySco() {
  if (!g_playing) {
    if (g_queue.Size() < PrebufferPackets()) {
      vTaskDelay(pdMS_TO_TICKS(kBufferPollMs));
      return;
    }
    g_playing = true;
    g_gaps_in_row = 0;
  }
  if (g_queue.Pop(&g_packet, pdMS_TO_TICKS(kGapMs))) {
    g_gaps_in_row = 0;
    PlayMono(DecodePacket());
    return;
  }
  if (g_gaps_in_row >= kMaxGaps) {
    g_playing = false;
    return;
  }
  PlayMono(FillGap());
}

void DownlinkTask(void* /*arg*/) {
  Mode mode = Mode::kIdle;
  while (g_running.load()) {
    const Mode next = CurrentMode();
    if (next != mode) {
      ChangeMode(mode, next);
      mode = next;
    }
    switch (mode) {
      case Mode::kIdle:
      case Mode::kWaiting:
        vTaskDelay(pdMS_TO_TICKS(kIdlePollMs));
        break;
      case Mode::kLocalRing:
        SubmitOutput(g_ringtone.Fill(g_output, kMaxOutputSamples));
        break;
      case Mode::kSco:
        PlaySco();
        LogProblems();
        break;
    }
  }
  if (mode != Mode::kIdle) {
    ChangeMode(mode, Mode::kIdle);
  }
  g_task.store(nullptr);
  vTaskDelete(nullptr);
}

}  // namespace

esp_err_t CallDownlinkStart(int output_rate, int output_channels) {
  if (g_running.load()) {
    return ESP_OK;
  }
  if (g_task.load() != nullptr) {
    return ESP_ERR_INVALID_STATE;
  }
  const esp_err_t err = g_queue.Init(kQueueDepth);
  if (err != ESP_OK) {
    ESP_LOGE(kTag, "downlink queue create failed: %s", esp_err_to_name(err));
    return err;
  }
  g_output_rate = output_rate;
  g_output_channels = output_channels;
  g_ringtone.Configure(output_rate, output_channels);

  g_running.store(true);
  TaskHandle_t task = nullptr;
  if (xTaskCreatePinnedToCore(DownlinkTask, "call_down", kTaskStackBytes,
                              nullptr, kTaskPriority, &task,
                              kAudioTaskCore) != pdPASS) {
    ESP_LOGE(kTag, "downlink task create failed");
    g_running.store(false);
    g_queue.Deinit();
    return ESP_ERR_NO_MEM;
  }
  g_task.store(task);
  BtHfClientSetAudioDataCallback(OnDownlinkAudio);
  return ESP_OK;
}

void CallDownlinkStop() {
  if (!g_running.load()) {
    return;
  }
  BtHfClientSetAudioDataCallback(nullptr);
  g_running.store(false);
  for (int waited = 0; waited < kStopTimeoutMs && g_task.load() != nullptr;
       waited += 10) {
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  if (g_task.load() != nullptr) {
    ESP_LOGW(kTag, "downlink task did not stop in time");
    return;
  }
  g_queue.Deinit();
}

}  // namespace twin_a2dp_sink
