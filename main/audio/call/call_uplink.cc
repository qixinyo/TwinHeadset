#include "audio/call/call_uplink.h"

#include <atomic>
#include <cinttypes>
#include <cstdint>

#include <esp_err.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "audio/io/audio_input.h"
#include "audio/io/audio_task_core.h"
#include "audio/processing/audio_resampler.h"
#include "audio/processing/msbc_codec.h"
#include "bt_sink/bt_hf_client.h"

namespace twin_a2dp_sink {
namespace {

constexpr char kTag[] = "CallUplink";
constexpr int kTaskStackBytes = 8192;
constexpr int kTaskPriority = 10;
constexpr int kIdlePollMs = 20;
constexpr int kReceiveTimeoutMs = 50;
constexpr int kStopTimeoutMs = 2000;
constexpr TickType_t kLogIntervalTicks = pdMS_TO_TICKS(2000);
constexpr int kNarrowbandRateHz = 8000;
constexpr int kDefaultFrameBytes = 120;
constexpr int kMaxFrameBytes = 240;
constexpr int kMaxFrameSamples = kMaxFrameBytes / 2;
// 10 ms at 16 kHz is 160 samples. The rest is margin for the resampler.
constexpr int kMaxResampledSamples = 256;

std::atomic<bool> g_running{false};
std::atomic<TaskHandle_t> g_task{nullptr};

// The state below is used only by the uplink task.
AudioInputFrame g_mic_frame;
AudioResampler g_resampler;
MsbcEncoder g_encoder;
int16_t g_resampled[kMaxResampledSamples];
int16_t g_pending[kMaxFrameSamples];
int g_pending_samples = 0;
int g_frame_samples = 0;
bool g_wideband = false;
uint32_t g_sent = 0;
uint32_t g_failures = 0;
uint32_t g_convert_failures = 0;
uint32_t g_logged_problems = 0;
TickType_t g_last_log = 0;

bool CaptureNeeded() {
  const BtHfCallState state = BtHfClientGetCallState();
  return BtHfClientIsCallRouteActive() && BtHfClientIsAudioConnected() &&
         (state == kHfCallStateAnswering || state == kHfCallStateActive);
}

// Logs capture losses and failed frames, at most once per interval. This runs
// here rather than in the input task, because logging would delay capture.
void LogProblems() {
  const AudioInputStats stats = AudioInputGetStats();
  const uint32_t problems = stats.dma_overruns + stats.dropped_frames +
                            stats.read_errors + g_convert_failures + g_failures;
  const TickType_t now = xTaskGetTickCount();
  if (problems == g_logged_problems || now - g_last_log < kLogIntervalTicks) {
    return;
  }
  g_logged_problems = problems;
  g_last_log = now;
  ESP_LOGW(kTag,
           "dma_overruns=%" PRIu32 " dropped=%" PRIu32 " read_errors=%" PRIu32
           " max_interval=%" PRIu32 " ms, convert_failed=%" PRIu32
           " sent=%" PRIu32 " send_failed=%" PRIu32,
           stats.dma_overruns, stats.dropped_frames, stats.read_errors,
           stats.max_read_interval_ms, g_convert_failures, g_sent, g_failures);
}

void BeginSession() {
  g_pending_samples = 0;
  g_frame_samples = 0;
  g_sent = 0;
  g_failures = 0;
  g_convert_failures = 0;
  g_logged_problems = 0;
  g_last_log = xTaskGetTickCount();
  AudioInputSetCapture(true);
}

void EndSession() {
  AudioInputSetCapture(false);
  g_encoder.Close();
  g_resampler.Close();
  ESP_LOGI(kTag,
           "uplink stopped, convert_failed=%" PRIu32 " sent=%" PRIu32
           " send_failed=%" PRIu32,
           g_convert_failures, g_sent, g_failures);
}

// Follows the negotiated codec. A change discards the partly filled frame.
void UpdateFrameFormat() {
  const bool wideband = BtHfClientGetAudioSampleRate() == kMsbcSampleRateHz;
  int frame_samples = kMsbcFrameSamples;
  if (!wideband) {
    int frame_bytes = BtHfClientGetPreferredFrameSize();
    if (frame_bytes == 0 || frame_bytes % 2 != 0 ||
        frame_bytes > kMaxFrameBytes) {
      frame_bytes = kDefaultFrameBytes;
    }
    frame_samples = frame_bytes / 2;
  }
  if (wideband == g_wideband && frame_samples == g_frame_samples) {
    return;
  }
  g_wideband = wideband;
  g_frame_samples = frame_samples;
  g_pending_samples = 0;
  ESP_LOGI(kTag, "uplink format %s, frame=%d samples",
           wideband ? "mSBC" : "CVSD", frame_samples);
}

void SendPendingFrame() {
  esp_err_t err = ESP_OK;
  if (g_wideband) {
    uint8_t encoded[kMsbcFrameBytes];
    err = g_encoder.Encode(g_pending, encoded);
    if (err == ESP_OK) {
      err = BtHfClientSendAudio(encoded, kMsbcFrameBytes);
    }
  } else {
    err = BtHfClientSendAudio(
        reinterpret_cast<const uint8_t*>(g_pending),
        static_cast<uint16_t>(g_frame_samples * sizeof(int16_t)));
  }
  if (err == ESP_OK) {
    ++g_sent;
  } else {
    ++g_failures;
  }
}

void ProcessMicFrame() {
  UpdateFrameFormat();
  const int rate = g_wideband ? kMsbcSampleRateHz : kNarrowbandRateHz;
  if (g_resampler.Configure(AudioInputSampleRate(), 1, rate, 1) != ESP_OK) {
    ++g_convert_failures;
    return;
  }
  const int produced = g_resampler.Process(g_mic_frame.pcm, g_mic_frame.samples,
                                           g_resampled, kMaxResampledSamples);
  if (produced < 0) {
    ++g_convert_failures;
    return;
  }
  for (int i = 0; i < produced; ++i) {
    g_pending[g_pending_samples++] = g_resampled[i];
    if (g_pending_samples == g_frame_samples) {
      SendPendingFrame();
      g_pending_samples = 0;
    }
  }
}

void UplinkTask(void* /*arg*/) {
  bool active = false;
  while (g_running.load()) {
    const bool needed = CaptureNeeded();
    if (needed != active) {
      active = needed;
      if (active) {
        BeginSession();
      } else {
        EndSession();
      }
    }
    if (!active) {
      vTaskDelay(pdMS_TO_TICKS(kIdlePollMs));
      continue;
    }
    if (AudioInputReceive(&g_mic_frame, pdMS_TO_TICKS(kReceiveTimeoutMs))) {
      ProcessMicFrame();
    }
    LogProblems();
  }
  if (active) {
    EndSession();
  }
  g_task.store(nullptr);
  vTaskDelete(nullptr);
}

}  // namespace

esp_err_t CallUplinkStart() {
  if (g_running.load()) {
    return ESP_OK;
  }
  if (g_task.load() != nullptr) {
    return ESP_ERR_INVALID_STATE;
  }
  g_running.store(true);
  TaskHandle_t task = nullptr;
  if (xTaskCreatePinnedToCore(UplinkTask, "call_up", kTaskStackBytes, nullptr,
                              kTaskPriority, &task,
                              kAudioTaskCore) != pdPASS) {
    ESP_LOGE(kTag, "uplink task create failed");
    g_running.store(false);
    return ESP_ERR_NO_MEM;
  }
  g_task.store(task);
  return ESP_OK;
}

void CallUplinkStop() {
  if (!g_running.load()) {
    return;
  }
  g_running.store(false);
  for (int waited = 0; waited < kStopTimeoutMs && g_task.load() != nullptr;
       waited += 10) {
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  if (g_task.load() != nullptr) {
    ESP_LOGW(kTag, "uplink task did not stop in time");
  }
}

}  // namespace twin_a2dp_sink
