#include "audio/io/audio_input.h"

#include <atomic>
#include <cinttypes>
#include <cstdint>
#include <cstring>

#include <esp_err.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include "audio/codecs/audio_codec.h"
#include "audio/io/audio_task_core.h"
#include "audio/io/drop_oldest_queue.h"

namespace twin_a2dp_sink {
namespace {

constexpr char kTag[] = "AudioInput";
constexpr int kFramesPerSecond = 100;  // 10 ms frames.
constexpr int kQueueDepth = 8;         // 80 ms.
constexpr int kTaskStackBytes = 4096;
// Above every other audio task.
constexpr int kTaskPriority = 15;
// ES8311 capture clips at 30 dB. 20 dB keeps headroom for speech peaks.
constexpr float kMicGainDb = 20.0f;
constexpr int kEnableRetryMs = 1000;
constexpr int kReadRetryMs = 20;
// Longer than the 1 s driver timeout of a blocked read.
constexpr int kStopTimeoutMs = 1500;

AudioCodec* g_codec = nullptr;
std::atomic<bool> g_running{false};
std::atomic<bool> g_capture{false};
std::atomic<uint32_t> g_generation{0};
std::atomic<TaskHandle_t> g_task{nullptr};
SemaphoreHandle_t g_wake = nullptr;
DropOldestQueue<AudioInputFrame> g_queue;
int g_frame_samples = 0;
int16_t g_read_buffer[kAudioInputMaxFrameSamples];

std::atomic<uint32_t> g_frames{0};
std::atomic<uint32_t> g_dma_overruns{0};
std::atomic<uint32_t> g_dropped_frames{0};
std::atomic<uint32_t> g_read_errors{0};
std::atomic<uint32_t> g_max_read_interval_ms{0};

void ResetStats() {
  g_frames.store(0);
  g_dma_overruns.store(0);
  g_dropped_frames.store(0);
  g_read_errors.store(0);
  g_max_read_interval_ms.store(0);
}

bool OpenMicrophone(bool log_failure) {
  esp_err_t err = g_codec->EnableInput(true);
  if (err != ESP_OK) {
    if (log_failure) {
      ESP_LOGE(kTag, "enable microphone failed: %s", esp_err_to_name(err));
    }
    return false;
  }
  // Set the gain every time, so it does not depend on backend defaults.
  err = g_codec->SetInputGain(kMicGainDb);
  if (err != ESP_OK) {
    ESP_LOGW(kTag, "set microphone gain failed: %s", esp_err_to_name(err));
  }
  ESP_LOGI(kTag, "capture started, rate=%d frame=%d samples",
           g_codec->InputSampleRate(), g_frame_samples);
  return true;
}

void CloseMicrophone() {
  g_codec->EnableInput(false);
  const AudioInputStats stats = AudioInputGetStats();
  ESP_LOGI(kTag,
           "capture stopped, frames=%" PRIu32 " dma_overruns=%" PRIu32
           " dropped=%" PRIu32 " read_errors=%" PRIu32
           " max_interval=%" PRIu32 " ms stack_free=%u",
           stats.frames, stats.dma_overruns, stats.dropped_frames,
           stats.read_errors, stats.max_read_interval_ms,
           static_cast<unsigned>(uxTaskGetStackHighWaterMark(nullptr)));
}

void InputTask(void* /*arg*/) {
  bool open = false;
  bool enable_failed = false;
  uint32_t session = 0;
  uint32_t overrun_base = 0;
  int64_t last_read_us = 0;

  while (g_running.load()) {
    if (!g_capture.load()) {
      if (open) {
        CloseMicrophone();
        open = false;
      }
      enable_failed = false;
      xSemaphoreTake(g_wake, portMAX_DELAY);
      continue;
    }

    const uint32_t generation = g_generation.load();
    if (!open) {
      if (!OpenMicrophone(!enable_failed)) {
        enable_failed = true;
        xSemaphoreTake(g_wake, pdMS_TO_TICKS(kEnableRetryMs));
        continue;
      }
      open = true;
      enable_failed = false;
      last_read_us = 0;
    }
    if (generation != session) {
      session = generation;
      last_read_us = 0;
    }

    const esp_err_t err = g_codec->Read(g_read_buffer, g_frame_samples);
    if (err != ESP_OK) {
      g_read_errors.fetch_add(1);
      last_read_us = 0;
      vTaskDelay(pdMS_TO_TICKS(kReadRetryMs));
      continue;
    }

    const int64_t now_us = esp_timer_get_time();
    if (last_read_us == 0) {
      // Buffers lost while the microphone was idle or being opened are not
      // capture losses, so count from the first frame.
      overrun_base = g_codec->InputOverruns() - g_dma_overruns.load();
    } else {
      const uint32_t interval_ms =
          static_cast<uint32_t>((now_us - last_read_us) / 1000);
      if (interval_ms > g_max_read_interval_ms.load()) {
        g_max_read_interval_ms.store(interval_ms);
      }
      g_dma_overruns.store(g_codec->InputOverruns() - overrun_base);
    }
    last_read_us = now_us;

    const int dropped = g_queue.Push([generation](AudioInputFrame* frame) {
      frame->generation = generation;
      frame->samples = g_frame_samples;
      memcpy(frame->pcm, g_read_buffer,
             static_cast<size_t>(g_frame_samples) * sizeof(int16_t));
    });
    g_frames.fetch_add(1);
    if (dropped > 0) {
      g_dropped_frames.fetch_add(static_cast<uint32_t>(dropped));
    }
  }

  if (open) {
    CloseMicrophone();
  }
  g_task.store(nullptr);
  vTaskDelete(nullptr);
}

}  // namespace

esp_err_t AudioInputStart(AudioCodec* codec) {
  if (codec == nullptr) {
    return ESP_ERR_INVALID_ARG;
  }
  if (g_running.load()) {
    return ESP_OK;
  }
  if (g_task.load() != nullptr) {
    return ESP_ERR_INVALID_STATE;
  }
  const int rate = codec->InputSampleRate();
  const int frame_samples = rate / kFramesPerSecond;
  if (codec->InputChannels() != 1 || frame_samples <= 0 ||
      frame_samples > kAudioInputMaxFrameSamples) {
    ESP_LOGE(kTag, "unsupported capture format, rate=%d channels=%d", rate,
             codec->InputChannels());
    return ESP_ERR_NOT_SUPPORTED;
  }
  if (g_wake == nullptr) {
    g_wake = xSemaphoreCreateBinary();
    if (g_wake == nullptr) {
      return ESP_ERR_NO_MEM;
    }
  }
  const esp_err_t err = g_queue.Init(kQueueDepth);
  if (err != ESP_OK) {
    ESP_LOGE(kTag, "capture queue create failed: %s", esp_err_to_name(err));
    return err;
  }

  g_codec = codec;
  g_frame_samples = frame_samples;
  g_capture.store(false);
  ResetStats();
  g_running.store(true);
  TaskHandle_t task = nullptr;
  if (xTaskCreatePinnedToCore(InputTask, "audio_input", kTaskStackBytes,
                              nullptr, kTaskPriority, &task,
                              kAudioTaskCore) != pdPASS) {
    ESP_LOGE(kTag, "input task create failed");
    g_running.store(false);
    g_queue.Deinit();
    g_codec = nullptr;
    return ESP_ERR_NO_MEM;
  }
  g_task.store(task);
  ESP_LOGI(kTag, "input ready, rate=%d", rate);
  return ESP_OK;
}

void AudioInputStop() {
  if (!g_running.load()) {
    return;
  }
  g_capture.store(false);
  g_running.store(false);
  xSemaphoreGive(g_wake);
  for (int waited = 0; waited < kStopTimeoutMs && g_task.load() != nullptr;
       waited += 10) {
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  if (g_task.load() != nullptr) {
    ESP_LOGW(kTag, "input task did not stop in time");
    return;
  }
  g_queue.Deinit();
  g_codec = nullptr;
}

void AudioInputSetCapture(bool enable) {
  if (!g_running.load() || g_capture.load() == enable) {
    return;
  }
  if (enable) {
    ResetStats();
    g_generation.fetch_add(1);
    g_queue.Clear();
  }
  g_capture.store(enable);
  xSemaphoreGive(g_wake);
}

bool AudioInputReceive(AudioInputFrame* frame, TickType_t timeout) {
  while (g_queue.Pop(frame, timeout)) {
    if (frame->generation == g_generation.load()) {
      return true;
    }
  }
  return false;
}

int AudioInputSampleRate() {
  return g_codec != nullptr ? g_codec->InputSampleRate() : 0;
}

AudioInputStats AudioInputGetStats() {
  AudioInputStats stats;
  stats.frames = g_frames.load();
  stats.dma_overruns = g_dma_overruns.load();
  stats.dropped_frames = g_dropped_frames.load();
  stats.read_errors = g_read_errors.load();
  stats.max_read_interval_ms = g_max_read_interval_ms.load();
  return stats;
}

}  // namespace twin_a2dp_sink
