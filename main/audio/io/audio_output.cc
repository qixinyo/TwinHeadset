#include "audio/io/audio_output.h"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <mutex>

#include <esp_err.h>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include "audio/codecs/audio_codec.h"
#include "audio/io/audio_task_core.h"

namespace twin_a2dp_sink {
namespace {

constexpr char kTag[] = "AudioOutput";
constexpr int kSourceCount = 3;
constexpr int kWriteMs = 10;
constexpr int kQueueMs = 40;
// Calls keep less PCM queued, because every queued sample adds call latency.
constexpr int kCallQueueMs = 20;
constexpr int kTaskStackBytes = 4096;
// Below audio_input, above every decoder.
constexpr int kTaskPriority = 14;
constexpr int kWaitMs = 20;
constexpr int kErrorRetryMs = 20;
// Longer than the 1 s driver timeout of a blocked write.
constexpr int kStopTimeoutMs = 1500;
constexpr int64_t kErrorLogIntervalUs = 2000000;
// The I2S DMA queue holds about 33 ms, so a gap between two writes beyond that
// is audible. A much longer gap is a pause of the source, not an underrun.
constexpr int64_t kUnderrunMinGapUs = 33000;
constexpr int64_t kUnderrunMaxGapUs = 500000;

AudioCodec* g_codec = nullptr;
std::atomic<bool> g_running{false};
std::atomic<TaskHandle_t> g_task{nullptr};
std::atomic<uint32_t> g_underruns{0};

// Wakes the output task. The other semaphores wake the producer of one source.
// All of them are kept after AudioOutputStop(), because a producer may still be
// waiting.
SemaphoreHandle_t g_data_ready = nullptr;
SemaphoreHandle_t g_space_ready[kSourceCount] = {};

// The fields below are guarded by g_mutex. The queue only ever holds PCM of
// g_playing, because a source change clears it.
std::mutex g_mutex;
int16_t* g_queue = nullptr;
int g_queue_samples = 0;
int g_call_queue_samples = 0;
int g_head = 0;
int g_count = 0;
bool g_writing = false;
bool g_active[kSourceCount] = {true, false, false};
AudioOutputSource g_playing = AudioOutputSource::kMusic;
// Changes whenever queued PCM is dropped, so a blocked producer can notice.
uint32_t g_generation = 0;

// Used only by the output task.
int16_t* g_write_buffer = nullptr;
int g_write_samples = 0;

int Index(AudioOutputSource source) { return static_cast<int>(source); }

void WakeProducers() {
  for (SemaphoreHandle_t semaphore : g_space_ready) {
    if (semaphore != nullptr) {
      xSemaphoreGive(semaphore);
    }
  }
}

void DropQueueLocked() {
  g_head = 0;
  g_count = 0;
  ++g_generation;
}

// Copies up to `samples` samples into the queue. Returns the number copied.
int EnqueueLocked(AudioOutputSource source, const int16_t* data, int samples) {
  const int limit = source == AudioOutputSource::kCall ? g_call_queue_samples
                                                       : g_queue_samples;
  const int space = limit - g_count;
  int count = samples < space ? samples : space;
  if (count <= 0) {
    return 0;
  }
  count -= count % g_codec->OutputChannels();
  const int tail = (g_head + g_count) % g_queue_samples;
  const int first =
      count < g_queue_samples - tail ? count : g_queue_samples - tail;
  memcpy(g_queue + tail, data, static_cast<size_t>(first) * sizeof(int16_t));
  memcpy(g_queue, data + first,
         static_cast<size_t>(count - first) * sizeof(int16_t));
  g_count += count;
  return count;
}

// Moves the next chunk into the write buffer. Returns its sample count.
int DequeueLocked() {
  const int count = g_count < g_write_samples ? g_count : g_write_samples;
  if (count <= 0) {
    return 0;
  }
  const int first =
      count < g_queue_samples - g_head ? count : g_queue_samples - g_head;
  memcpy(g_write_buffer, g_queue + g_head,
         static_cast<size_t>(first) * sizeof(int16_t));
  memcpy(g_write_buffer + first, g_queue,
         static_cast<size_t>(count - first) * sizeof(int16_t));
  g_head = (g_head + count) % g_queue_samples;
  g_count -= count;
  return count;
}

esp_err_t WriteToCodec(int samples) {
  if (!g_codec->OutputEnabled()) {
    const esp_err_t err = g_codec->EnableOutput(true);
    if (err != ESP_OK) {
      return err;
    }
  }
  return g_codec->Write(g_write_buffer, samples);
}

void OutputTask(void* /*arg*/) {
  uint32_t last_generation = 0;
  int64_t last_write_us = 0;
  int64_t last_error_log_us = -kErrorLogIntervalUs;

  while (g_running.load()) {
    int samples = 0;
    uint32_t generation = 0;
    AudioOutputSource source = AudioOutputSource::kMusic;
    {
      std::lock_guard<std::mutex> lock(g_mutex);
      samples = DequeueLocked();
      g_writing = samples > 0;
      generation = g_generation;
      source = g_playing;
    }
    if (samples == 0) {
      xSemaphoreTake(g_data_ready, portMAX_DELAY);
      continue;
    }
    // Let the producer refill the queue while this chunk is being written.
    xSemaphoreGive(g_space_ready[Index(source)]);

    if (last_write_us != 0 && generation == last_generation) {
      const int64_t gap_us = esp_timer_get_time() - last_write_us;
      if (gap_us > kUnderrunMinGapUs && gap_us < kUnderrunMaxGapUs) {
        g_underruns.fetch_add(1);
      }
    }

    const esp_err_t err = WriteToCodec(samples);
    last_generation = generation;
    last_write_us = esp_timer_get_time();
    {
      std::lock_guard<std::mutex> lock(g_mutex);
      g_writing = false;
    }
    if (err != ESP_OK) {
      if (last_write_us - last_error_log_us >= kErrorLogIntervalUs) {
        ESP_LOGE(kTag, "codec output failed: %s", esp_err_to_name(err));
        last_error_log_us = last_write_us;
      }
      // Nothing paces the producers while writes fail.
      vTaskDelay(pdMS_TO_TICKS(kErrorRetryMs));
    }
  }
  g_task.store(nullptr);
  vTaskDelete(nullptr);
}

void FreeBuffers() {
  std::lock_guard<std::mutex> lock(g_mutex);
  DropQueueLocked();
  heap_caps_free(g_queue);
  g_queue = nullptr;
  heap_caps_free(g_write_buffer);
  g_write_buffer = nullptr;
  g_codec = nullptr;
}

bool CreateSemaphores() {
  if (g_data_ready == nullptr) {
    g_data_ready = xSemaphoreCreateBinary();
  }
  bool created = g_data_ready != nullptr;
  for (SemaphoreHandle_t& semaphore : g_space_ready) {
    if (semaphore == nullptr) {
      semaphore = xSemaphoreCreateBinary();
    }
    created = created && semaphore != nullptr;
  }
  return created;
}

}  // namespace

esp_err_t AudioOutputStart(AudioCodec* codec) {
  if (codec == nullptr) {
    return ESP_ERR_INVALID_ARG;
  }
  if (g_running.load()) {
    return ESP_OK;
  }
  if (g_task.load() != nullptr) {
    return ESP_ERR_INVALID_STATE;
  }
  const int channels = codec->OutputChannels();
  const int rate = codec->OutputSampleRate();
  if (rate <= 0 || channels < 1 || channels > 2) {
    ESP_LOGE(kTag, "codec does not support playback, rate=%d channels=%d", rate,
             channels);
    return ESP_ERR_NOT_SUPPORTED;
  }
  if (!CreateSemaphores()) {
    return ESP_ERR_NO_MEM;
  }

  {
    std::lock_guard<std::mutex> lock(g_mutex);
    g_codec = codec;
    g_write_samples = rate * kWriteMs / 1000 * channels;
    g_queue_samples = rate * kQueueMs / 1000 * channels;
    g_call_queue_samples = rate * kCallQueueMs / 1000 * channels;
    g_queue = static_cast<int16_t*>(heap_caps_malloc_prefer(
        static_cast<size_t>(g_queue_samples) * sizeof(int16_t), 2,
        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT,
        MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    g_write_buffer = static_cast<int16_t*>(
        heap_caps_malloc(static_cast<size_t>(g_write_samples) * sizeof(int16_t),
                         MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    g_active[Index(AudioOutputSource::kPrompt)] = false;
    g_active[Index(AudioOutputSource::kCall)] = false;
    g_playing = AudioOutputSource::kMusic;
    g_writing = false;
    DropQueueLocked();
  }
  if (g_queue == nullptr || g_write_buffer == nullptr) {
    ESP_LOGE(kTag, "output buffer allocation failed");
    FreeBuffers();
    return ESP_ERR_NO_MEM;
  }

  g_running.store(true);
  TaskHandle_t task = nullptr;
  if (xTaskCreatePinnedToCore(OutputTask, "audio_output", kTaskStackBytes,
                              nullptr, kTaskPriority, &task,
                              kAudioTaskCore) != pdPASS) {
    ESP_LOGE(kTag, "output task create failed");
    g_running.store(false);
    FreeBuffers();
    return ESP_ERR_NO_MEM;
  }
  g_task.store(task);
  ESP_LOGI(kTag, "output ready, rate=%d channels=%d", rate, channels);
  return ESP_OK;
}

void AudioOutputStop() {
  if (!g_running.load()) {
    return;
  }
  g_running.store(false);
  WakeProducers();
  xSemaphoreGive(g_data_ready);
  for (int waited = 0; waited < kStopTimeoutMs && g_task.load() != nullptr;
       waited += 10) {
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  if (g_task.load() != nullptr) {
    ESP_LOGW(kTag, "output task did not stop in time");
    return;
  }
  FreeBuffers();
}

void AudioOutputSetSourceActive(AudioOutputSource source, bool active) {
  if (source == AudioOutputSource::kMusic) {
    return;  // Music is always the fallback.
  }
  {
    std::lock_guard<std::mutex> lock(g_mutex);
    g_active[Index(source)] = active;
    AudioOutputSource playing = AudioOutputSource::kMusic;
    if (g_active[Index(AudioOutputSource::kCall)]) {
      playing = AudioOutputSource::kCall;
    } else if (g_active[Index(AudioOutputSource::kPrompt)]) {
      playing = AudioOutputSource::kPrompt;
    }
    if (playing == g_playing) {
      return;
    }
    g_playing = playing;
    DropQueueLocked();
  }
  WakeProducers();
}

esp_err_t AudioOutputSubmit(AudioOutputSource source, const int16_t* data,
                            int samples) {
  if (data == nullptr || samples <= 0) {
    return ESP_ERR_INVALID_ARG;
  }
  bool started = false;
  uint32_t generation = 0;
  int offset = 0;
  while (offset < samples) {
    int copied = 0;
    {
      std::lock_guard<std::mutex> lock(g_mutex);
      if (!g_running.load() || g_queue == nullptr || g_playing != source) {
        return ESP_ERR_INVALID_STATE;
      }
      if (!started) {
        if (samples % g_codec->OutputChannels() != 0) {
          return ESP_ERR_INVALID_ARG;
        }
        started = true;
        generation = g_generation;
      } else if (generation != g_generation) {
        return ESP_ERR_INVALID_STATE;
      }
      copied = EnqueueLocked(source, data + offset, samples - offset);
    }
    if (copied > 0) {
      offset += copied;
      xSemaphoreGive(g_data_ready);
    } else {
      xSemaphoreTake(g_space_ready[Index(source)], pdMS_TO_TICKS(kWaitMs));
    }
  }
  return ESP_OK;
}

void AudioOutputFlush(AudioOutputSource source) {
  {
    std::lock_guard<std::mutex> lock(g_mutex);
    if (g_playing != source) {
      return;
    }
    DropQueueLocked();
  }
  WakeProducers();
}

void AudioOutputDrain(AudioOutputSource source, int timeout_ms) {
  for (int waited = 0; waited < timeout_ms && g_running.load(); waited += 10) {
    {
      std::lock_guard<std::mutex> lock(g_mutex);
      if (g_playing != source || (g_count == 0 && !g_writing)) {
        return;
      }
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

uint32_t AudioOutputUnderruns() { return g_underruns.load(); }

}  // namespace twin_a2dp_sink
