#include "audio_playback.h"

#include <atomic>
#include <cinttypes>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include <esp_err.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/ringbuf.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include "audio_codec.h"

namespace twin_a2dp_sink {
namespace {

constexpr char kTag[] = "AudioPlayback";
constexpr int kRingBufferBytes = 16 * 1024;
constexpr int kReceiveBytes = 1024;
constexpr int kTaskStackBytes = 8192;
constexpr int kTaskPriority = 12;
// Written chunks between two progress logs, about 8 s at 48 kHz.
constexpr uint32_t kProgressLogChunks = 1800;
constexpr int kReceiveTimeoutMs = 20;
// Shortest time between two "ring buffer full" logs.
constexpr TickType_t kDropLogTicks = pdMS_TO_TICKS(1000);
constexpr int kMaxOutputSamples = 8192;
constexpr int kMaxCarryBytes = 4;
constexpr int kMaxInputSamples = (kReceiveBytes + kMaxCarryBytes) / 2;

AudioCodec* codec = nullptr;
RingbufHandle_t ring_buffer = nullptr;
RingbufHandle_t hold_buffer = nullptr;
SemaphoreHandle_t playback_mutex = nullptr;
SemaphoreHandle_t output_mutex = nullptr;
TaskHandle_t playback_task = nullptr;
std::atomic<bool> running{false};
std::atomic<bool> prompt_hold{false};
std::atomic<bool> g_call_route_active{false};
std::atomic<bool> flush_requested{false};
std::atomic<bool> switch_pending{false};
std::atomic<int> stream_sample_rate{44100};
std::atomic<int> stream_channels{2};
std::atomic<int> pending_sample_rate{44100};
std::atomic<int> pending_channels{2};
std::atomic<uint32_t> format_generation{0};
// Stream packets discarded on purpose while a prompt plays.
std::atomic<uint32_t> prompt_skipped_packets{0};
// Packets lost to a full buffer since the last log. Used only by the task
// that calls AudioPlaybackPushPcm().
uint32_t dropped_packets = 0;
TickType_t last_drop_log = 0;
bool warned_unsupported = false;
uint32_t convert_chunks = 0;

// Converts stream PCM into the sample rate and channel count expected by
// the bound codec.
class PcmConverter {
 public:
  void Reset() {
    phase_ = 0.0;
    have_last_frame_ = false;
    last_left_ = 0;
    last_right_ = 0;
  }

  // Converts `frames` interleaved input frames into codec PCM.
  // Returns the number of output samples written to `output`.
  int Convert(const int16_t* input, int frames, int input_channels,
              int input_rate, int output_channels, int output_rate,
              int16_t* output, int output_capacity) {
    if (input == nullptr || output == nullptr || frames <= 0 ||
        input_channels <= 0 || output_channels <= 0 || input_rate <= 0 ||
        output_rate <= 0) {
      return 0;
    }

    int produced = 0;
    if (input_rate == output_rate) {
      for (int i = 0; i < frames; ++i) {
        if (produced + output_channels > output_capacity) {
          break;
        }
        WriteFrame(FrameLeft(input, i, input_channels),
                   FrameRight(input, i, input_channels), output_channels,
                   output, &produced);
      }
      Reset();
      return produced;
    }

    const double step =
        static_cast<double>(input_rate) / static_cast<double>(output_rate);
    while (produced + output_channels <= output_capacity) {
      const int index = static_cast<int>(std::floor(phase_));
      if (index + 1 >= frames) {
        break;
      }
      const double frac = phase_ - static_cast<double>(index);
      int16_t left0 = 0;
      int16_t right0 = 0;
      int16_t left1 = 0;
      int16_t right1 = 0;
      SampleAt(input, frames, input_channels, index, &left0, &right0);
      SampleAt(input, frames, input_channels, index + 1, &left1, &right1);
      WriteFrame(Lerp(left0, left1, frac), Lerp(right0, right1, frac),
                 output_channels, output, &produced);
      phase_ += step;
    }

    last_left_ = FrameLeft(input, frames - 1, input_channels);
    last_right_ = FrameRight(input, frames - 1, input_channels);
    have_last_frame_ = true;
    phase_ -= static_cast<double>(frames);
    return produced;
  }

 private:
  static int16_t FrameLeft(const int16_t* input, int frame, int channels) {
    if (channels == 1) {
      return input[frame];
    }
    return input[frame * channels];
  }

  static int16_t FrameRight(const int16_t* input, int frame, int channels) {
    if (channels == 1) {
      return input[frame];
    }
    return input[frame * channels + 1];
  }

  static int16_t Lerp(int16_t start, int16_t end, double frac) {
    const double mixed =
        static_cast<double>(start) +
        (static_cast<double>(end) - static_cast<double>(start)) * frac;
    if (mixed > 32767.0) {
      return 32767;
    }
    if (mixed < -32768.0) {
      return -32768;
    }
    return static_cast<int16_t>(mixed);
  }

  void SampleAt(const int16_t* input, int frames, int channels, int index,
                int16_t* left, int16_t* right) const {
    if (index < 0) {
      *left = have_last_frame_ ? last_left_ : FrameLeft(input, 0, channels);
      *right = have_last_frame_ ? last_right_ : FrameRight(input, 0, channels);
      return;
    }
    if (index >= frames) {
      index = frames - 1;
    }
    *left = FrameLeft(input, index, channels);
    *right = FrameRight(input, index, channels);
  }

  static void WriteFrame(int16_t left, int16_t right, int output_channels,
                         int16_t* output, int* produced) {
    if (output_channels == 1) {
      output[*produced] = static_cast<int16_t>(
          (static_cast<int32_t>(left) + static_cast<int32_t>(right)) / 2);
      *produced += 1;
      return;
    }
    output[*produced] = left;
    output[*produced + 1] = right;
    *produced += 2;
  }

  double phase_ = 0.0;
  bool have_last_frame_ = false;
  int16_t last_left_ = 0;
  int16_t last_right_ = 0;
};

PcmConverter converter;
int16_t output_buffer[kMaxOutputSamples];
int16_t input_buffer[kMaxInputSamples];
uint8_t carry_bytes[kMaxCarryBytes];
int carry_size = 0;
uint32_t seen_format_generation = 0;
uint8_t pending_bytes[kReceiveBytes + kMaxCarryBytes];

void ResetStreamState() {
  converter.Reset();
  carry_size = 0;
  warned_unsupported = false;
  convert_chunks = 0;
}

void DrainRingBuffer(RingbufHandle_t buffer) {
  if (buffer == nullptr) {
    return;
  }
  size_t item_size = 0;
  void* item = nullptr;
  while ((item = xRingbufferReceiveUpTo(buffer, &item_size, 0,
                                        kReceiveBytes)) != nullptr) {
    vRingbufferReturnItem(buffer, item);
  }
}

void* ReceiveHoldItem(size_t* item_size) {
  if (hold_buffer == nullptr || item_size == nullptr) {
    return nullptr;
  }
  return xRingbufferReceiveUpTo(hold_buffer, item_size, 0, kReceiveBytes);
}

void ApplyPendingFormat() {
  stream_sample_rate.store(pending_sample_rate.load());
  stream_channels.store(pending_channels.load());
  format_generation.fetch_add(1);
  ESP_LOGI(kTag, "stream format rate=%d channels=%d", stream_sample_rate.load(),
           stream_channels.load());
}

void LogResampleMode() {
  const int stream_rate = stream_sample_rate.load();
  const int codec_rate = codec != nullptr ? codec->OutputSampleRate() : 0;
  if (stream_rate != codec_rate) {
    ESP_LOGI(kTag, "resample enabled, stream=%d codec=%d", stream_rate,
             codec_rate);
  } else {
    ESP_LOGI(kTag, "resample bypassed, rate=%d", stream_rate);
  }
}

bool CodecCanPlay() {
  return codec != nullptr && codec->OutputChannels() > 0 &&
         codec->OutputSampleRate() > 0;
}

esp_err_t EnsureOutputEnabled() {
  if (codec == nullptr) {
    return ESP_ERR_INVALID_STATE;
  }
  if (codec->OutputEnabled()) {
    return ESP_OK;
  }
  return codec->EnableOutput(true);
}

void WriteConverted(const uint8_t* data, int bytes) {
  if (g_call_route_active.load()) {
    return;
  }
  if (!CodecCanPlay()) {
    if (!warned_unsupported) {
      ESP_LOGW(kTag, "codec does not support playback");
      warned_unsupported = true;
    }
    return;
  }

  const int input_channels = stream_channels.load();
  const int input_rate = stream_sample_rate.load();
  const int frame_bytes = input_channels * static_cast<int>(sizeof(int16_t));
  if (frame_bytes <= 0 || bytes < frame_bytes) {
    return;
  }

  const int frames = bytes / frame_bytes;
  const int output_rate = codec->OutputSampleRate();
  const int output_channels = codec->OutputChannels();
  const int max_frames = kMaxInputSamples / input_channels;
  if (max_frames <= 0) {
    return;
  }

  int frame_offset = 0;
  while (frame_offset < frames) {
    int chunk_frames = frames - frame_offset;
    if (chunk_frames > max_frames) {
      chunk_frames = max_frames;
    }
    const int chunk_bytes = chunk_frames * frame_bytes;
    std::memcpy(input_buffer, data + frame_offset * frame_bytes,
                static_cast<size_t>(chunk_bytes));
    const int produced = converter.Convert(
        input_buffer, chunk_frames, input_channels, input_rate, output_channels,
        output_rate, output_buffer, kMaxOutputSamples);
    if (produced <= 0) {
      if (chunk_frames >= 2 || input_rate == output_rate) {
        ESP_LOGW(kTag, "convert produced no samples, rate=%d frames=%d",
                 input_rate, chunk_frames);
      }
      frame_offset += chunk_frames;
      continue;
    }

    esp_err_t err = EnsureOutputEnabled();
    if (err != ESP_OK) {
      ESP_LOGE(kTag, "enable output failed: %s", esp_err_to_name(err));
      return;
    }
    if (output_mutex != nullptr) {
      xSemaphoreTake(output_mutex, portMAX_DELAY);
    }
    if (prompt_hold.load() || g_call_route_active.load()) {
      if (output_mutex != nullptr) {
        xSemaphoreGive(output_mutex);
      }
      return;
    }
    err = codec->Write(output_buffer, produced);
    if (output_mutex != nullptr) {
      xSemaphoreGive(output_mutex);
    }
    if (err != ESP_OK) {
      ESP_LOGE(kTag, "codec write failed: %s", esp_err_to_name(err));
      return;
    }
    ++convert_chunks;
    if (convert_chunks == 1 || (convert_chunks % kProgressLogChunks) == 0) {
      ESP_LOGI(kTag, "playback %d -> %d size=%d", input_rate, output_rate,
               produced);
    }
    frame_offset += chunk_frames;
  }
}

void ConvertReceived(RingbufHandle_t buffer, void* item, size_t item_size) {
  const uint8_t* received = static_cast<const uint8_t*>(item);
  int pending_size = carry_size;
  if (carry_size > 0) {
    std::memcpy(pending_bytes, carry_bytes, static_cast<size_t>(carry_size));
  }
  std::memcpy(pending_bytes + pending_size, received, item_size);
  pending_size += static_cast<int>(item_size);
  vRingbufferReturnItem(buffer, item);

  const int input_channels = stream_channels.load();
  const int frame_bytes = input_channels * static_cast<int>(sizeof(int16_t));
  if (frame_bytes <= 0) {
    carry_size = 0;
    return;
  }
  const int aligned = pending_size - (pending_size % frame_bytes);
  if (aligned > 0) {
    WriteConverted(pending_bytes, aligned);
  }
  carry_size = pending_size - aligned;
  if (carry_size > 0 && carry_size <= kMaxCarryBytes) {
    std::memcpy(carry_bytes, pending_bytes + aligned,
                static_cast<size_t>(carry_size));
  } else {
    carry_size = 0;
  }
}

void HandlePlaybackBoundary() {
  const bool switching = switch_pending.load();
  const bool flushing = flush_requested.exchange(false);
  if (!switching && !flushing) {
    return;
  }

  DrainRingBuffer(ring_buffer);
  ResetStreamState();
  if (!switching) {
    if (playback_mutex != nullptr) {
      xSemaphoreTake(playback_mutex, portMAX_DELAY);
    }
    DrainRingBuffer(hold_buffer);
    if (playback_mutex != nullptr) {
      xSemaphoreGive(playback_mutex);
    }
    return;
  }

  ApplyPendingFormat();
  ResetStreamState();
  LogResampleMode();
  seen_format_generation = format_generation.load();

  // New-source PCM waits in the hold buffer until old data is gone.
  for (;;) {
    if (playback_mutex != nullptr) {
      xSemaphoreTake(playback_mutex, portMAX_DELAY);
    }
    size_t item_size = 0;
    void* item = ReceiveHoldItem(&item_size);
    if (item == nullptr || item_size == 0) {
      switch_pending.store(false);
      if (playback_mutex != nullptr) {
        xSemaphoreGive(playback_mutex);
      }
      break;
    }
    if (playback_mutex != nullptr) {
      xSemaphoreGive(playback_mutex);
    }
    ConvertReceived(hold_buffer, item, item_size);
  }
}

void PlaybackTask(void* /*arg*/) {
  while (running.load()) {
    if (prompt_hold.load()) {
      vTaskDelay(pdMS_TO_TICKS(kReceiveTimeoutMs));
      continue;
    }
    if (g_call_route_active.load()) {
      // Drain queued music and apply pending source switches while the call
      // owns the output. WriteConverted() drops everything while active.
      HandlePlaybackBoundary();
      vTaskDelay(pdMS_TO_TICKS(kReceiveTimeoutMs));
      continue;
    }
    HandlePlaybackBoundary();
    const uint32_t generation = format_generation.load();
    if (generation != seen_format_generation) {
      seen_format_generation = generation;
      ResetStreamState();
      LogResampleMode();
    }

    size_t item_size = 0;
    void* item =
        xRingbufferReceiveUpTo(ring_buffer, &item_size,
                               pdMS_TO_TICKS(kReceiveTimeoutMs), kReceiveBytes);
    if (item == nullptr || item_size == 0) {
      continue;
    }
    if (prompt_hold.load()) {
      vRingbufferReturnItem(ring_buffer, item);
      continue;
    }
    ConvertReceived(ring_buffer, item, item_size);
  }
  playback_task = nullptr;
  vTaskDelete(nullptr);
}

}  // namespace

esp_err_t AudioPlaybackStart(AudioCodec* playback_codec) {
  if (playback_codec == nullptr) {
    return ESP_ERR_INVALID_ARG;
  }
  if (running.load()) {
    codec = playback_codec;
    return ESP_OK;
  }

  codec = playback_codec;
  ResetStreamState();
  seen_format_generation = format_generation.load();
  ring_buffer = xRingbufferCreate(kRingBufferBytes, RINGBUF_TYPE_BYTEBUF);
  hold_buffer = xRingbufferCreate(kRingBufferBytes, RINGBUF_TYPE_BYTEBUF);
  playback_mutex = xSemaphoreCreateMutex();
  output_mutex = xSemaphoreCreateMutex();
  if (ring_buffer == nullptr || hold_buffer == nullptr ||
      playback_mutex == nullptr || output_mutex == nullptr) {
    ESP_LOGE(kTag, "playback buffer create failed");
    if (ring_buffer != nullptr) {
      vRingbufferDelete(ring_buffer);
      ring_buffer = nullptr;
    }
    if (hold_buffer != nullptr) {
      vRingbufferDelete(hold_buffer);
      hold_buffer = nullptr;
    }
    if (playback_mutex != nullptr) {
      vSemaphoreDelete(playback_mutex);
      playback_mutex = nullptr;
    }
    if (output_mutex != nullptr) {
      vSemaphoreDelete(output_mutex);
      output_mutex = nullptr;
    }
    codec = nullptr;
    return ESP_ERR_NO_MEM;
  }

  switch_pending.store(false);
  g_call_route_active.store(false);
  running.store(true);
  const BaseType_t created =
      xTaskCreate(PlaybackTask, "audio_playback", kTaskStackBytes, nullptr,
                  kTaskPriority, &playback_task);
  if (created != pdPASS) {
    ESP_LOGE(kTag, "playback task create failed");
    running.store(false);
    vRingbufferDelete(ring_buffer);
    ring_buffer = nullptr;
    vRingbufferDelete(hold_buffer);
    hold_buffer = nullptr;
    vSemaphoreDelete(playback_mutex);
    playback_mutex = nullptr;
    vSemaphoreDelete(output_mutex);
    output_mutex = nullptr;
    codec = nullptr;
    return ESP_ERR_NO_MEM;
  }

  ESP_LOGI(kTag, "playback ready, codec_rate=%d codec_channels=%d",
           codec->OutputSampleRate(), codec->OutputChannels());
  return ESP_OK;
}

void AudioPlaybackStop() {
  if (!running.load()) {
    return;
  }
  running.store(false);
  flush_requested.store(true);
  for (int i = 0; i < 50 && playback_task != nullptr; ++i) {
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  if (ring_buffer != nullptr) {
    vRingbufferDelete(ring_buffer);
    ring_buffer = nullptr;
  }
  if (hold_buffer != nullptr) {
    vRingbufferDelete(hold_buffer);
    hold_buffer = nullptr;
  }
  if (playback_mutex != nullptr) {
    vSemaphoreDelete(playback_mutex);
    playback_mutex = nullptr;
  }
  if (output_mutex != nullptr) {
    vSemaphoreDelete(output_mutex);
    output_mutex = nullptr;
  }
  prompt_hold.store(false);
  g_call_route_active.store(false);
  switch_pending.store(false);
  codec = nullptr;
  ResetStreamState();
}

void NormalizeFormat(int* sample_rate, int* channels) {
  if (*sample_rate <= 0) {
    *sample_rate = 44100;
  }
  if (*channels != 1 && *channels != 2) {
    *channels = 2;
  }
}

void AudioPlaybackSetStreamFormat(int sample_rate, int channels) {
  NormalizeFormat(&sample_rate, &channels);
  const int previous_rate = stream_sample_rate.load();
  const int previous_channels = stream_channels.load();
  if (previous_rate == sample_rate && previous_channels == channels &&
      !switch_pending.load()) {
    return;
  }
  AudioPlaybackBeginSourceSwitch(sample_rate, channels);
}

void AudioPlaybackBeginSourceSwitch(int sample_rate, int channels) {
  NormalizeFormat(&sample_rate, &channels);
  if (playback_mutex != nullptr) {
    xSemaphoreTake(playback_mutex, portMAX_DELAY);
  }
  pending_sample_rate.store(sample_rate);
  pending_channels.store(channels);
  switch_pending.store(true);
  flush_requested.store(true);
  if (playback_mutex != nullptr) {
    xSemaphoreGive(playback_mutex);
  }
  ESP_LOGI(kTag, "source switch rate=%d channels=%d", sample_rate, channels);
}

esp_err_t AudioPlaybackPushPcm(const uint8_t* data, uint32_t len) {
  if (!running.load() || ring_buffer == nullptr) {
    return ESP_ERR_INVALID_STATE;
  }
  if (data == nullptr || len == 0) {
    return ESP_ERR_INVALID_ARG;
  }
  // The stream is not played during a prompt or a call. Discard it here
  // instead of letting the buffer fill up and reporting every packet as an
  // overflow.
  if (g_call_route_active.load()) {
    return ESP_OK;
  }
  if (prompt_hold.load()) {
    prompt_skipped_packets.fetch_add(1);
    return ESP_OK;
  }
  if (playback_mutex != nullptr) {
    xSemaphoreTake(playback_mutex, portMAX_DELAY);
  }
  RingbufHandle_t target = switch_pending.load() && hold_buffer != nullptr
                               ? hold_buffer
                               : ring_buffer;
  const BaseType_t sent = xRingbufferSend(target, data, len, 0);
  if (playback_mutex != nullptr) {
    xSemaphoreGive(playback_mutex);
  }
  if (sent != pdTRUE) {
    ++dropped_packets;
    const TickType_t now = xTaskGetTickCount();
    if (now - last_drop_log >= kDropLogTicks) {
      ESP_LOGW(kTag,
               "ring buffer full, dropped %" PRIu32
               " packets since last report",
               dropped_packets);
      dropped_packets = 0;
      last_drop_log = now;
    }
    return ESP_ERR_NO_MEM;
  }
  return ESP_OK;
}

void AudioPlaybackFlush() { flush_requested.store(true); }

void AudioPlaybackBeginPrompt() {
  prompt_hold.store(true);
  if (output_mutex != nullptr) {
    xSemaphoreTake(output_mutex, portMAX_DELAY);
    xSemaphoreGive(output_mutex);
  }
}

void AudioPlaybackEndPrompt() {
  prompt_hold.store(false);
  const uint32_t skipped = prompt_skipped_packets.exchange(0);
  if (skipped > 0) {
    ESP_LOGI(kTag, "prompt done, skipped %" PRIu32 " stream packets", skipped);
  }
}

esp_err_t AudioPlaybackWriteOutput(const int16_t* data, int samples) {
  if (!running.load() || codec == nullptr) {
    return ESP_ERR_INVALID_STATE;
  }
  if (data == nullptr || samples <= 0) {
    return ESP_ERR_INVALID_ARG;
  }
  if (g_call_route_active.load()) {
    return ESP_OK;
  }
  if (output_mutex != nullptr) {
    xSemaphoreTake(output_mutex, portMAX_DELAY);
  }
  if (g_call_route_active.load()) {
    if (output_mutex != nullptr) {
      xSemaphoreGive(output_mutex);
    }
    return ESP_OK;
  }
  esp_err_t err = EnsureOutputEnabled();
  if (err == ESP_OK) {
    err = codec->Write(data, samples);
  }
  if (output_mutex != nullptr) {
    xSemaphoreGive(output_mutex);
  }
  return err;
}

void AudioPlaybackSetCallRouteActive(bool active) {
  const bool previous = g_call_route_active.exchange(active);
  if (previous == active) {
    return;
  }
  flush_requested.store(true);
  ESP_LOGI(kTag, "call route %s, A2DP output %s", active ? "active" : "cleared",
           active ? "muted" : "resumed");
}

bool AudioPlaybackIsCallRouteActive() { return g_call_route_active.load(); }

esp_err_t AudioPlaybackWriteCallOutput(const int16_t* data, int samples) {
  if (!running.load() || codec == nullptr) {
    return ESP_ERR_INVALID_STATE;
  }
  if (data == nullptr || samples <= 0) {
    return ESP_ERR_INVALID_ARG;
  }
  if (!g_call_route_active.load()) {
    return ESP_ERR_INVALID_STATE;
  }
  if (output_mutex != nullptr) {
    xSemaphoreTake(output_mutex, portMAX_DELAY);
  }
  if (!g_call_route_active.load()) {
    if (output_mutex != nullptr) {
      xSemaphoreGive(output_mutex);
    }
    return ESP_ERR_INVALID_STATE;
  }
  esp_err_t err = EnsureOutputEnabled();
  if (err == ESP_OK) {
    err = codec->Write(data, samples);
  }
  if (output_mutex != nullptr) {
    xSemaphoreGive(output_mutex);
  }
  return err;
}

}  // namespace twin_a2dp_sink
