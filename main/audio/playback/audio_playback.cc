#include "audio/playback/audio_playback.h"

#include <atomic>
#include <cinttypes>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include <esp_err.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/ringbuf.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include "audio/codecs/audio_codec.h"
#include "audio/io/audio_output.h"
#include "audio/io/audio_task_core.h"
#include "audio/processing/audio_resampler.h"

namespace twin_a2dp_sink {
namespace {

constexpr char kTag[] = "AudioPlayback";
constexpr int kRingBufferBytes = 16 * 1024;
constexpr int kReceiveBytes = 1024;
constexpr int kTaskStackBytes = 8192;
constexpr int kTaskPriority = 12;
// Converted chunks between two progress logs, about 8 s at 48 kHz.
constexpr uint32_t kProgressLogChunks = 1800;
constexpr int kReceiveTimeoutMs = 20;
// Shortest time between two "ring buffer full" or underrun logs.
constexpr TickType_t kDropLogTicks = pdMS_TO_TICKS(1000);
constexpr TickType_t kUnderrunLogTicks = pdMS_TO_TICKS(2000);
constexpr int kMaxCarryBytes = 4;
// Input frames converted at once. The output buffer has room for 8 kHz to
// 48 kHz stereo plus a margin for the resampler.
constexpr int kConvertFrames = 256;
constexpr int kMaxChannels = 2;
constexpr int kMaxOutputSamples = 3200;
constexpr int kPromptDrainMs = 200;

AudioCodec* codec = nullptr;
RingbufHandle_t ring_buffer = nullptr;
RingbufHandle_t hold_buffer = nullptr;
SemaphoreHandle_t playback_mutex = nullptr;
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

// The state below is used only by the playback task while it runs.
AudioResampler resampler;
bool warned_convert = false;
uint32_t convert_chunks = 0;
uint32_t reported_underruns = 0;
TickType_t last_underrun_log = 0;
int16_t input_buffer[kConvertFrames * kMaxChannels];
int16_t output_buffer[kMaxOutputSamples];
uint8_t carry_bytes[kMaxCarryBytes];
int carry_size = 0;
uint32_t seen_format_generation = 0;
uint8_t pending_bytes[kReceiveBytes + kMaxCarryBytes];

void ResetStreamState() {
  resampler.Reset();
  carry_size = 0;
  warned_convert = false;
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

void LogUnderruns() {
  const uint32_t underruns = AudioOutputUnderruns();
  if (underruns == reported_underruns) {
    return;
  }
  const TickType_t now = xTaskGetTickCount();
  if (now - last_underrun_log < kUnderrunLogTicks) {
    return;
  }
  ESP_LOGW(kTag, "output underruns +%" PRIu32 " total=%" PRIu32,
           underruns - reported_underruns, underruns);
  reported_underruns = underruns;
  last_underrun_log = now;
}

void WriteConverted(const uint8_t* data, int bytes) {
  if (g_call_route_active.load()) {
    return;
  }
  const int input_channels = stream_channels.load();
  const int input_rate = stream_sample_rate.load();
  const int output_rate = codec->OutputSampleRate();
  const esp_err_t configured = resampler.Configure(
      input_rate, input_channels, output_rate, codec->OutputChannels());
  if (configured != ESP_OK) {
    if (!warned_convert) {
      ESP_LOGE(kTag, "stream format unsupported, rate=%d channels=%d: %s",
               input_rate, input_channels, esp_err_to_name(configured));
      warned_convert = true;
    }
    return;
  }

  const int frame_bytes = input_channels * static_cast<int>(sizeof(int16_t));
  const int frames = bytes / frame_bytes;
  int frame_offset = 0;
  while (frame_offset < frames) {
    int chunk_frames = frames - frame_offset;
    if (chunk_frames > kConvertFrames) {
      chunk_frames = kConvertFrames;
    }
    memcpy(input_buffer, data + frame_offset * frame_bytes,
           static_cast<size_t>(chunk_frames * frame_bytes));
    frame_offset += chunk_frames;

    const int produced = resampler.Process(input_buffer, chunk_frames,
                                           output_buffer, kMaxOutputSamples);
    if (produced < 0) {
      if (!warned_convert) {
        ESP_LOGE(kTag, "convert failed, rate=%d frames=%d", input_rate,
                 chunk_frames);
        warned_convert = true;
      }
      return;
    }
    if (produced == 0) {
      continue;  // The resampler is still filling its history.
    }
    // Fails when a prompt or a call takes over; the stream is then dropped.
    if (AudioOutputSubmit(AudioOutputSource::kMusic, output_buffer, produced) !=
        ESP_OK) {
      return;
    }
    ++convert_chunks;
    if (convert_chunks == 1 || (convert_chunks % kProgressLogChunks) == 0) {
      ESP_LOGI(kTag, "playback %d -> %d size=%d", input_rate, output_rate,
               produced);
    }
  }
}

void ConvertReceived(RingbufHandle_t buffer, void* item, size_t item_size) {
  const uint8_t* received = static_cast<const uint8_t*>(item);
  int pending_size = carry_size;
  if (carry_size > 0) {
    memcpy(pending_bytes, carry_bytes, static_cast<size_t>(carry_size));
  }
  memcpy(pending_bytes + pending_size, received, item_size);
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
    memcpy(carry_bytes, pending_bytes + aligned,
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
  AudioOutputFlush(AudioOutputSource::kMusic);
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
    LogUnderruns();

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

void ReleaseResources() {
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
  resampler.Close();
  codec = nullptr;
}

void NormalizeFormat(int* sample_rate, int* channels) {
  if (*sample_rate <= 0) {
    *sample_rate = 44100;
  }
  if (*channels != 1 && *channels != 2) {
    *channels = 2;
  }
}

}  // namespace

esp_err_t AudioPlaybackStart(AudioCodec* playback_codec) {
  if (playback_codec == nullptr) {
    return ESP_ERR_INVALID_ARG;
  }
  if (running.load()) {
    return ESP_OK;
  }

  const esp_err_t err = AudioOutputStart(playback_codec);
  if (err != ESP_OK) {
    ESP_LOGE(kTag, "audio output start failed: %s", esp_err_to_name(err));
    return err;
  }

  codec = playback_codec;
  ResetStreamState();
  seen_format_generation = format_generation.load();
  ring_buffer = xRingbufferCreate(kRingBufferBytes, RINGBUF_TYPE_BYTEBUF);
  hold_buffer = xRingbufferCreate(kRingBufferBytes, RINGBUF_TYPE_BYTEBUF);
  playback_mutex = xSemaphoreCreateMutex();
  if (ring_buffer == nullptr || hold_buffer == nullptr ||
      playback_mutex == nullptr) {
    ESP_LOGE(kTag, "playback buffer create failed");
    ReleaseResources();
    AudioOutputStop();
    return ESP_ERR_NO_MEM;
  }

  switch_pending.store(false);
  g_call_route_active.store(false);
  running.store(true);
  const BaseType_t created =
      xTaskCreatePinnedToCore(PlaybackTask, "audio_playback", kTaskStackBytes,
                              nullptr, kTaskPriority, &playback_task,
                              kPlaybackTaskCore);
  if (created != pdPASS) {
    ESP_LOGE(kTag, "playback task create failed");
    running.store(false);
    ReleaseResources();
    AudioOutputStop();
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
  AudioOutputStop();
  prompt_hold.store(false);
  g_call_route_active.store(false);
  switch_pending.store(false);
  if (playback_task != nullptr) {
    ESP_LOGW(kTag, "playback task did not stop in time");
    return;
  }
  ReleaseResources();
  ResetStreamState();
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
  AudioOutputSetSourceActive(AudioOutputSource::kPrompt, true);
}

bool AudioPlaybackIsPromptActive() { return prompt_hold.load(); }

void AudioPlaybackEndPrompt() {
  // Let the end of the prompt play before music takes the output back.
  AudioOutputDrain(AudioOutputSource::kPrompt, kPromptDrainMs);
  AudioOutputSetSourceActive(AudioOutputSource::kPrompt, false);
  prompt_hold.store(false);
  const uint32_t skipped = prompt_skipped_packets.exchange(0);
  if (skipped > 0) {
    ESP_LOGI(kTag, "prompt done, skipped %" PRIu32 " stream packets", skipped);
  }
}

esp_err_t AudioPlaybackWriteOutput(const int16_t* data, int samples) {
  const esp_err_t err =
      AudioOutputSubmit(AudioOutputSource::kPrompt, data, samples);
  // A call silently replaces the prompt.
  if (err == ESP_ERR_INVALID_STATE && g_call_route_active.load()) {
    return ESP_OK;
  }
  return err;
}

void AudioPlaybackSetCallRouteActive(bool active) {
  const bool previous = g_call_route_active.exchange(active);
  if (previous == active) {
    return;
  }
  AudioOutputSetSourceActive(AudioOutputSource::kCall, active);
  flush_requested.store(true);
  ESP_LOGI(kTag, "call route %s, A2DP output %s", active ? "active" : "cleared",
           active ? "muted" : "resumed");
}

bool AudioPlaybackIsCallRouteActive() { return g_call_route_active.load(); }

esp_err_t AudioPlaybackWriteCallOutput(const int16_t* data, int samples) {
  return AudioOutputSubmit(AudioOutputSource::kCall, data, samples);
}

}  // namespace twin_a2dp_sink
