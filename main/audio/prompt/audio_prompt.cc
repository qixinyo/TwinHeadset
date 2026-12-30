#include "audio/prompt/audio_prompt.h"

#include <cstddef>
#include <cstdint>

#include <esp_audio_dec_default.h>
#include <esp_audio_simple_dec.h>
#include <esp_audio_simple_dec_default.h>
#include <esp_err.h>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

#include "audio/codecs/audio_codec.h"
#include "audio/io/audio_task_core.h"
#include "audio/playback/audio_playback.h"
#include "audio/processing/audio_resampler.h"

namespace twin_a2dp_sink {
namespace {

constexpr char kTag[] = "AudioPrompt";
constexpr int kQueueDepth = 8;
// Opus decode needs about 20 KB of stack.
constexpr int kTaskStackBytes = 32768;
// Below music and call audio. The output queue covers short delays.
constexpr int kTaskPriority = 8;
constexpr int kDecodeOutBytes = 4096;
// Input frames converted at once. The output buffer has room for 8 kHz to
// 48 kHz stereo plus a margin for the resampler.
constexpr int kConvertFrames = 256;
constexpr int kMaxOutputSamples = 3200;
constexpr int kDigitCount = 6;

enum class PromptKind : uint8_t {
  kPasskey = 0,
  kConnected,
  kDisconnected,
};

struct PromptItem {
  PromptKind kind = PromptKind::kConnected;
  uint32_t passkey = 0;
};

struct EmbeddedClip {
  const uint8_t* start = nullptr;
  const uint8_t* end = nullptr;
};

extern const uint8_t pairing_code_prefix_ogg_start[] asm(
    "_binary_pairing_code_prefix_ogg_start");
extern const uint8_t pairing_code_prefix_ogg_end[] asm(
    "_binary_pairing_code_prefix_ogg_end");
extern const uint8_t bt_connected_ogg_start[] asm(
    "_binary_bt_connected_ogg_start");
extern const uint8_t bt_connected_ogg_end[] asm("_binary_bt_connected_ogg_end");
extern const uint8_t bt_disconnected_ogg_start[] asm(
    "_binary_bt_disconnected_ogg_start");
extern const uint8_t bt_disconnected_ogg_end[] asm(
    "_binary_bt_disconnected_ogg_end");
extern const uint8_t digit_0_ogg_start[] asm("_binary_0_ogg_start");
extern const uint8_t digit_0_ogg_end[] asm("_binary_0_ogg_end");
extern const uint8_t digit_1_ogg_start[] asm("_binary_1_ogg_start");
extern const uint8_t digit_1_ogg_end[] asm("_binary_1_ogg_end");
extern const uint8_t digit_2_ogg_start[] asm("_binary_2_ogg_start");
extern const uint8_t digit_2_ogg_end[] asm("_binary_2_ogg_end");
extern const uint8_t digit_3_ogg_start[] asm("_binary_3_ogg_start");
extern const uint8_t digit_3_ogg_end[] asm("_binary_3_ogg_end");
extern const uint8_t digit_4_ogg_start[] asm("_binary_4_ogg_start");
extern const uint8_t digit_4_ogg_end[] asm("_binary_4_ogg_end");
extern const uint8_t digit_5_ogg_start[] asm("_binary_5_ogg_start");
extern const uint8_t digit_5_ogg_end[] asm("_binary_5_ogg_end");
extern const uint8_t digit_6_ogg_start[] asm("_binary_6_ogg_start");
extern const uint8_t digit_6_ogg_end[] asm("_binary_6_ogg_end");
extern const uint8_t digit_7_ogg_start[] asm("_binary_7_ogg_start");
extern const uint8_t digit_7_ogg_end[] asm("_binary_7_ogg_end");
extern const uint8_t digit_8_ogg_start[] asm("_binary_8_ogg_start");
extern const uint8_t digit_8_ogg_end[] asm("_binary_8_ogg_end");
extern const uint8_t digit_9_ogg_start[] asm("_binary_9_ogg_start");
extern const uint8_t digit_9_ogg_end[] asm("_binary_9_ogg_end");

AudioCodec* codec = nullptr;
QueueHandle_t prompt_queue = nullptr;
TaskHandle_t prompt_task = nullptr;
bool running = false;
bool decoder_ready = false;

// Used only by the prompt task.
AudioResampler resampler;
int16_t output_buffer[kMaxOutputSamples];

const EmbeddedClip kDigitClips[10] = {
    {digit_0_ogg_start, digit_0_ogg_end}, {digit_1_ogg_start, digit_1_ogg_end},
    {digit_2_ogg_start, digit_2_ogg_end}, {digit_3_ogg_start, digit_3_ogg_end},
    {digit_4_ogg_start, digit_4_ogg_end}, {digit_5_ogg_start, digit_5_ogg_end},
    {digit_6_ogg_start, digit_6_ogg_end}, {digit_7_ogg_start, digit_7_ogg_end},
    {digit_8_ogg_start, digit_8_ogg_end}, {digit_9_ogg_start, digit_9_ogg_end},
};

EmbeddedClip PrefixClip() {
  return {pairing_code_prefix_ogg_start, pairing_code_prefix_ogg_end};
}

EmbeddedClip ConnectedClip() {
  return {bt_connected_ogg_start, bt_connected_ogg_end};
}

EmbeddedClip DisconnectedClip() {
  return {bt_disconnected_ogg_start, bt_disconnected_ogg_end};
}

bool Enqueue(const PromptItem& item) {
  if (!running || prompt_queue == nullptr) {
    ESP_LOGE(kTag, "prompt player is not running, drop kind=%u passkey=%06u",
             static_cast<unsigned>(item.kind),
             static_cast<unsigned>(item.passkey % 1000000u));
    return false;
  }
  if (xQueueSend(prompt_queue, &item, 0) != pdTRUE) {
    ESP_LOGW(kTag, "prompt queue full, drop kind=%u passkey=%06u",
             static_cast<unsigned>(item.kind),
             static_cast<unsigned>(item.passkey % 1000000u));
    return false;
  }
  return true;
}

bool PlayDecodedPcm(const uint8_t* pcm, int bytes, int sample_rate,
                    int channels) {
  if (pcm == nullptr || bytes <= 0 || codec == nullptr) {
    return false;
  }
  const esp_err_t configured =
      resampler.Configure(sample_rate, channels, codec->OutputSampleRate(),
                          codec->OutputChannels());
  if (configured != ESP_OK) {
    ESP_LOGE(kTag, "prompt format unsupported, rate=%d channels=%d: %s",
             sample_rate, channels, esp_err_to_name(configured));
    return false;
  }
  const int16_t* samples = reinterpret_cast<const int16_t*>(pcm);
  int frames = bytes / (channels * static_cast<int>(sizeof(int16_t)));
  while (frames > 0) {
    if (AudioPlaybackIsCallRouteActive()) {
      return false;
    }
    const int chunk = frames < kConvertFrames ? frames : kConvertFrames;
    const int produced =
        resampler.Process(samples, chunk, output_buffer, kMaxOutputSamples);
    if (produced < 0) {
      ESP_LOGE(kTag, "prompt convert failed, rate=%d", sample_rate);
      return false;
    }
    if (produced > 0) {
      const esp_err_t err = AudioPlaybackWriteOutput(output_buffer, produced);
      if (err != ESP_OK) {
        ESP_LOGE(kTag, "prompt write failed: %s", esp_err_to_name(err));
        return false;
      }
    }
    samples += chunk * channels;
    frames -= chunk;
  }
  return true;
}

bool PlayClip(const EmbeddedClip& clip) {
  if (clip.start == nullptr || clip.end == nullptr || clip.end <= clip.start) {
    ESP_LOGE(kTag, "prompt clip is empty");
    return false;
  }
  esp_audio_simple_dec_cfg_t cfg = {};
  cfg.dec_type = ESP_AUDIO_SIMPLE_DEC_TYPE_OGG;
  cfg.dec_cfg = nullptr;
  cfg.cfg_size = 0;
  cfg.use_frame_dec = false;

  esp_audio_simple_dec_handle_t decoder = nullptr;
  esp_audio_err_t dec_err = esp_audio_simple_dec_open(&cfg, &decoder);
  if (dec_err != ESP_AUDIO_ERR_OK || decoder == nullptr) {
    ESP_LOGE(kTag, "ogg decoder open failed: %d", static_cast<int>(dec_err));
    return false;
  }

  uint8_t* out_buf =
      static_cast<uint8_t*>(heap_caps_malloc(kDecodeOutBytes, MALLOC_CAP_8BIT));
  if (out_buf == nullptr) {
    ESP_LOGE(kTag, "prompt decode buffer alloc failed");
    esp_audio_simple_dec_close(decoder);
    return false;
  }

  const uint8_t* cursor = clip.start;
  uint32_t remain = static_cast<uint32_t>(clip.end - clip.start);
  int out_capacity = kDecodeOutBytes;
  int sample_rate = 0;
  int channels = 0;
  int bits = 0;
  bool ok = true;
  resampler.Reset();

  while (remain > 0 && ok) {
    esp_audio_simple_dec_raw_t raw = {};
    raw.buffer = const_cast<uint8_t*>(cursor);
    raw.len = remain;
    raw.eos = true;
    raw.consumed = 0;

    while (raw.len > 0 && ok) {
      esp_audio_simple_dec_out_t frame = {};
      frame.buffer = out_buf;
      frame.len = static_cast<uint32_t>(out_capacity);
      dec_err = esp_audio_simple_dec_process(decoder, &raw, &frame);
      if (dec_err == ESP_AUDIO_ERR_BUFF_NOT_ENOUGH) {
        const uint32_t needed = frame.needed_size > 0
                                    ? frame.needed_size
                                    : static_cast<uint32_t>(out_capacity * 2);
        uint8_t* grown = static_cast<uint8_t*>(
            heap_caps_realloc(out_buf, needed, MALLOC_CAP_8BIT));
        if (grown == nullptr) {
          ESP_LOGE(kTag, "prompt decode buffer grow failed");
          ok = false;
          break;
        }
        out_buf = grown;
        out_capacity = static_cast<int>(needed);
        continue;
      }
      if (dec_err != ESP_AUDIO_ERR_OK) {
        ESP_LOGE(kTag, "ogg decode failed: %d", static_cast<int>(dec_err));
        ok = false;
        break;
      }
      if (raw.consumed == 0 && frame.decoded_size == 0) {
        break;
      }
      if (raw.consumed > raw.len) {
        ESP_LOGE(kTag, "ogg decoder consumed past input");
        ok = false;
        break;
      }
      raw.buffer += raw.consumed;
      raw.len -= raw.consumed;
      if (frame.decoded_size == 0) {
        continue;
      }
      if (sample_rate == 0) {
        esp_audio_simple_dec_info_t info = {};
        if (esp_audio_simple_dec_get_info(decoder, &info) != ESP_AUDIO_ERR_OK ||
            info.sample_rate == 0 || info.channel == 0 ||
            info.bits_per_sample != 16) {
          ESP_LOGE(kTag, "ogg info unavailable");
          ok = false;
          break;
        }
        sample_rate = static_cast<int>(info.sample_rate);
        channels = static_cast<int>(info.channel);
        bits = static_cast<int>(info.bits_per_sample);
        ESP_LOGI(kTag, "prompt clip rate=%d channels=%d bits=%d", sample_rate,
                 channels, bits);
      }
      if (!PlayDecodedPcm(frame.buffer, static_cast<int>(frame.decoded_size),
                          sample_rate, channels)) {
        ok = false;
        break;
      }
    }

    const uint32_t consumed_total = remain - raw.len;
    if (consumed_total == 0) {
      ESP_LOGW(kTag, "ogg decoder made no progress, remain=%u",
               static_cast<unsigned>(remain));
      ok = false;
      break;
    }
    cursor += consumed_total;
    remain -= consumed_total;
  }

  heap_caps_free(out_buf);
  esp_audio_simple_dec_close(decoder);
  return ok;
}

void PlayPasskey(uint32_t passkey) {
  passkey %= 1000000;
  if (!PlayClip(PrefixClip())) {
    return;
  }
  char digits[kDigitCount + 1] = {0};
  for (int i = kDigitCount - 1; i >= 0; --i) {
    digits[i] = static_cast<char>('0' + (passkey % 10));
    passkey /= 10;
  }
  for (int i = 0; i < kDigitCount; ++i) {
    const int digit = digits[i] - '0';
    if (!PlayClip(kDigitClips[digit])) {
      return;
    }
  }
  ESP_LOGI(kTag, "announce passkey done, stack free=%u",
           static_cast<unsigned>(uxTaskGetStackHighWaterMark(nullptr)));
}

void PromptTask(void* /*arg*/) {
  PromptItem item;
  while (running) {
    if (xQueueReceive(prompt_queue, &item, pdMS_TO_TICKS(50)) != pdTRUE) {
      continue;
    }
    if (AudioPlaybackIsCallRouteActive()) {
      ESP_LOGI(kTag, "prompt skipped, call route active");
      continue;
    }
    AudioPlaybackBeginPrompt();
    switch (item.kind) {
      case PromptKind::kPasskey:
        PlayPasskey(item.passkey);
        break;
      case PromptKind::kConnected:
        ESP_LOGI(kTag, "announce connected");
        PlayClip(ConnectedClip());
        break;
      case PromptKind::kDisconnected:
        ESP_LOGI(kTag, "announce disconnected");
        PlayClip(DisconnectedClip());
        break;
    }
    AudioPlaybackEndPrompt();
    resampler.Close();
  }
  prompt_task = nullptr;
  vTaskDelete(nullptr);
}

}  // namespace

esp_err_t AudioPromptStart(AudioCodec* prompt_codec) {
  if (prompt_codec == nullptr) {
    return ESP_ERR_INVALID_ARG;
  }
  if (running) {
    codec = prompt_codec;
    return ESP_OK;
  }

  if (!decoder_ready) {
    if (esp_audio_dec_register_default() != ESP_AUDIO_ERR_OK ||
        esp_audio_simple_dec_register_default() != ESP_AUDIO_ERR_OK) {
      ESP_LOGE(kTag, "audio decoder register failed");
      return ESP_FAIL;
    }
    decoder_ready = true;
  }

  codec = prompt_codec;
  prompt_queue = xQueueCreate(kQueueDepth, sizeof(PromptItem));
  if (prompt_queue == nullptr) {
    codec = nullptr;
    return ESP_ERR_NO_MEM;
  }

  running = true;
  const BaseType_t created =
      xTaskCreatePinnedToCore(PromptTask, "audio_prompt", kTaskStackBytes,
                              nullptr, kTaskPriority, &prompt_task,
                              kAudioTaskCore);
  if (created != pdPASS) {
    running = false;
    vQueueDelete(prompt_queue);
    prompt_queue = nullptr;
    codec = nullptr;
    return ESP_ERR_NO_MEM;
  }

  ESP_LOGI(kTag, "prompt player ready");
  return ESP_OK;
}

void AudioPromptStop() {
  if (!running) {
    return;
  }
  running = false;
  for (int i = 0; i < 50 && prompt_task != nullptr; ++i) {
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  if (prompt_queue != nullptr) {
    vQueueDelete(prompt_queue);
    prompt_queue = nullptr;
  }
  codec = nullptr;
}

void AudioPromptAnnouncePasskey(uint32_t passkey) {
  PromptItem item;
  item.kind = PromptKind::kPasskey;
  item.passkey = passkey % 1000000u;
  Enqueue(item);
}

void AudioPromptPlayConnected() {
  PromptItem item;
  item.kind = PromptKind::kConnected;
  Enqueue(item);
}

void AudioPromptPlayDisconnected() {
  PromptItem item;
  item.kind = PromptKind::kDisconnected;
  Enqueue(item);
}

}  // namespace twin_a2dp_sink
