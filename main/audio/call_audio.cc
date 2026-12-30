// Call audio path: SCO downlink playback, microphone uplink capture, and the
// local ringtone generator for the single HFP call device.

#include "audio/call_audio.h"

#include <atomic>
#include <cinttypes>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <mutex>

#include <driver/gpio.h>
#include <esp_err.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <encoder/impl/esp_sbc_enc.h>
#include <decoder/impl/esp_sbc_dec.h>

#include "audio/audio_codec.h"
#include "audio/audio_codec_type.h"
#include "audio/audio_playback.h"
#include "boards/board.h"
#include "bt_sink/bt_hf_client.h"

namespace twin_a2dp_sink {
namespace {

constexpr char kTag[] = "CallAudio";
constexpr int kInputRateHz = 8000;
constexpr int kMicReadSamples = 882;            // 20 ms at 44.1 kHz mono
constexpr int kMaxDownlinkChunkSamples = 120;   // 7.5 ms at 16 kHz (mSBC)
constexpr int kDownlinkCapacitySamples = 4096;  // 512 ms at 8 kHz
// The I2S TX DMA queue holds about 33 ms before writes block. Start playback
// with enough extra cushion to cover that burst plus SCO scheduling jitter.
constexpr int kMinJitterSamples = 240;  // 30 ms
constexpr int kMaxJitterSamples = 960;  // 120 ms
constexpr int kJitterFrames = 8;
// Re-enter pre-buffering only after 300 ms without downlink frames, so short
// SCO gaps become silence instead of repeatedly restarting playback.
constexpr int kRebufferAfterEmptyChunks = 40;
constexpr int kMaxOutputSamples = 2048;
constexpr int kMaxUplinkFrameBytes = 240;
constexpr uint16_t kDefaultFrameSize = 120;
constexpr int kDownlinkTaskStackBytes = 6144;
constexpr int kUplinkTaskStackBytes = 6144;
constexpr int kDownlinkTaskPriority = 11;
constexpr int kUplinkTaskPriority = 10;
constexpr int kModePollMs = 20;
// Diagnostic-only switch. Leave false for normal microphone operation. When
// enabled for one test build, the first 500 ms of uplink is replaced by a
// 440-Hz tone so phone-side routing can be distinguished from a dead mic.
constexpr uint32_t kUnderrunLogEvery = 100;
constexpr uint32_t kSendFailureLogEvery = 100;
constexpr TickType_t kDropLogIntervalTicks = pdMS_TO_TICKS(2000);
constexpr int kSineTableSize = 256;
constexpr int kSineIndexShift = 24;
constexpr double kTwoPi = 6.28318530717958647692;
constexpr double kSineAmplitude = 5000.0;
constexpr double kPhaseScale = 4294967296.0;
constexpr double kRingTone1Hz = 440.0;
constexpr double kRingTone2Hz = 480.0;
constexpr int kRingToneCycleMs = 600;
constexpr int kRingToneToneMs = 400;
constexpr int kRingToneChunkMs = 10;

int16_t g_sine_table[kSineTableSize];
std::atomic<bool> g_running{false};
TaskHandle_t g_downlink_task = nullptr;
TaskHandle_t g_uplink_task = nullptr;
int g_output_sample_rate = 44100;
int g_output_channels = 2;

int16_t g_downlink_mono_buffer[kMaxDownlinkChunkSamples];
int16_t g_downlink_out_buffer[kMaxOutputSamples];
int16_t g_uplink_mic_buffer[kMicReadSamples];
uint8_t g_uplink_frame_buffer[kMaxUplinkFrameBytes];
uint8_t g_msbc_output_buffer[64];
void* g_msbc_encoder = nullptr;
void* g_msbc_decoder = nullptr;

bool EnsureMsbcEncoder() {
  if (g_msbc_encoder != nullptr) return true;
  esp_sbc_enc_config_t cfg = ESP_SBC_MSBC_ENC_CONFIG_DEFAULT();
  return esp_sbc_enc_open(&cfg, sizeof(cfg), &g_msbc_encoder) == ESP_AUDIO_ERR_OK;
}

void CloseMsbcEncoder() {
  if (g_msbc_encoder != nullptr) {
    esp_sbc_enc_close(g_msbc_encoder);
    g_msbc_encoder = nullptr;
  }
}

bool EnsureMsbcDecoder() {
  if (g_msbc_decoder != nullptr) return true;
  esp_sbc_dec_cfg_t cfg = ESP_SBC_DEC_CONFIG_DEFAULT();
  cfg.sbc_mode = ESP_SBC_MODE_MSBC;
  cfg.ch_num = 1;
  return esp_sbc_dec_open(&cfg, sizeof(cfg), &g_msbc_decoder) == ESP_AUDIO_ERR_OK;
}

void CloseMsbcDecoder() {
  if (g_msbc_decoder != nullptr) {
    esp_sbc_dec_close(g_msbc_decoder);
    g_msbc_decoder = nullptr;
  }
}

void InitSineTable() {
  for (int i = 0; i < kSineTableSize; ++i) {
    const double radians =
        kTwoPi * static_cast<double>(i) / static_cast<double>(kSineTableSize);
    g_sine_table[i] =
        static_cast<int16_t>(std::lround(std::sin(radians) * kSineAmplitude));
  }
}

// Fixed-capacity downlink buffer fed by the SCO callback and drained by the
// downlink task. When full, the oldest samples are dropped.
class SampleBuffer {
 public:
  void Reset() {
    std::lock_guard<std::mutex> lock(mutex_);
    read_ = 0;
    write_ = 0;
    count_ = 0;
  }

  void Push(const uint8_t* bytes, uint16_t len) {
    if (bytes == nullptr || len < sizeof(int16_t)) {
      return;
    }
    const size_t total = len / sizeof(int16_t);
    std::lock_guard<std::mutex> lock(mutex_);
    size_t skip = 0;
    if (total >= kDownlinkCapacitySamples) {
      skip = total - kDownlinkCapacitySamples;
      read_ = 0;
      write_ = 0;
      count_ = 0;
    } else if (count_ + total > kDownlinkCapacitySamples) {
      const size_t drop = count_ + total - kDownlinkCapacitySamples;
      read_ = static_cast<int>((read_ + drop) % kDownlinkCapacitySamples);
      count_ -= static_cast<int>(drop);
      dropped_ += static_cast<uint32_t>(drop);
    }
    for (size_t i = skip; i < total; ++i) {
      int16_t sample = 0;
      memcpy(&sample, bytes + i * sizeof(int16_t), sizeof(sample));
      data_[write_] = sample;
      write_ = (write_ + 1) % kDownlinkCapacitySamples;
      ++count_;
    }
  }

  int Read(int16_t* out, int max_samples) {
    std::lock_guard<std::mutex> lock(mutex_);
    int count = max_samples < count_ ? max_samples : count_;
    for (int i = 0; i < count; ++i) {
      out[i] = data_[read_];
      read_ = (read_ + 1) % kDownlinkCapacitySamples;
    }
    count_ -= count;
    return count;
  }

  int Available() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return count_;
  }

  uint32_t TakeDropped() {
    std::lock_guard<std::mutex> lock(mutex_);
    const uint32_t dropped = dropped_;
    dropped_ = 0;
    return dropped;
  }

 private:
  mutable std::mutex mutex_;
  int16_t data_[kDownlinkCapacitySamples] = {};
  int read_ = 0;
  int write_ = 0;
  int count_ = 0;
  uint32_t dropped_ = 0;
};

SampleBuffer g_downlink_buffer;

int16_t Lerp(int16_t start, int16_t end, double frac) {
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

class DownlinkResampler {
 public:
  void Configure(int input_rate, int out_rate) {
    step_ = static_cast<double>(input_rate) / static_cast<double>(out_rate);
    Reset();
  }

  void Reset() {
    phase_ = 0.0;
    have_last_ = false;
    last_ = 0;
  }

  int Process(const int16_t* mono, int frames, int16_t* out, int channels,
              int max_samples) {
    int produced = 0;
    while (produced + channels <= max_samples) {
      const int index = static_cast<int>(std::floor(phase_));
      if (index + 1 >= frames) {
        break;
      }
      const double frac = phase_ - static_cast<double>(index);
      const int16_t sample0 =
          index < 0 ? (have_last_ ? last_ : mono[0]) : mono[index];
      const int16_t sample1 = mono[index + 1];
      const int16_t value = Lerp(sample0, sample1, frac);
      for (int ch = 0; ch < channels; ++ch) {
        out[produced + ch] = value;
      }
      produced += channels;
      phase_ += step_;
    }
    last_ = mono[frames - 1];
    have_last_ = true;
    phase_ -= static_cast<double>(frames);
    return produced;
  }

 private:
  double step_ = 1.0;
  double phase_ = 0.0;
  bool have_last_ = false;
  int16_t last_ = 0;
};

class LocalRingtone {
 public:
  void Configure(int out_rate, int channels) {
    channels_ = channels;
    const int cycle = out_rate * kRingToneCycleMs / 1000;
    const int tone = out_rate * kRingToneToneMs / 1000;
    cycle_frames_ = static_cast<uint32_t>(cycle > 0 ? cycle : 1);
    tone_frames_ = static_cast<uint32_t>(tone > 0 ? tone : 1);
    const int chunk = out_rate * kRingToneChunkMs / 1000;
    chunk_frames_ = chunk > 0 ? chunk : 1;
    inc_tone1_ = static_cast<uint32_t>(
        kRingTone1Hz * kPhaseScale / static_cast<double>(out_rate) + 0.5);
    inc_tone2_ = static_cast<uint32_t>(
        kRingTone2Hz * kPhaseScale / static_cast<double>(out_rate) + 0.5);
    Reset();
  }

  void Reset() {
    ring_frame_ = 0;
    phase_tone1_ = 0;
    phase_tone2_ = 0;
  }

  // Fills about 10 ms of 440/480 Hz dual-tone ringtone with silence gaps.
  int Fill(int16_t* out, int max_samples) {
    int produced = 0;
    for (int i = 0; i < chunk_frames_ && produced + channels_ <= max_samples;
         ++i) {
      const bool tone = ring_frame_ < tone_frames_;
      ++ring_frame_;
      if (ring_frame_ >= cycle_frames_) {
        ring_frame_ = 0;
      }
      int16_t value = 0;
      if (tone) {
        phase_tone1_ += inc_tone1_;
        phase_tone2_ += inc_tone2_;
        const int32_t mixed =
            static_cast<int32_t>(
                g_sine_table[phase_tone1_ >> kSineIndexShift]) +
            static_cast<int32_t>(g_sine_table[phase_tone2_ >> kSineIndexShift]);
        if (mixed > 32767) {
          value = 32767;
        } else if (mixed < -32768) {
          value = -32768;
        } else {
          value = static_cast<int16_t>(mixed);
        }
      }
      for (int ch = 0; ch < channels_; ++ch) {
        out[produced++] = value;
      }
    }
    return produced;
  }

 private:
  int channels_ = 2;
  uint32_t cycle_frames_ = 1;
  uint32_t tone_frames_ = 1;
  int chunk_frames_ = 441;
  uint32_t ring_frame_ = 0;
  uint32_t phase_tone1_ = 0;
  uint32_t phase_tone2_ = 0;
  uint32_t inc_tone1_ = 0;
  uint32_t inc_tone2_ = 0;
};

int PreferredFrameSamples() {
  const uint16_t frame_size = BtHfClientGetPreferredFrameSize();
  const int samples = static_cast<int>(frame_size) / 2;
  if (samples <= 0) {
    return static_cast<int>(kDefaultFrameSize) / 2;
  }
  return samples;
}

int JitterTargetSamples() {
  int target = PreferredFrameSamples() * kJitterFrames;
  if (target < kMinJitterSamples) {
    target = kMinJitterSamples;
  }
  if (target > kMaxJitterSamples) {
    target = kMaxJitterSamples;
  }
  return target;
}

// Called from the Bluetooth host task with SCO downlink data. Only copies the
// PCM into the buffer; the buffer frees the Bluedroid audio buffer after this
// returns.
void OnDownlinkAudio(const uint8_t* data, uint16_t len, bool is_bad_frame) {
  if (!g_running.load() || is_bad_frame || data == nullptr || len < 2) {
    return;
  }
  if (!BtHfClientIsCallRouteActive()) {
    return;
  }
  if (BtHfClientGetAudioSampleRate() == 16000) {
    if (!EnsureMsbcDecoder()) return;
    esp_audio_dec_in_raw_t in = {const_cast<uint8_t*>(data), len, 0,
                                 is_bad_frame ? ESP_AUDIO_DEC_RECOVERY_PLC : ESP_AUDIO_DEC_RECOVERY_NONE};
    int16_t pcm[240] = {};
    esp_audio_dec_out_frame_t out = {reinterpret_cast<uint8_t*>(pcm), sizeof(pcm), 0, 0};
    esp_audio_dec_info_t info = {};
    if (esp_sbc_dec_decode(g_msbc_decoder, &in, &out, &info) == ESP_AUDIO_ERR_OK && out.decoded_size > 0) {
      g_downlink_buffer.Push(reinterpret_cast<const uint8_t*>(pcm),
                             static_cast<uint16_t>(out.decoded_size));
    }
    return;
  }
  g_downlink_buffer.Push(data, static_cast<uint16_t>(len & 0xFFFEu));
}

void DownlinkTask(void* /*arg*/) {
  DownlinkResampler resampler;
  int input_rate = kInputRateHz;
  resampler.Configure(input_rate, g_output_sample_rate);
  LocalRingtone ringtone;
  ringtone.Configure(g_output_sample_rate, g_output_channels);

  bool route_active = false;
  bool local_ring = false;
  bool audio_mode = false;
  bool downlink_playing = false;
  int empty_chunks = 0;
  uint32_t underruns = 0;
  TickType_t last_drop_log = 0;

  while (g_running.load()) {
    const BtHfCallState state = BtHfClientGetCallState();
    const bool active = BtHfClientIsCallRouteActive();
    const bool audio = BtHfClientIsAudioConnected();
    const int negotiated_rate = BtHfClientGetAudioSampleRate();
    const int chunk_samples = negotiated_rate == 16000 ? 120 : 60;
    if (negotiated_rate != input_rate && (negotiated_rate == 8000 || negotiated_rate == 16000)) {
      input_rate = negotiated_rate;
      resampler.Configure(input_rate, g_output_sample_rate);
      g_downlink_buffer.Reset();
      ESP_LOGI(kTag, "SCO PCM rate=%d Hz", input_rate);
    }
    const bool in_band = BtHfClientIsInBandRing();
    const bool local_ring_now = BtHfClientIsLocalRingActive();

    if (!active) {
      if (route_active) {
        ESP_LOGI(kTag, "downlink stopped, call route off");
        g_downlink_buffer.Reset();
        resampler.Reset();
        ringtone.Reset();
        downlink_playing = false;
        empty_chunks = 0;
        underruns = 0;
      }
      route_active = false;
      local_ring = false;
      audio_mode = false;
      vTaskDelay(pdMS_TO_TICKS(kModePollMs));
      continue;
    }

    const bool new_local_ring = local_ring_now;
    const bool new_audio_mode =
        audio && !new_local_ring && (state != kHfCallStateRinging || in_band);
    if (!route_active) {
      route_active = true;
      ESP_LOGI(kTag, "downlink start, state=%d audio=%d in_band=%d",
               static_cast<int>(state), audio ? 1 : 0, in_band ? 1 : 0);
    }
    if (new_local_ring != local_ring || new_audio_mode != audio_mode) {
      g_downlink_buffer.Reset();
      resampler.Reset();
      downlink_playing = false;
      empty_chunks = 0;
      underruns = 0;
      ringtone.Reset();
      local_ring = new_local_ring;
      audio_mode = new_audio_mode;
      ESP_LOGI(kTag,
               "downlink mode=%s state=%d audio=%d in_band=%d frame_size=%u",
               local_ring ? "local-ring" : (audio_mode ? "sco" : "waiting"),
               static_cast<int>(state), audio ? 1 : 0, in_band ? 1 : 0,
               static_cast<unsigned>(BtHfClientGetPreferredFrameSize()));
    }

    if (local_ring) {
      const int samples =
          ringtone.Fill(g_downlink_out_buffer, kMaxOutputSamples);
      if (samples > 0) {
        const esp_err_t err =
            AudioPlaybackWriteCallOutput(g_downlink_out_buffer, samples);
        if (err != ESP_OK && g_running.load()) {
          vTaskDelay(pdMS_TO_TICKS(10));
        }
      }
      vTaskDelay(pdMS_TO_TICKS(1));
      continue;
    }

    if (!audio_mode) {
      // Ringing with in-band ringtone but the SCO link is not up yet.
      vTaskDelay(pdMS_TO_TICKS(kModePollMs));
      continue;
    }

    if (!downlink_playing) {
      const int target = JitterTargetSamples();
      const int available = g_downlink_buffer.Available();
      if (available < target) {
        vTaskDelay(pdMS_TO_TICKS(5));
        continue;
      }
      downlink_playing = true;
      empty_chunks = 0;
      ESP_LOGI(kTag, "downlink playback start, buffered=%d samples", available);
    }

    const int got =
        g_downlink_buffer.Read(g_downlink_mono_buffer, chunk_samples);
    if (got < chunk_samples) {
      ++underruns;
      if (got == 0 &&
          (underruns == 1 || (underruns % kUnderrunLogEvery) == 0)) {
        ESP_LOGW(kTag, "downlink underrun count=%" PRIu32, underruns);
      }
      // Conceal short SCO gaps with silence of the same duration. Restarting
      // playback on every empty read would silence most of the call.
      for (int i = got; i < chunk_samples; ++i) {
        g_downlink_mono_buffer[i] = 0;
      }
      if (got == 0) {
        ++empty_chunks;
        if (empty_chunks >= kRebufferAfterEmptyChunks) {
          downlink_playing = false;
          empty_chunks = 0;
          continue;
        }
      } else {
        empty_chunks = 0;
      }
    } else {
      empty_chunks = 0;
    }

    const int produced = resampler.Process(
        g_downlink_mono_buffer, chunk_samples, g_downlink_out_buffer,
        g_output_channels, kMaxOutputSamples);
    if (produced <= 0) {
      vTaskDelay(pdMS_TO_TICKS(5));
      continue;
    }
    const esp_err_t err =
        AudioPlaybackWriteCallOutput(g_downlink_out_buffer, produced);
    if (err != ESP_OK && g_running.load()) {
      vTaskDelay(pdMS_TO_TICKS(10));
    }
    // Keep CPU0's idle task schedulable while draining a continuous SCO stream.
    vTaskDelay(pdMS_TO_TICKS(1));

    const uint32_t dropped = g_downlink_buffer.TakeDropped();
    if (dropped > 0) {
      const TickType_t now = xTaskGetTickCount();
      if (now - last_drop_log >= kDropLogIntervalTicks) {
        ESP_LOGW(kTag, "downlink buffer full, dropped %" PRIu32 " samples",
                 dropped);
        last_drop_log = now;
      }
    }
  }
  g_downlink_task = nullptr;
  vTaskDelete(nullptr);
}

AudioCodec* CreateMicCodec() {
  // This LyraT-Mini has been modified so the ES8311 handles both playback and
  // capture. Reuse the board-owned duplex codec instead of constructing an
  // ES7243E/I2S1 capture device.
  AudioCodec* codec = Board::GetInstance().GetAudioCodec();
  if (codec == nullptr) {
    ESP_LOGE(kTag, "board microphone codec unavailable");
    return nullptr;
  }
  ESP_LOGI(kTag, "microphone codec ready: type=%s input_rate=%d (board codec)",
           AudioCodecTypeName(codec->Type()), codec->InputSampleRate());
  return codec;
}

void UplinkTask(void* /*arg*/) {
  AudioCodec* mic = nullptr;
  bool mic_failed = false;
  bool active = false;
  int64_t accum = 0;
  int accum_count = 0;
  uint32_t phase = 0;
  int frame_len = 0;
  uint16_t current_frame_size = 0;
  uint32_t sent = 0;
  uint32_t send_failures = 0;
  bool logged_read_failure = false;

  while (g_running.load()) {
    const BtHfCallState state = BtHfClientGetCallState();
    const bool route = BtHfClientIsCallRouteActive();
    const bool audio = BtHfClientIsAudioConnected();
    const bool should =
        route && audio &&
        (state == kHfCallStateAnswering || state == kHfCallStateActive);

    if (!should) {
      if (active) {
        if (mic != nullptr) {
          mic->EnableInput(false);
        }
        active = false;
        ESP_LOGI(kTag, "uplink stopped, sent=%" PRIu32 " failures=%" PRIu32,
                 sent, send_failures);
      }
      accum = 0;
      accum_count = 0;
      phase = 0;
      frame_len = 0;
      current_frame_size = 0;
      mic_failed = false;
      vTaskDelay(pdMS_TO_TICKS(kModePollMs));
      continue;
    }

    if (!active) {
      if (mic_failed) {
        vTaskDelay(pdMS_TO_TICKS(100));
        continue;
      }
      if (mic == nullptr) {
        mic = CreateMicCodec();
        if (mic == nullptr) {
          mic_failed = true;
          ESP_LOGE(kTag, "microphone unavailable, uplink disabled");
          vTaskDelay(pdMS_TO_TICKS(100));
          continue;
        }
      }
      const esp_err_t err = mic->EnableInput(true);
      if (err != ESP_OK) {
        ESP_LOGE(kTag, "enable microphone failed: %s", esp_err_to_name(err));
        mic_failed = true;
        vTaskDelay(pdMS_TO_TICKS(100));
        continue;
      }
      // Keep the ADC gain explicit: the codec object may be reused after a
      // previous call and its stored gain must not depend on backend defaults.
      // ES8311 capture was clipping at the previous 30 dB setting. Keep
      // headroom for speech peaks while retaining useful microphone level.
      const esp_err_t gain_err = mic->SetInputGain(20.0f);
      if (gain_err != ESP_OK) {
        ESP_LOGW(kTag, "set microphone gain failed: %s",
                 esp_err_to_name(gain_err));
      }
      active = true;
      accum = 0;
      accum_count = 0;
      phase = 0;
      frame_len = 0;
      current_frame_size = 0;
      sent = 0;
      send_failures = 0;
      logged_read_failure = false;
      ESP_LOGI(kTag, "uplink started, mic_rate=%d", mic->InputSampleRate());
    }

    const esp_err_t read_err = mic->Read(g_uplink_mic_buffer, kMicReadSamples);
    if (read_err != ESP_OK) {
      if (!logged_read_failure) {
        ESP_LOGW(kTag, "microphone read failed: %s", esp_err_to_name(read_err));
        logged_read_failure = true;
      }
      vTaskDelay(pdMS_TO_TICKS(50));
      continue;
    }

    uint16_t frame_size = BtHfClientGetPreferredFrameSize();
    if (frame_size == 0 || (frame_size & 1) != 0 ||
        frame_size > kMaxUplinkFrameBytes) {
      frame_size = kDefaultFrameSize;
    }
    const int target_rate = BtHfClientGetAudioSampleRate() == 16000 ? 16000 : 8000;
    const int target_pcm_bytes = target_rate == 16000 ? 240 : frame_size;
    if (target_pcm_bytes != current_frame_size) {
      current_frame_size = static_cast<uint16_t>(target_pcm_bytes);
      frame_len = 0;
    }

    const int mic_rate =
        mic->InputSampleRate() > 0 ? mic->InputSampleRate() : 44100;
    for (int i = 0; i < kMicReadSamples; ++i) {
      accum += g_uplink_mic_buffer[i];
      ++accum_count;
      phase += static_cast<uint32_t>(target_rate);
      if (phase < static_cast<uint32_t>(mic_rate)) {
        continue;
      }
      phase -= static_cast<uint32_t>(mic_rate);
      int64_t average = accum_count > 0 ? accum / accum_count : 0;
      accum = 0;
      accum_count = 0;
      if (average > 32767) {
        average = 32767;
      } else if (average < -32768) {
        average = -32768;
      }
      const int16_t sample = static_cast<int16_t>(average);
      memcpy(g_uplink_frame_buffer + frame_len, &sample, sizeof(sample));
      frame_len += static_cast<int>(sizeof(sample));
      if (frame_len < static_cast<int>(current_frame_size)) {
        continue;
      }
      const bool msbc = target_rate == 16000;
      const uint8_t* send_data = g_uplink_frame_buffer;
      uint16_t send_len = current_frame_size;
      if (msbc) {
        if (!EnsureMsbcEncoder()) {
          ++send_failures;
          frame_len = 0;
          continue;
        }
        esp_audio_enc_in_frame_t in = {g_uplink_frame_buffer, 240};
        esp_audio_enc_out_frame_t out = {g_msbc_output_buffer, sizeof(g_msbc_output_buffer), 0, 0};
        if (esp_sbc_enc_process(g_msbc_encoder, &in, &out) != ESP_AUDIO_ERR_OK || out.encoded_bytes != 57) {
          ++send_failures;
          frame_len = 0;
          continue;
        }
        send_data = g_msbc_output_buffer;
        send_len = static_cast<uint16_t>(out.encoded_bytes);
      }
      const esp_err_t send_err = BtHfClientSendAudio(send_data, send_len);
      if (send_err == ESP_OK) {
        ++sent;
        if (sent == 1) {
          ESP_LOGI(kTag, "uplink streaming, frame_size=%u",
                   static_cast<unsigned>(current_frame_size));
        }
      } else {
        ++send_failures;
        if (send_failures == 1 || (send_failures % kSendFailureLogEvery) == 0) {
          ESP_LOGW(kTag, "uplink send failed: %s failures=%" PRIu32,
                   esp_err_to_name(send_err), send_failures);
        }
      }
      frame_len = 0;
    }
  }

  if (mic != nullptr) {
    if (active) {
      mic->EnableInput(false);
    }
    mic = nullptr;
  }
  CloseMsbcEncoder();
  CloseMsbcDecoder();
  g_uplink_task = nullptr;
  vTaskDelete(nullptr);
}

}  // namespace

esp_err_t CallAudioInit(void) {
  if (g_running.load()) {
    return ESP_OK;
  }
  AudioCodec* output = Board::GetInstance().GetAudioCodec();
  if (output == nullptr) {
    ESP_LOGE(kTag, "output codec unavailable, call audio disabled");
    return ESP_ERR_INVALID_STATE;
  }
  g_output_sample_rate =
      output->OutputSampleRate() > 0 ? output->OutputSampleRate() : 44100;
  g_output_channels = output->OutputChannels() == 1 ? 1 : 2;
  InitSineTable();
  g_downlink_buffer.Reset();
  BtHfClientSetAudioDataCallback(OnDownlinkAudio);

  g_running.store(true);
  if (xTaskCreate(DownlinkTask, "call_down", kDownlinkTaskStackBytes, nullptr,
                  kDownlinkTaskPriority, &g_downlink_task) != pdPASS) {
    ESP_LOGE(kTag, "downlink task create failed");
    g_running.store(false);
    BtHfClientSetAudioDataCallback(nullptr);
    return ESP_ERR_NO_MEM;
  }
  if (xTaskCreate(UplinkTask, "call_up", kUplinkTaskStackBytes, nullptr,
                  kUplinkTaskPriority, &g_uplink_task) != pdPASS) {
    ESP_LOGE(kTag, "uplink task create failed");
    g_running.store(false);
    BtHfClientSetAudioDataCallback(nullptr);
    for (int i = 0; i < 100 && g_downlink_task != nullptr; ++i) {
      vTaskDelay(pdMS_TO_TICKS(10));
    }
    return ESP_ERR_NO_MEM;
  }
  ESP_LOGI(kTag, "call audio ready, rate=%d channels=%d", g_output_sample_rate,
           g_output_channels);
  return ESP_OK;
}

void CallAudioStop(void) {
  if (!g_running.load()) {
    return;
  }
  g_running.store(false);
  for (int i = 0;
       i < 200 && (g_downlink_task != nullptr || g_uplink_task != nullptr);
       ++i) {
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  if (g_downlink_task != nullptr || g_uplink_task != nullptr) {
    ESP_LOGW(kTag, "call audio task did not stop in time");
  }
  BtHfClientSetAudioDataCallback(nullptr);
  g_downlink_buffer.Reset();
  ESP_LOGI(kTag, "call audio stopped");
}

}  // namespace twin_a2dp_sink
