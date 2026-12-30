#include "boards/esp32-lyrat-mini/esp32_lyrat_mini.h"

#include <cstdint>

#include <esp_adc/adc_cali.h>
#include <esp_adc/adc_cali_scheme.h>
#include <esp_adc/adc_oneshot.h>
#include <esp_err.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "audio/codecs/audio_codec.h"
#include "audio/codecs/audio_codec_type.h"
#include "boards/board.h"
#include "boards/board_audio_config.h"
#include "boards/esp32-lyrat-mini/esp32_lyrat_mini_config.h"

namespace twin_a2dp_sink {

constexpr char kTag[] = "LyraTMini";

constexpr int kButtonTaskStackBytes = 4096;
// Below the audio and Bluetooth tasks.
constexpr int kButtonTaskPriority = 4;
constexpr int kButtonScanPeriodMs = 20;
// Equal samples in a row before a level counts, which also skips the levels
// the ladder passes through while a key is going down or up.
constexpr int kButtonDebounceSamples = 3;
// A held volume key repeats after the delay, then once per interval.
constexpr int kButtonRepeatDelayMs = 500;
constexpr int kButtonRepeatIntervalMs = 260;
// Used only by chips without ADC calibration data in eFuse.
constexpr uint32_t kButtonDefaultVrefMv = 1100;

namespace {

struct ButtonLevel {
  int max_mv;
  BoardButtonId id;
  const char* name;
  bool repeats;
};

// Sorted by voltage.
constexpr ButtonLevel kButtonLevels[] = {
    {kButtonVolUpMaxMv, BoardButtonId::kVolUp, "Vol+", true},
    {kButtonVolDownMaxMv, BoardButtonId::kVolDown, "Vol-", true},
    {kButtonSetMaxMv, BoardButtonId::kSet, "Set", false},
    {kButtonPlayMaxMv, BoardButtonId::kPlay, "Play", false},
    {kButtonModeMaxMv, BoardButtonId::kMode, "Mode", false},
    {kButtonRecMaxMv, BoardButtonId::kRec, "Rec", false},
};

// Returns the key pressed at `mv`, or nullptr when no key is pressed.
const ButtonLevel* FindButtonLevel(int mv) {
  for (const ButtonLevel& level : kButtonLevels) {
    if (mv < level.max_mv) {
      return &level;
    }
  }
  return nullptr;
}

}  // namespace

const char* Esp32LyratMiniBoard::GetName() const { return kBoardName; }

const char* Esp32LyratMiniBoard::GetBoardType() const { return kBoardTypeName; }

AudioCodecType Esp32LyratMiniBoard::GetAudioCodecType() const {
  return static_cast<AudioCodecType>(kAudioCodecType);
}

const BoardAudioConfig& Esp32LyratMiniBoard::GetAudioConfig() const {
  static const BoardAudioConfig kConfig = {
      .codec_type = kAudioCodecType,
      .sample_rate = kAudioOutputSampleRate,
      .input_sample_rate = kAudioInputSampleRate,
      .i2c_sda = kAudioCodecI2cSda,
      .i2c_scl = kAudioCodecI2cScl,
      .i2s_mclk = kAudioI2sGpioMclk,
      .i2s_bclk = kAudioI2sGpioBclk,
      .i2s_ws = kAudioI2sGpioWs,
      .i2s_dout = kAudioI2sGpioDout,
      .i2s_din = kAudioI2sGpioDin,
      .pa_pin = kAudioCodecPaPin,
      .i2c_addr = kAudioCodecI2cAddr,
      .adc_i2s_mclk = kAudioAdcI2sGpioMclk,
      .adc_i2s_bclk = kAudioAdcI2sGpioBclk,
      .adc_i2s_ws = kAudioAdcI2sGpioWs,
      .adc_i2s_din = kAudioAdcI2sGpioDin,
      .adc_i2c_addr = kAudioAdcI2cAddr,
  };
  return kConfig;
}

AudioCodec* Esp32LyratMiniBoard::GetAudioCodec() {
  if (codec_ == nullptr) {
    const auto& audio = GetAudioConfig();
    AudioCodecConfig codec_config = {
        .type = kAudioCodecTypeEs8311,
        .sample_rate = audio.sample_rate,
        .input_sample_rate = audio.input_sample_rate,
        .i2c_sda = audio.i2c_sda,
        .i2c_scl = audio.i2c_scl,
        .i2s_mclk = audio.i2s_mclk,
        .i2s_bclk = audio.i2s_bclk,
        .i2s_ws = audio.i2s_ws,
        .i2s_dout = audio.i2s_dout,
        .i2s_din = audio.i2s_din,
        .pa_pin = audio.pa_pin,
        .i2c_addr = audio.i2c_addr,
        .adc_i2s_mclk = audio.adc_i2s_mclk,
        .adc_i2s_bclk = audio.adc_i2s_bclk,
        .adc_i2s_ws = audio.adc_i2s_ws,
        .adc_i2s_din = audio.adc_i2s_din,
        .adc_i2c_addr = audio.adc_i2c_addr,
    };
    codec_ = AudioCodecCreate(codec_config);
    if (codec_ != nullptr) {
      esp_err_t err = codec_->Initialize();
      if (err != ESP_OK) {
        ESP_LOGE(kTag, "ES8311 initialize failed: %s", esp_err_to_name(err));
      }
    }
  }
  return codec_;
}

void Esp32LyratMiniBoard::Initialize() {
  Board::Initialize();
  RegisterCodec();
  ESP_LOGI(kTag,
           "pins: I2C sda=%d scl=%d, I2S mclk=%d bclk=%d ws=%d dout=%d din=%d, "
           "PA=%d, ADC keys=%d, LED blue=%d green=%d",
           kAudioCodecI2cSda, kAudioCodecI2cScl, kAudioI2sGpioMclk,
           kAudioI2sGpioBclk, kAudioI2sGpioWs, kAudioI2sGpioDout,
           kAudioI2sGpioDin, kAudioCodecPaPin, kButtonAdcGpio, kLedBlueGpio,
           kLedGreenGpio);
}

void Esp32LyratMiniBoard::RegisterCodec() {
  AudioCodec* codec = GetAudioCodec();
  if (codec == nullptr) {
    ESP_LOGE(kTag, "codec create failed");
    return;
  }
  esp_err_t err = codec->EnableOutput(true);
  if (err != ESP_OK) {
    ESP_LOGE(kTag, "codec output enable failed: %s", esp_err_to_name(err));
  }
  ESP_LOGI(kTag, "registered codec type=%s", AudioCodecTypeName(codec->Type()));
}

void Esp32LyratMiniBoard::StartButtons() {
  if (buttons_started_) {
    return;
  }
  const esp_err_t err = InitButtonAdc();
  if (err != ESP_OK) {
    ESP_LOGE(kTag, "button ADC init failed: %s", esp_err_to_name(err));
    return;
  }
  if (xTaskCreate(ButtonTask, "buttons", kButtonTaskStackBytes, this,
                  kButtonTaskPriority, nullptr) != pdPASS) {
    ESP_LOGE(kTag, "button task create failed");
    adc_cali_delete_scheme_line_fitting(button_cali_);
    adc_oneshot_del_unit(button_adc_);
    button_cali_ = nullptr;
    button_adc_ = nullptr;
    return;
  }
  buttons_started_ = true;
  ESP_LOGI(kTag, "button scan started on GPIO%d", kButtonAdcGpio);
}

esp_err_t Esp32LyratMiniBoard::InitButtonAdc() {
  adc_unit_t unit = ADC_UNIT_1;
  esp_err_t err =
      adc_oneshot_io_to_channel(kButtonAdcGpio, &unit, &button_channel_);
  if (err != ESP_OK) {
    return err;
  }

  adc_oneshot_unit_init_cfg_t unit_config = {};
  unit_config.unit_id = unit;
  err = adc_oneshot_new_unit(&unit_config, &button_adc_);
  if (err != ESP_OK) {
    return err;
  }

  adc_oneshot_chan_cfg_t channel_config = {};
  channel_config.atten = ADC_ATTEN_DB_12;
  channel_config.bitwidth = ADC_BITWIDTH_DEFAULT;
  err =
      adc_oneshot_config_channel(button_adc_, button_channel_, &channel_config);
  if (err == ESP_OK) {
    adc_cali_line_fitting_config_t cali_config = {};
    cali_config.unit_id = unit;
    cali_config.atten = channel_config.atten;
    cali_config.bitwidth = channel_config.bitwidth;
    cali_config.default_vref = kButtonDefaultVrefMv;
    err = adc_cali_create_scheme_line_fitting(&cali_config, &button_cali_);
  }
  if (err != ESP_OK) {
    adc_oneshot_del_unit(button_adc_);
    button_adc_ = nullptr;
  }
  return err;
}

void Esp32LyratMiniBoard::ButtonTask(void* arg) {
  static_cast<Esp32LyratMiniBoard*>(arg)->ScanButtons();
}

void Esp32LyratMiniBoard::ScanButtons() {
  const ButtonLevel* candidate = nullptr;
  const ButtonLevel* pressed = nullptr;
  int equal_samples = 0;
  int repeat_ms = 0;
  while (true) {
    vTaskDelay(pdMS_TO_TICKS(kButtonScanPeriodMs));
    int mv = 0;
    if (adc_oneshot_get_calibrated_result(button_adc_, button_cali_,
                                          button_channel_, &mv) != ESP_OK) {
      continue;
    }
    const ButtonLevel* level = FindButtonLevel(mv);
    if (level != candidate) {
      candidate = level;
      equal_samples = 0;
    }
    if (equal_samples < kButtonDebounceSamples) {
      ++equal_samples;
    }
    if (equal_samples < kButtonDebounceSamples) {
      continue;
    }

    if (candidate != pressed) {
      pressed = candidate;
      repeat_ms = kButtonRepeatDelayMs;
      if (pressed != nullptr) {
        ESP_LOGI(kTag, "key %s pressed, %d mV", pressed->name, mv);
        NotifyButton(pressed->id);
      }
      continue;
    }
    if (pressed == nullptr || !pressed->repeats) {
      continue;
    }
    repeat_ms -= kButtonScanPeriodMs;
    if (repeat_ms <= 0) {
      repeat_ms = kButtonRepeatIntervalMs;
      NotifyButton(pressed->id);
    }
  }
}

// Creates the LyraT-Mini board. The caller owns the returned pointer.
void* CreateBoard() { return new Esp32LyratMiniBoard(); }

}  // namespace twin_a2dp_sink
