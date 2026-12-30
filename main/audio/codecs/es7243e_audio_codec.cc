#include "audio/codecs/es7243e_audio_codec.h"

#include <cstdint>
#include <mutex>

#include <driver/i2c_master.h>
#include <driver/i2s_std.h>
#include <es7243e_adc.h>
#include <esp_codec_dev.h>
#include <esp_codec_dev_defaults.h>
#include <esp_err.h>
#include <esp_log.h>

#include "audio/codecs/audio_codec.h"
#include "audio/codecs/audio_i2c_bus.h"
#include "audio/codecs/i2s_rx_overflow.h"

namespace twin_a2dp_sink {

constexpr char kTag[] = "Es7243eAudioCodec";
constexpr int kI2sPort = 1;
constexpr int kBitsPerSample = 16;
// The esp_codec_dev defaults are 8-bit I2C addresses.
constexpr uint8_t kEs7243eAddr7Bit = ES7243E_CODEC_DEFAULT_ADDR >> 1;
constexpr int kI2cProbeTimeoutMs = 50;
// ES7243E is a stereo ADC: the left slot carries the ES8311 DAC AEC reference
// and the right slot carries the on-board microphone.
constexpr uint8_t kMicChannelMask = 0x02;

Es7243eAudioCodec::Es7243eAudioCodec(const AudioCodecConfig& config)
    : AudioCodec(config) {
  output_channels_ = 0;
  input_channels_ = 1;
}

Es7243eAudioCodec::~Es7243eAudioCodec() { Release(); }

esp_err_t Es7243eAudioCodec::Initialize() {
  std::lock_guard<std::mutex> control_lock(control_mutex_);
  std::lock_guard<std::mutex> read_lock(read_mutex_);
  if (initialized_) {
    return ESP_OK;
  }

  // ES7243E register access requires the I2S clock to be running first.
  esp_err_t err = CreateRxChannel();
  if (err != ESP_OK) {
    Release();
    return err;
  }
  err = CreateCodecDevice();
  if (err != ESP_OK) {
    Release();
    return err;
  }

  initialized_ = true;
  ESP_LOGI(kTag, "audio ADC capture ready, rate=%d", config_.input_sample_rate);
  return ESP_OK;
}

esp_err_t Es7243eAudioCodec::SetOutputVolume(int volume) {
  (void)volume;
  return ESP_ERR_NOT_SUPPORTED;
}

esp_err_t Es7243eAudioCodec::SetInputGain(float gain) {
  std::lock_guard<std::mutex> control_lock(control_mutex_);
  input_gain_ = gain;
  if (dev_ != nullptr && device_open_) {
    int ret = esp_codec_dev_set_in_gain(dev_, input_gain_);
    if (ret != ESP_CODEC_DEV_OK) {
      ESP_LOGE(kTag, "set gain failed: %d", ret);
      return ESP_FAIL;
    }
  }
  return ESP_OK;
}

esp_err_t Es7243eAudioCodec::EnableOutput(bool enable) {
  if (enable) {
    ESP_LOGW(kTag, "ES7243E backend does not implement playback");
    return ESP_ERR_NOT_SUPPORTED;
  }
  output_enabled_ = false;
  return ESP_OK;
}

esp_err_t Es7243eAudioCodec::EnableInput(bool enable) {
  std::lock_guard<std::mutex> control_lock(control_mutex_);
  std::lock_guard<std::mutex> read_lock(read_mutex_);
  if (!initialized_) {
    return ESP_ERR_INVALID_STATE;
  }
  if (enable == input_enabled_) {
    return ESP_OK;
  }
  if (enable) {
    esp_err_t err = OpenInput();
    if (err != ESP_OK) {
      return err;
    }
  } else {
    CloseInput();
  }
  input_enabled_ = enable;
  return ESP_OK;
}

esp_err_t Es7243eAudioCodec::Write(const int16_t* data, int samples) {
  (void)data;
  (void)samples;
  return ESP_ERR_NOT_SUPPORTED;
}

esp_err_t Es7243eAudioCodec::Read(int16_t* dest, int samples) {
  std::lock_guard<std::mutex> read_lock(read_mutex_);
  if (dest == nullptr || samples <= 0) {
    return ESP_ERR_INVALID_ARG;
  }
  if (!input_enabled_ || !device_open_ || dev_ == nullptr) {
    return ESP_ERR_INVALID_STATE;
  }
  int bytes = samples * static_cast<int>(sizeof(int16_t));
  int ret = esp_codec_dev_read(dev_, dest, bytes);
  if (ret != ESP_CODEC_DEV_OK) {
    ESP_LOGE(kTag, "read failed: %d", ret);
    return ESP_FAIL;
  }
  return ESP_OK;
}

esp_err_t Es7243eAudioCodec::CreateRxChannel() {
  i2s_chan_config_t chan_cfg =
      I2S_CHANNEL_DEFAULT_CONFIG(kI2sPort, I2S_ROLE_MASTER);
  esp_err_t err = i2s_new_channel(&chan_cfg, nullptr, &rx_handle_);
  if (err != ESP_OK) {
    ESP_LOGE(kTag, "I2S RX channel create failed: %s", esp_err_to_name(err));
    return err;
  }

  i2s_std_config_t std_cfg = {
      .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(
          static_cast<uint32_t>(config_.input_sample_rate)),
      .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT,
                                                      I2S_SLOT_MODE_MONO),
      .gpio_cfg =
          {
              .mclk = config_.adc_i2s_mclk,
              .bclk = config_.adc_i2s_bclk,
              .ws = config_.adc_i2s_ws,
              .dout = I2S_GPIO_UNUSED,
              .din = config_.adc_i2s_din,
              .invert_flags =
                  {
                      .mclk_inv = false,
                      .bclk_inv = false,
                      .ws_inv = false,
                  },
          },
  };
  err = i2s_channel_init_std_mode(rx_handle_, &std_cfg);
  if (err != ESP_OK) {
    ESP_LOGE(kTag, "I2S RX init failed: %s", esp_err_to_name(err));
    return err;
  }
  I2sAttachRxOverflowCounter(rx_handle_, &input_overruns_);
  err = i2s_channel_enable(rx_handle_);
  if (err != ESP_OK) {
    ESP_LOGE(kTag, "I2S RX enable failed: %s", esp_err_to_name(err));
    return err;
  }
  return ESP_OK;
}

esp_err_t Es7243eAudioCodec::CreateCodecDevice() {
  i2c_master_bus_handle_t bus = nullptr;
  esp_err_t err =
      AudioI2cBusGetOrCreate(config_.i2c_sda, config_.i2c_scl, &bus);
  if (err != ESP_OK) {
    return err;
  }

  // Provide ESP-IDF 7-bit I2C addresses.
  const uint8_t configured =
      config_.adc_i2c_addr > 0x7F
          ? static_cast<uint8_t>(config_.adc_i2c_addr >> 1)
          : config_.adc_i2c_addr;
  const uint8_t detected_addr = configured != 0 ? configured : kEs7243eAddr7Bit;
  if (i2c_master_probe(bus, detected_addr, kI2cProbeTimeoutMs) != ESP_OK) {
    ESP_LOGE(kTag, "ES7243E not found at 7-bit I2C address 0x%02x",
             static_cast<unsigned>(detected_addr));
    return ESP_ERR_NOT_FOUND;
  }

  audio_codec_i2c_cfg_t i2c_cfg = {
      .port = static_cast<uint8_t>(kAudioI2cPort),
      .addr = AudioCodecI2cAddr8Bit(detected_addr),
      .bus_handle = bus,
      .clock_speed_hz = kAudioI2cFreqHz,
  };
  ctrl_if_ = audio_codec_new_i2c_ctrl(&i2c_cfg);
  if (ctrl_if_ == nullptr) {
    ESP_LOGE(kTag, "audio ADC control interface create failed");
    return ESP_FAIL;
  }

  es7243e_codec_cfg_t codec_cfg = {
      .ctrl_if = ctrl_if_,
  };
  codec_if_ = es7243e_codec_new(&codec_cfg);
  if (codec_if_ == nullptr) {
    ESP_LOGE(kTag, "ES7243E codec interface create failed");
    return ESP_FAIL;
  }
  ESP_LOGI(kTag, "ES7243E ready at 7-bit I2C address 0x%02x",
           static_cast<unsigned>(detected_addr));

  audio_codec_i2s_cfg_t i2s_cfg = {
      .port = static_cast<uint8_t>(kI2sPort),
      .rx_handle = rx_handle_,
      .tx_handle = nullptr,
      .clk_src = 0,
  };
  data_if_ = audio_codec_new_i2s_data(&i2s_cfg);
  if (data_if_ == nullptr) {
    ESP_LOGE(kTag, "I2S data interface create failed");
    return ESP_FAIL;
  }

  esp_codec_dev_cfg_t dev_cfg = {
      .dev_type = ESP_CODEC_DEV_TYPE_IN,
      .codec_if = codec_if_,
      .data_if = data_if_,
  };
  dev_ = esp_codec_dev_new(&dev_cfg);
  if (dev_ == nullptr) {
    ESP_LOGE(kTag, "esp_codec_dev_new failed");
    return ESP_FAIL;
  }
  return ESP_OK;
}

esp_err_t Es7243eAudioCodec::OpenInput() {
  if (device_open_) {
    return ESP_OK;
  }
  // Keep a stereo frame format and select the right (microphone) slot.
  // esp_codec_dev then captures that single active slot as mono PCM.
  esp_codec_dev_sample_info_t sample_cfg = {
      .bits_per_sample = kBitsPerSample,
      .channel = 2,
      .channel_mask = kMicChannelMask,
      .sample_rate = static_cast<uint32_t>(config_.input_sample_rate),
      .mclk_multiple = 256,
  };
  int ret = esp_codec_dev_open(dev_, &sample_cfg);
  if (ret != ESP_CODEC_DEV_OK) {
    ESP_LOGE(kTag, "esp_codec_dev_open failed: %d", ret);
    return ESP_FAIL;
  }
  ret = esp_codec_dev_set_in_gain(dev_, input_gain_);
  if (ret != ESP_CODEC_DEV_OK) {
    ESP_LOGE(kTag, "esp_codec_dev_set_in_gain failed: %d", ret);
    esp_codec_dev_close(dev_);
    return ESP_FAIL;
  }
  device_open_ = true;
  return ESP_OK;
}

void Es7243eAudioCodec::CloseInput() {
  if (dev_ != nullptr && device_open_) {
    esp_codec_dev_close(dev_);
    device_open_ = false;
  }
}

void Es7243eAudioCodec::Release() {
  CloseInput();
  if (dev_ != nullptr) {
    esp_codec_dev_delete(dev_);
    dev_ = nullptr;
  }
  if (codec_if_ != nullptr) {
    audio_codec_delete_codec_if(codec_if_);
    codec_if_ = nullptr;
  }
  if (ctrl_if_ != nullptr) {
    audio_codec_delete_ctrl_if(ctrl_if_);
    ctrl_if_ = nullptr;
  }
  if (data_if_ != nullptr) {
    audio_codec_delete_data_if(data_if_);
    data_if_ = nullptr;
  }
  if (rx_handle_ != nullptr) {
    i2s_channel_disable(rx_handle_);
    i2s_del_channel(rx_handle_);
    rx_handle_ = nullptr;
  }
  initialized_ = false;
  input_enabled_ = false;
}

}  // namespace twin_a2dp_sink
