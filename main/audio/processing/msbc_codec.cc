#include "audio/processing/msbc_codec.h"

#include <cstdint>
#include <cstring>

#include <decoder/impl/esp_sbc_dec.h>
#include <encoder/impl/esp_sbc_enc.h>
#include <esp_err.h>
#include <esp_log.h>

namespace twin_a2dp_sink {
namespace {

constexpr char kTag[] = "MsbcCodec";
constexpr int kMsbcPcmBytes =
    kMsbcFrameSamples * static_cast<int>(sizeof(int16_t));
// Slightly larger than one frame, so the encoder never lacks space.
constexpr int kEncodeBufferBytes = 64;

}  // namespace

esp_err_t MsbcEncoder::Encode(const int16_t* pcm, uint8_t* out) {
  if (pcm == nullptr || out == nullptr) {
    return ESP_ERR_INVALID_ARG;
  }
  if (handle_ == nullptr) {
    esp_sbc_enc_config_t cfg = ESP_SBC_MSBC_ENC_CONFIG_DEFAULT();
    const esp_audio_err_t err = esp_sbc_enc_open(&cfg, sizeof(cfg), &handle_);
    if (err != ESP_AUDIO_ERR_OK) {
      ESP_LOGE(kTag, "encoder open failed: %d", static_cast<int>(err));
      handle_ = nullptr;
      return ESP_ERR_NO_MEM;
    }
  }
  esp_audio_enc_in_frame_t in = {};
  in.buffer = reinterpret_cast<uint8_t*>(const_cast<int16_t*>(pcm));
  in.len = kMsbcPcmBytes;
  uint8_t buffer[kEncodeBufferBytes];
  esp_audio_enc_out_frame_t encoded = {};
  encoded.buffer = buffer;
  encoded.len = sizeof(buffer);
  if (esp_sbc_enc_process(handle_, &in, &encoded) != ESP_AUDIO_ERR_OK ||
      encoded.encoded_bytes != kMsbcFrameBytes) {
    return ESP_FAIL;
  }
  memcpy(out, buffer, kMsbcFrameBytes);
  return ESP_OK;
}

void MsbcEncoder::Close() {
  if (handle_ != nullptr) {
    esp_sbc_enc_close(handle_);
    handle_ = nullptr;
  }
}

bool MsbcDecoder::Open() {
  if (handle_ != nullptr) {
    return true;
  }
  esp_sbc_dec_cfg_t cfg = ESP_SBC_DEC_CONFIG_DEFAULT();
  cfg.sbc_mode = ESP_SBC_MODE_MSBC;
  cfg.ch_num = 1;
  cfg.enable_plc = true;
  const esp_audio_err_t err = esp_sbc_dec_open(&cfg, sizeof(cfg), &handle_);
  if (err != ESP_AUDIO_ERR_OK) {
    ESP_LOGE(kTag, "decoder open failed: %d", static_cast<int>(err));
    handle_ = nullptr;
    return false;
  }
  return true;
}

bool MsbcDecoder::Run(const uint8_t* data, int len, bool lost, int16_t* pcm) {
  esp_audio_dec_in_raw_t in = {};
  in.buffer = const_cast<uint8_t*>(data);
  in.len = static_cast<uint32_t>(len);
  in.frame_recover =
      lost ? ESP_AUDIO_DEC_RECOVERY_PLC : ESP_AUDIO_DEC_RECOVERY_NONE;
  esp_audio_dec_out_frame_t out = {};
  out.buffer = reinterpret_cast<uint8_t*>(pcm);
  out.len = kMsbcDecodeCapacitySamples * sizeof(int16_t);
  esp_audio_dec_info_t info = {};
  return esp_sbc_dec_decode(handle_, &in, &out, &info) == ESP_AUDIO_ERR_OK &&
         out.decoded_size == static_cast<uint32_t>(kMsbcPcmBytes);
}

bool MsbcDecoder::Decode(const uint8_t* data, int len, int16_t* pcm) {
  if (data != nullptr && len > 0 && Open() && Run(data, len, false, pcm)) {
    return true;
  }
  Conceal(pcm);
  return false;
}

void MsbcDecoder::Conceal(int16_t* pcm) {
  // The decoder ignores the input of a lost frame. Pass a valid buffer anyway.
  static const uint8_t kEmptyFrame[kMsbcFrameBytes] = {};
  if (Open() && Run(kEmptyFrame, kMsbcFrameBytes, true, pcm)) {
    return;
  }
  memset(pcm, 0, kMsbcPcmBytes);
}

void MsbcDecoder::Close() {
  if (handle_ != nullptr) {
    esp_sbc_dec_close(handle_);
    handle_ = nullptr;
  }
}

}  // namespace twin_a2dp_sink
