#include "audio/call/call_audio.h"

#include <cstdint>

#include <esp_err.h>
#include <esp_heap_caps.h>
#include <esp_log.h>

#include "audio/call/call_downlink.h"
#include "audio/call/call_uplink.h"
#include "audio/codecs/audio_codec.h"
#include "audio/codecs/audio_codec_type.h"
#include "audio/io/audio_input.h"
#include "boards/board.h"

namespace twin_a2dp_sink {
namespace {

constexpr char kTag[] = "CallAudio";

esp_err_t StartMicrophonePath(AudioCodec* codec) {
  esp_err_t err = AudioInputStart(codec);
  if (err != ESP_OK) {
    return err;
  }
  err = CallUplinkStart();
  if (err != ESP_OK) {
    AudioInputStop();
  }
  return err;
}

}  // namespace

esp_err_t CallAudioInit(void) {
  AudioCodec* codec = Board::GetInstance().GetAudioCodec();
  if (codec == nullptr) {
    ESP_LOGE(kTag, "board codec unavailable, call audio disabled");
    return ESP_ERR_INVALID_STATE;
  }
  const int output_rate = codec->OutputSampleRate();
  const int output_channels = codec->OutputChannels();
  esp_err_t err = CallDownlinkStart(output_rate, output_channels);
  if (err != ESP_OK) {
    return err;
  }
  // Without a microphone the phone side of a call can still be heard, and
  // Bluetooth must keep starting, so this is not an error of the module.
  err = StartMicrophonePath(codec);
  if (err != ESP_OK) {
    ESP_LOGE(kTag, "microphone unavailable, uplink disabled: %s",
             esp_err_to_name(err));
  }

  const uint32_t internal_caps = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
  ESP_LOGI(kTag,
           "call audio ready, codec=%s output=%d Hz x%d input=%d Hz, "
           "internal heap free=%u largest=%u",
           AudioCodecTypeName(codec->Type()), output_rate, output_channels,
           codec->InputSampleRate(),
           static_cast<unsigned>(heap_caps_get_free_size(internal_caps)),
           static_cast<unsigned>(heap_caps_get_largest_free_block(
               internal_caps)));
  return ESP_OK;
}

void CallAudioStop(void) {
  // Consumers stop before the input task that feeds them.
  CallDownlinkStop();
  CallUplinkStop();
  AudioInputStop();
  ESP_LOGI(kTag, "call audio stopped");
}

}  // namespace twin_a2dp_sink
