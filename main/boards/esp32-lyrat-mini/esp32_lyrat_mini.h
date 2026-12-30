#ifndef TWIN_A2DP_SINK_MAIN_BOARDS_ESP32_LYRAT_MINI_ESP32_LYRAT_MINI_H_
#define TWIN_A2DP_SINK_MAIN_BOARDS_ESP32_LYRAT_MINI_ESP32_LYRAT_MINI_H_

#include <esp_adc/adc_cali.h>
#include <esp_adc/adc_oneshot.h>
#include <esp_err.h>

#include "audio/codecs/audio_codec.h"
#include "audio/codecs/audio_codec_type.h"
#include "boards/board.h"
#include "boards/board_audio_config.h"

namespace twin_a2dp_sink {

// ESP32-LyraT-Mini V1.2 board. GetAudioCodec constructs the ES8311 backend.
class Esp32LyratMiniBoard : public Board {
 public:
  const char* GetName() const override;
  const char* GetBoardType() const override;
  AudioCodecType GetAudioCodecType() const override;
  const BoardAudioConfig& GetAudioConfig() const override;
  AudioCodec* GetAudioCodec() override;
  void Initialize() override;
  // Starts scanning the six ADC keys. Boot and IO2 are not scanned, because
  // their pins carry I2S MCLK and SD DATA0.
  void StartButtons() override;

 private:
  static void ButtonTask(void* arg);
  // Creates the board codec abstraction if it is not already registered.
  void RegisterCodec();
  // Prepares the ADC channel of the key ladder.
  esp_err_t InitButtonAdc();
  // Polls the key ladder forever and reports presses.
  void ScanButtons();

  AudioCodec* codec_ = nullptr;
  bool buttons_started_ = false;
  adc_oneshot_unit_handle_t button_adc_ = nullptr;
  adc_cali_handle_t button_cali_ = nullptr;
  adc_channel_t button_channel_ = ADC_CHANNEL_0;
};

}  // namespace twin_a2dp_sink

#endif  // TWIN_A2DP_SINK_MAIN_BOARDS_ESP32_LYRAT_MINI_ESP32_LYRAT_MINI_H_
