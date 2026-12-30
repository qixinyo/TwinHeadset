#include "boards/board.h"

#include <esp_log.h>

#include "audio/codecs/audio_codec.h"
#include "audio/codecs/audio_codec_type.h"
#include "boards/board_audio_config.h"

namespace twin_a2dp_sink {

constexpr char kTag[] = "Board";

Board& Board::GetInstance() {
  static Board* instance = static_cast<Board*>(CreateBoard());
  return *instance;
}

AudioCodec* Board::GetAudioCodec() { return nullptr; }

void Board::Initialize() {
  const auto& audio = GetAudioConfig();
  ESP_LOGI(kTag, "board=%s type=%s codec=%s sample_rate=%d", GetName(),
           GetBoardType(), AudioCodecTypeName(audio.codec_type),
           audio.sample_rate);
}

void Board::SetButtonCallback(BoardButtonCallback callback) {
  button_callback_ = callback;
}

void Board::StartButtons() {}

void Board::NotifyButton(BoardButtonId id) {
  if (button_callback_ != nullptr) {
    button_callback_(id);
  }
}

}  // namespace twin_a2dp_sink
