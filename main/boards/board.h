#ifndef TWIN_A2DP_SINK_MAIN_BOARDS_BOARD_H_
#define TWIN_A2DP_SINK_MAIN_BOARDS_BOARD_H_

#include "audio/codecs/audio_codec.h"
#include "audio/codecs/audio_codec_type.h"
#include "boards/board_audio_config.h"
#include "boards/twin_target.h"

namespace twin_a2dp_sink {

static_assert(kTwinTargetSupported, "TwinA2DPSink requires the ESP32 target.");

// Keys a board can report. A board only reports the ones it has. What a key
// does is decided by the application, not by the board.
enum class BoardButtonId {
  kRec,
  kMode,
  kPlay,
  kSet,
  kVolDown,
  kVolUp,
  kBoot,
  kIo2,
};

using BoardButtonCallback = void (*)(BoardButtonId id);

// Abstract board selected at build time. Owns board metadata, codec access and
// button events.
class Board {
 public:
  // Returns the process-wide board instance, creating it on first use.
  static Board& GetInstance();

  Board(const Board&) = delete;
  Board& operator=(const Board&) = delete;

  virtual ~Board() = default;

  virtual const char* GetName() const = 0;
  virtual const char* GetBoardType() const = 0;
  virtual AudioCodecType GetAudioCodecType() const = 0;
  virtual const BoardAudioConfig& GetAudioConfig() const = 0;

  // Returns the board codec, or nullptr when no driver is registered.
  virtual AudioCodec* GetAudioCodec();
  // Records board metadata and leaves codec access to GetAudioCodec.
  virtual void Initialize();

  // Sets the receiver of button events. Call it before StartButtons().
  void SetButtonCallback(BoardButtonCallback callback);
  // Starts button detection. A board with keys overrides this and calls
  // NotifyButton() for each press, from a task and never from an interrupt.
  // The default is a board without keys.
  virtual void StartButtons();

 protected:
  Board() = default;

  // Passes one key press to the callback. Dropped when none is set.
  void NotifyButton(BoardButtonId id);

 private:
  BoardButtonCallback button_callback_ = nullptr;
};

// Creates the board selected at build time. The caller owns the pointer.
void* CreateBoard();

}  // namespace twin_a2dp_sink

#endif  // TWIN_A2DP_SINK_MAIN_BOARDS_BOARD_H_
