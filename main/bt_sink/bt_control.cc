#include "bt_sink/bt_control.h"

#include <esp_err.h>
#include <esp_log.h>

#include "boards/board.h"
#include "bt_sink/bt_avrcp.h"

namespace twin_a2dp_sink {

constexpr char kTag[] = "BtControl";
// Volume change per key event, on the codec scale 0..100.
constexpr int kVolumeStep = 5;

void BtControlOnButton(BoardButtonId id) {
  const char* action = nullptr;
  esp_err_t err = ESP_OK;
  switch (id) {
    case BoardButtonId::kMode:
      action = "play/pause";
      err = BtAvrcpTogglePlayPauseActive();
      break;
    case BoardButtonId::kPlay:
      action = "next track";
      err = BtAvrcpNextActive();
      break;
    case BoardButtonId::kSet:
      action = "previous track";
      err = BtAvrcpPrevActive();
      break;
    case BoardButtonId::kVolDown:
      action = "volume down";
      err = BtAvrcpAdjustVolumeActive(-kVolumeStep);
      break;
    case BoardButtonId::kVolUp:
      action = "volume up";
      err = BtAvrcpAdjustVolumeActive(kVolumeStep);
      break;
    case BoardButtonId::kRec:
    case BoardButtonId::kBoot:
    case BoardButtonId::kIo2:
      ESP_LOGI(kTag, "key id=%d has no action", static_cast<int>(id));
      return;
  }
  if (action == nullptr) {
    return;
  }
  if (err == ESP_ERR_NOT_FOUND) {
    ESP_LOGW(kTag, "%s ignored, no controllable device", action);
  } else if (err != ESP_OK) {
    ESP_LOGW(kTag, "%s failed: %s", action, esp_err_to_name(err));
  } else {
    ESP_LOGI(kTag, "%s", action);
  }
}

void BtControlInit(Board& board) {
  board.SetButtonCallback(BtControlOnButton);
  board.StartButtons();
}

}  // namespace twin_a2dp_sink
