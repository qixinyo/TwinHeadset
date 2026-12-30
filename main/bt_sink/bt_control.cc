#include "bt_sink/bt_control.h"

#include <cstdint>

#include <esp_err.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

#include "audio/codecs/audio_codec.h"
#include "boards/board.h"
#include "bt_sink/bt_avrcp.h"
#include "bt_sink/bt_hf_client.h"

namespace twin_a2dp_sink {

constexpr char kTag[] = "BtControl";
// Volume change per key event, on the codec scale 0..100.
constexpr int kVolumeStep = 5;
constexpr int kCodecVolumeMax = 100;
// Rec during ringing waits this long for a second click before answering.
constexpr int kRecDoubleClickMs = 350;
constexpr int kCallKeyQueueDepth = 4;
constexpr int kCallKeyTaskStackBytes = 3072;
constexpr int kCallKeyTaskPriority = 5;

namespace {

QueueHandle_t g_call_key_queue = nullptr;
constexpr uint8_t kCallKeyRec = 1;

esp_err_t AdjustLocalVolume(int delta) {
  AudioCodec* codec = Board::GetInstance().GetAudioCodec();
  if (codec == nullptr) {
    return ESP_ERR_INVALID_STATE;
  }
  int volume = codec->OutputVolume() + delta;
  if (volume < 0) {
    volume = 0;
  } else if (volume > kCodecVolumeMax) {
    volume = kCodecVolumeMax;
  }
  const esp_err_t err = codec->SetOutputVolume(volume);
  if (err == ESP_OK) {
    ESP_LOGI(kTag, "call volume=%d (local only)", volume);
  }
  return err;
}

void HandleRecClick() {
  const BtHfCallState state = BtHfClientGetCallState();
  if (state == kHfCallStateAnswering || state == kHfCallStateActive) {
    const esp_err_t err = BtHfClientHangup();
    if (err == ESP_OK) {
      ESP_LOGI(kTag, "Rec: hangup requested");
    } else {
      ESP_LOGW(kTag, "Rec hangup ignored: %s", esp_err_to_name(err));
    }
    return;
  }
  if (state == kHfCallStateRinging) {
    return;
  }
  ESP_LOGI(kTag, "Rec ignored, no call (state=%d)", static_cast<int>(state));
}

// Serializes Rec clicks so the ringing double-click window never races the
// button scan task or the Bluetooth callback task.
void CallKeyTask(void* /*arg*/) {
  uint8_t event = 0;
  bool answer_pending = false;
  TickType_t deadline = 0;
  const TickType_t window = pdMS_TO_TICKS(kRecDoubleClickMs);

  while (true) {
    if (!answer_pending) {
      if (xQueueReceive(g_call_key_queue, &event, portMAX_DELAY) != pdTRUE) {
        continue;
      }
      if (BtHfClientGetCallState() == kHfCallStateRinging) {
        answer_pending = true;
        deadline = xTaskGetTickCount() + window;
        ESP_LOGI(kTag, "Rec: answer pending, click again to reject");
      } else {
        HandleRecClick();
      }
      continue;
    }

    const TickType_t now = xTaskGetTickCount();
    const TickType_t remaining = deadline > now ? deadline - now : 0;
    if (xQueueReceive(g_call_key_queue, &event, remaining) == pdTRUE) {
      answer_pending = false;
      if (BtHfClientGetCallState() == kHfCallStateRinging) {
        const esp_err_t err = BtHfClientReject();
        if (err == ESP_OK) {
          ESP_LOGI(kTag, "Rec double-click: reject requested");
        } else {
          ESP_LOGW(kTag, "Rec reject ignored: %s", esp_err_to_name(err));
        }
      } else {
        ESP_LOGI(kTag, "Rec double-click ignored, call state changed");
      }
      continue;
    }

    answer_pending = false;
    if (BtHfClientGetCallState() == kHfCallStateRinging) {
      const esp_err_t err = BtHfClientAnswer();
      if (err == ESP_OK) {
        ESP_LOGI(kTag, "Rec single-click: answer requested");
      } else {
        ESP_LOGW(kTag, "Rec answer ignored: %s", esp_err_to_name(err));
      }
    } else {
      ESP_LOGI(kTag, "Rec answer skipped, call state changed");
    }
  }
}

}  // namespace

void BtControlOnButton(BoardButtonId id) {
  if (id == BoardButtonId::kRec) {
    if (g_call_key_queue != nullptr) {
      const uint8_t event = kCallKeyRec;
      if (xQueueSend(g_call_key_queue, &event, 0) != pdTRUE) {
        ESP_LOGW(kTag, "Rec event dropped, queue full");
      }
    } else {
      ESP_LOGW(kTag, "Rec ignored, call key task not ready");
    }
    return;
  }

  const bool call_route = BtHfClientIsCallRouteActive();
  const char* action = nullptr;
  esp_err_t err = ESP_OK;
  switch (id) {
    case BoardButtonId::kMode:
      if (call_route) {
        ESP_LOGI(kTag, "play/pause ignored during call");
        return;
      }
      action = "play/pause";
      err = BtAvrcpTogglePlayPauseActive();
      break;
    case BoardButtonId::kPlay:
      if (call_route) {
        ESP_LOGI(kTag, "next track ignored during call");
        return;
      }
      action = "next track";
      err = BtAvrcpNextActive();
      break;
    case BoardButtonId::kSet:
      if (call_route) {
        ESP_LOGI(kTag, "previous track ignored during call");
        return;
      }
      action = "previous track";
      err = BtAvrcpPrevActive();
      break;
    case BoardButtonId::kVolDown:
    case BoardButtonId::kVolUp: {
      const bool down = id == BoardButtonId::kVolDown;
      action = down ? "volume down" : "volume up";
      if (call_route) {
        err = AdjustLocalVolume(down ? -kVolumeStep : kVolumeStep);
      } else {
        err = BtAvrcpAdjustVolumeActive(down ? -kVolumeStep : kVolumeStep);
      }
      break;
    }
    case BoardButtonId::kRec:
      return;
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
  } else if (!call_route) {
    ESP_LOGI(kTag, "%s", action);
  }
}

void BtControlInit(Board& board) {
  if (g_call_key_queue == nullptr) {
    g_call_key_queue = xQueueCreate(kCallKeyQueueDepth, sizeof(uint8_t));
    if (g_call_key_queue == nullptr) {
      ESP_LOGE(kTag, "call key queue create failed");
    } else if (xTaskCreate(CallKeyTask, "call_key", kCallKeyTaskStackBytes,
                           nullptr, kCallKeyTaskPriority, nullptr) != pdPASS) {
      ESP_LOGE(kTag, "call key task create failed");
      vQueueDelete(g_call_key_queue);
      g_call_key_queue = nullptr;
    }
  }
  board.SetButtonCallback(BtControlOnButton);
  board.StartButtons();
}

}  // namespace twin_a2dp_sink
