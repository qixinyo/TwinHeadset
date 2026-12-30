#include "bt_sink.h"

#include <atomic>

#include <esp_err.h>
#include <esp_log.h>

#include "audio/call/call_audio.h"
#include "bt_a2dp_sink.h"
#include "bt_avrcp.h"
#include "bt_gap.h"
#include "bt_hf_client.h"

namespace twin_a2dp_sink {

constexpr char kTag[] = "BtSink";

namespace {

std::atomic<bool> g_hfp_ready{false};
std::atomic<bool> g_a2dp_ready{false};
std::atomic<bool> g_headset_class_applied{false};

void TryApplyHeadsetClass() {
  if (!g_hfp_ready.load() || !g_a2dp_ready.load()) {
    return;
  }
  if (g_headset_class_applied.exchange(true)) {
    return;
  }
  // HFP registers HandsFree and A2DP registers Loudspeaker, both
  // asynchronously. Apply the headset class once both have finished.
  const esp_err_t err = BtGapSetHeadsetClass();
  if (err != ESP_OK) {
    ESP_LOGW(kTag, "set headset class failed: %s", esp_err_to_name(err));
    g_headset_class_applied.store(false);
  }
}

}  // namespace

esp_err_t BtSinkInit(void) {
  ESP_LOGI(kTag, "Bluetooth Sink init");
  g_hfp_ready.store(false);
  g_a2dp_ready.store(false);
  g_headset_class_applied.store(false);

  esp_err_t err = BtGapInit();
  if (err != ESP_OK) {
    return err;
  }

  err = BtHfClientInit();
  if (err != ESP_OK) {
    return err;
  }

  // AVRCP must be initialized before A2DP.
  err = BtAvrcpInit();
  if (err != ESP_OK) {
    return err;
  }

  err = BtA2dpSinkInit();
  if (err != ESP_OK) {
    return err;
  }

  err = CallAudioInit();
  if (err != ESP_OK) {
    ESP_LOGE(kTag, "CallAudioInit failed: %s", esp_err_to_name(err));
    return err;
  }

  // Discoverable only when no ACL link is up. The radio stays connectable.
  BtGapRefreshScanMode();
  return ESP_OK;
}

esp_err_t BtSinkDeinit(void) {
  CallAudioStop();
  BtHfClientDeinit();
  BtA2dpSinkDeinit();
  BtAvrcpDeinit();
  BtGapDeinit();
  return ESP_OK;
}

void BtSinkNotifyHfpReady(void) {
  g_hfp_ready.store(true);
  TryApplyHeadsetClass();
}

void BtSinkNotifyA2dpReady(void) {
  g_a2dp_ready.store(true);
  TryApplyHeadsetClass();
}

}  // namespace twin_a2dp_sink
