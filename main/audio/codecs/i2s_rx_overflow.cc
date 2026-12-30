#include "audio/codecs/i2s_rx_overflow.h"

#include <atomic>
#include <cstdint>

#include <driver/i2s_common.h>
#include <esp_attr.h>
#include <esp_err.h>
#include <esp_log.h>

namespace twin_a2dp_sink {
namespace {

constexpr char kTag[] = "I2sRxOverflow";

// Runs in the I2S ISR.
bool IRAM_ATTR OnRxQueueOverflow(i2s_chan_handle_t /*handle*/,
                                 i2s_event_data_t* /*event*/, void* user_ctx) {
  static_cast<std::atomic<uint32_t>*>(user_ctx)->fetch_add(
      1, std::memory_order_relaxed);
  return false;
}

}  // namespace

void I2sAttachRxOverflowCounter(i2s_chan_handle_t rx_handle,
                                std::atomic<uint32_t>* counter) {
  i2s_event_callbacks_t callbacks = {};
  callbacks.on_recv_q_ovf = OnRxQueueOverflow;
  const esp_err_t err =
      i2s_channel_register_event_callback(rx_handle, &callbacks, counter);
  if (err != ESP_OK) {
    ESP_LOGW(kTag, "RX overflow counter unavailable: %s", esp_err_to_name(err));
  }
}

}  // namespace twin_a2dp_sink
