#ifndef TWIN_A2DP_SINK_MAIN_AUDIO_CODECS_I2S_RX_OVERFLOW_H_
#define TWIN_A2DP_SINK_MAIN_AUDIO_CODECS_I2S_RX_OVERFLOW_H_

#include <atomic>
#include <cstdint>

#include <driver/i2s_common.h>

namespace twin_a2dp_sink {

// Counts RX DMA buffers of `rx_handle` that were overwritten before anyone read
// them. Call before the channel is enabled. `counter` must outlive the channel.
// A failure is only logged, because capture works without the counter.
void I2sAttachRxOverflowCounter(i2s_chan_handle_t rx_handle,
                                std::atomic<uint32_t>* counter);

}  // namespace twin_a2dp_sink

#endif  // TWIN_A2DP_SINK_MAIN_AUDIO_CODECS_I2S_RX_OVERFLOW_H_
