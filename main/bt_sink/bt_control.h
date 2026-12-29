#ifndef TWIN_A2DP_SINK_MAIN_BT_SINK_BT_CONTROL_H_
#define TWIN_A2DP_SINK_MAIN_BT_SINK_BT_CONTROL_H_

#include "boards/board.h"

namespace twin_a2dp_sink {

// Connects the board keys to playback and volume control, then starts the key
// detection of `board`. Works with any board that reports BoardButtonId events.
void BtControlInit(Board& board);

// Runs the action of one key. Must not be called from an interrupt.
void BtControlOnButton(BoardButtonId id);

}  // namespace twin_a2dp_sink

#endif  // TWIN_A2DP_SINK_MAIN_BT_SINK_BT_CONTROL_H_
