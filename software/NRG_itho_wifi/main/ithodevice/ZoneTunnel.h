#pragma once

// HRU 250/300 Duo Zone: requests to the RF bridge behind the display, through the 4F3A tunnel.
//
// The display sends every answer of the bridge to the fan, whoever asked, so the add-on takes it from the I2C sniffer.
// A successful send says nothing: the display drops a frame now and then. Never use i2cSlaveReceive for these frames,
// it pauses the sniffer.
//
// The functions with I2C traffic run from the I2C queue only.

#include "zone_frames.h"

enum class TunnelResult : uint8_t
{
  ok,
  exception, // the bridge refused the request
  noWindow,  // a read of node 2 to 4, and no safe moment for it seen
  sendFailed,
  noAnswer,
  invalid
};

struct TunnelAnswer
{
  uint8_t frame[72];
  size_t len = 0;
  duozone::TunnelFrame parsed() const { return duozone::parseTunnel(frame, len); }
};

const char *tunnelResultText(TunnelResult result);

// Send a Modbus frame (without CRC) to the bridge and wait for the answer. Reads of the nodes that the fan polls wait
// for a safe moment, up to 4 s. afterAnswer: send right after an answer of the bridge to the fan, when the line is
// likely free; otherwise as soon as possible.
TunnelResult tunnelRequest(const uint8_t *modbus, size_t len, bool afterAnswer, TunnelAnswer &answer);

// Send a Modbus frame (without CRC) to the fan, which never answers
bool tunnelSendToFan(const uint8_t *modbus, size_t len);

// Hand every intact frame between fan and bridge to the listener, except the add-on's own. Runs in the sniffer task,
// keep it short. nullptr stops it. While it is set the sniffer runs, also when it is switched off.
using TunnelListener = void (*)(const duozone::TunnelFrame &frame);
void tunnelListen(TunnelListener listener);
