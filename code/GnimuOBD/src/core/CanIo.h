// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

// The CAN controller in two halves: listening, which can never put anything
// on the bus, and transmitting, which sends only the frames
// core/ReadRequest.h builds.

#include <stdint.h>

#include "CanFrame.h"
#include "ReadRequest.h"

namespace gnimu {

// How a single-shot frame went, as far as the controller knows yet.
enum class TxOutcome : uint8_t {
  Pending,  // still waiting to go, or no word from the controller yet
  Sent,     // on the bus and acknowledged
  Failed,   // not acknowledged, or the controller couldn't send it
};

// Listening: the transceiver stays silent (CAN_SILENT released, held high by
// the carrier's pull-up) whatever is called here.
class CanRx {
 public:
  // Starts, or restarts, the controller listen-only at `bitrate` (500000 or
  // 250000). False if it wouldn't start.
  virtual bool listen(uint32_t bitrate) = 0;
  // Stops the controller and silences the transceiver.
  virtual void stop() = 0;
  // Takes the next received frame, if any. Never waits.
  virtual bool receive(CanFrame& f) = 0;
  virtual CanStatus status() = 0;

 protected:
  ~CanRx() = default;
};

// Transmitting: normal mode, the transceiver active, and only read-only frames.
class CanTx {
 public:
  // Restarts the controller in normal mode at `bitrate`, the transceiver
  // active. False if it wouldn't start.
  virtual bool goActive(uint32_t bitrate) = 0;
  // Queues one frame, retransmitted until acknowledged. False if it couldn't
  // be queued, or the controller isn't active.
  virtual bool send(const TxFrame& f) = 0;
  // Queues one frame sent once, never retransmitted, so a wrong bit rate puts
  // at most one bad frame on the bus. txOutcome() says how it went.
  virtual bool sendSingleShot(const TxFrame& f) = 0;
  // How the last single-shot frame went. Never waits.
  virtual TxOutcome txOutcome() = 0;

 protected:
  ~CanTx() = default;
};

// A console line, formatted.
class LogPort {
 public:
  virtual void log(const char* line) = 0;

 protected:
  ~LogPort() = default;
};

}  // namespace gnimu
