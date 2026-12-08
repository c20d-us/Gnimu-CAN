// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

// The BLE Console (Gnimu protocol, docs/frame.md, Console): commands a BLE
// client writes, report-only ones answered and anything else refused, and
// the replies and status lines sent back a notification at a time.

#include <stddef.h>
#include <stdint.h>

#include "../core/ConsoleEntry.h"
#include "../core/ConsoleReply.h"
#include "../peripherals/ble/BlePeripheral.h"
#include "Diagnostics.h"
#include "SystemConfig.h"

namespace gnimu {

class BleConsole {
 public:
  BleConsole(BlePeripheral& ble, Diagnostics& diagnostics) : ble_(ble), diagnostics_(diagnostics) {}

  // Every ble job. One notification of a reply per run keeps the frames,
  // notified by the emit job, ahead of it.
  void update();
  // Every console job.
  void poll(uint32_t nowMs);
  // A status line for the client, unless a reply is still going out.
  void statusLine(const char* line, size_t n);

 private:
  // A reply: the echo line of the command it answers, then `body`.
  void reply(const char* echo, const char* body, size_t n);
  void reply(const char* echo, const char* text);

  BlePeripheral& ble_;
  Diagnostics& diagnostics_;
  ConsoleReply<config::kBleReplyBytes> reply_;
  ConsoleEntry<config::kStatusMaxCount> entry_;
  ConsoleGate gate_{config::kBleCommandGapMs};
};

}  // namespace gnimu
