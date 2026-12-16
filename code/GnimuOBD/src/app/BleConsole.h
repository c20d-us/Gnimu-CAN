// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

// The BLE Console and Control (Gnimu protocol, docs/frame.md, Console and
// Control). Console: commands a BLE client writes, report-only ones answered
// and anything else refused, and the replies and status lines sent back a
// notification at a time. Control: commands that change the device, from a
// bonded client, handed to App to carry out, and answered ok, confirm, busy
// or error.

#include <stddef.h>
#include <stdint.h>

#include "../core/ConfirmWindow.h"
#include "../core/ConsoleEntry.h"
#include "../core/ConsoleReply.h"
#include "../peripherals/ble/BlePeripheral.h"
#include "Console.h"
#include "Diagnostics.h"
#include "SystemConfig.h"

namespace gnimu {

class BleConsole {
 public:
  BleConsole(BlePeripheral& ble, Diagnostics& diagnostics) : ble_(ble), diagnostics_(diagnostics) {}

  // Every ble job. One notification of a reply per run keeps the frames,
  // notified by the emit job, ahead of it; Control's go first. True, once,
  // when an action App put off (controlResult) is due: its reply has gone
  // out, or the client has left, and kControlActDelayMs have passed.
  bool update(uint32_t nowMs);
  // Every console job. Console commands are answered here; a Control
  // command that has passed every check is returned for App to carry out
  // (kind None for none), and App answers it with controlResult().
  ConsoleCommand poll(uint32_t nowMs);
  // App's result for the Control command poll() returned: `error` nullptr
  // for ok, else the reason. `later`: App acts once the reply is out,
  // when update() says so.
  void controlResult(const char* error, bool later);
  // A status line for the client, unless a reply is still going out.
  void statusLine(const char* line, size_t n);

 private:
  void pollConsole(uint32_t nowMs);
  ConsoleCommand pollControl(uint32_t nowMs);
  // Parses one written command: its result, as the USB console would get it.
  EntryResult parse(const char* raw);

  BlePeripheral& ble_;
  Diagnostics& diagnostics_;
  ConsoleEntry<config::kStatusMaxCount> entry_;
  ConsoleReply<config::kBleReplyBytes> reply_;
  ConsoleGate gate_{config::kBleCommandGapMs};
  ConsoleReply<config::kControlReplyBytes> controlReply_;
  ConsoleGate controlGate_{config::kBleCommandGapMs};
  ConfirmWindow confirm_{config::kConfirmWindowMs};
  char controlEcho_[kConsoleEchoBytes + 1] = {};  // the command poll() returned
  bool actPending_ = false;  // App acts once the reply is out
  bool actTimed_ = false;    // ... at actAtMs_
  uint32_t actAtMs_ = 0;
};

}  // namespace gnimu
