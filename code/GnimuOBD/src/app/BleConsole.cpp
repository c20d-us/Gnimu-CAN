// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#include "BleConsole.h"

#include <string.h>

namespace gnimu {

void BleConsole::update() {
  ble_.update();
  if (!ble_.connected()) {
    // The client left: whatever it asked for goes with it.
    reply_.cancel();
    gate_.cancel();
    diagnostics_.armBleStatus(0);
    return;
  }
  if (reply_.sending()) {
    const char* data = nullptr;
    const size_t n = reply_.chunk(ble_.mtu(), data);
    switch (ble_.sendConsole(data, n)) {
      case ConsoleSend::Sent:
        reply_.sent(n);
        break;
      case ConsoleSend::Busy:
        break;  // the stack is full: the same chunk next run
      case ConsoleSend::NotListening:
        reply_.cancel();
        break;
    }
  } else {
    // The last command refused while that reply went out.
    char echo[kConsoleEchoBytes + 1];
    if (gate_.takeBusy(echo)) reply(echo, "busy");
  }
}

void BleConsole::poll(uint32_t nowMs) {
  char raw[kBleCommandMax + 1];
  if (!ble_.takeCommand(raw)) return;
  // Every reply starts by naming the command it answers.
  char echo[kConsoleEchoBytes + 1];
  switch (gate_.command(raw, nowMs, reply_.sending(), echo)) {
    case ConsoleGate::Action::Ignore:     // only CR or LF
    case ConsoleGate::Action::BusyLater:  // answered when the reply going out has finished
      return;
    case ConsoleGate::Action::BusyNow:
      reply(echo, "busy");
      return;
    case ConsoleGate::Action::Run:
      break;
  }
  entry_.reset();
  EntryResult r;
  for (size_t i = 0; raw[i] != '\0' && r.kind == EntryKind::None; i++) r = entry_.feed(raw[i]);
  if (r.kind == EntryKind::None) r = entry_.feed('\n');  // a write needs no line ending
  switch (r.kind) {
    case EntryKind::None:
      break;
    case EntryKind::Command:
      if (!reportOnly(r.cmd)) {
        reply(echo, "not available over BLE without bonding");
      } else {
        ConsoleCommand cmd;
        cmd.kind = r.cmd;
        cmd.hasArg = r.hasArg;
        cmd.arg = r.arg;
        // Formatted straight into the reply.
        reply_.begin();
        reply_.append(echo, strlen(echo));
        reply_.commit(diagnostics_.formatBleReply(cmd, reply_.space(), reply_.room()));
        reply_.finish();
      }
      break;
    case EntryKind::Count:
      diagnostics_.armBleStatus(r.count);
      reply(echo, r.count ? "status line once a second" : "status line off");
      break;
    case EntryKind::TooLarge:
      reply(echo, "number out of range");
      break;
    case EntryKind::Unrecognised:
      reply(echo, "unrecognised command");
      break;
  }
}

void BleConsole::statusLine(const char* line, size_t n) {
  if (n > 0 && !reply_.sending()) reply(kStatusLineEcho, line, n);
}

void BleConsole::reply(const char* echo, const char* body, size_t n) {
  reply_.begin();
  reply_.append(echo, strlen(echo));
  reply_.append(body, n);
  reply_.append("\n", 1);
  reply_.finish();
}

void BleConsole::reply(const char* echo, const char* text) { reply(echo, text, strlen(text)); }

}  // namespace gnimu
