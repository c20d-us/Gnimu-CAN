// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#include "BleConsole.h"

#include <string.h>

namespace gnimu {

namespace {

// A whole reply: the echo line naming the command it answers, `text` (n
// bytes), then `tail` and the line's end.
template <size_t Cap>
void setReply(ConsoleReply<Cap>& r, const char* echo, const char* text, size_t n, const char* tail = "") {
  r.begin();
  r.append(echo, strlen(echo));
  r.append(text, n);
  r.append(tail, strlen(tail));
  r.append("\n", 1);
  r.finish();
}

template <size_t Cap>
void setReply(ConsoleReply<Cap>& r, const char* echo, const char* text, const char* tail = "") {
  setReply(r, echo, text, strlen(text), tail);
}

// Sends the reply's next chunk. `send` notifies it.
template <size_t Cap, typename Send>
void sendChunk(ConsoleReply<Cap>& r, uint16_t mtu, Send send) {
  const char* data = nullptr;
  const size_t n = r.chunk(mtu, data);
  switch (send(data, n)) {
    case ConsoleSend::Sent:
      r.sent(n);
      break;
    case ConsoleSend::Busy:
      break;  // the stack is full: the same chunk next run
    case ConsoleSend::NotListening:
      r.cancel();
      break;
  }
}

}  // namespace

bool BleConsole::update(uint32_t nowMs) {
  ble_.update();
  if (!ble_.connected()) {
    // The client left: whatever it asked for goes with it, except an action
    // already answered ok, which still happens.
    reply_.cancel();
    gate_.cancel();
    controlReply_.cancel();
    controlGate_.cancel();
    confirm_.cancel();
    diagnostics_.armBleStatus(0);
  } else if (controlReply_.sending()) {
    sendChunk(controlReply_, ble_.mtu(), [this](const char* d, size_t n) { return ble_.sendControl(d, n); });
  } else if (reply_.sending()) {
    sendChunk(reply_, ble_.mtu(), [this](const char* d, size_t n) { return ble_.sendConsole(d, n); });
  } else {
    // The last command refused while a reply went out.
    char echo[kConsoleEchoBytes + 1];
    if (controlGate_.takeBusy(echo)) {
      setReply(controlReply_, echo, "busy");
    } else if (gate_.takeBusy(echo)) {
      setReply(reply_, echo, "busy");
    }
  }
  if (actPending_ && !actTimed_ && !controlReply_.sending()) {
    actTimed_ = true;
    actAtMs_ = nowMs + config::kControlActDelayMs;
  }
  if (actTimed_ && static_cast<int32_t>(nowMs - actAtMs_) >= 0) {
    actPending_ = actTimed_ = false;
    return true;
  }
  return false;
}

ConsoleCommand BleConsole::poll(uint32_t nowMs) {
  pollConsole(nowMs);
  return pollControl(nowMs);
}

EntryResult BleConsole::parse(const char* raw) {
  entry_.reset();
  EntryResult r;
  for (size_t i = 0; raw[i] != '\0' && r.kind == EntryKind::None; i++) r = entry_.feed(raw[i]);
  if (r.kind == EntryKind::None) r = entry_.feed('\n');  // a write needs no line ending
  return r;
}

void BleConsole::pollConsole(uint32_t nowMs) {
  char raw[kBleCommandMax + 1];
  if (!ble_.takeCommand(raw)) return;
  // Every reply starts by naming the command it answers.
  char echo[kConsoleEchoBytes + 1];
  switch (gate_.command(raw, nowMs, reply_.sending(), echo)) {
    case ConsoleGate::Action::Ignore:     // only CR or LF
    case ConsoleGate::Action::BusyLater:  // answered when the reply going out has finished
      return;
    case ConsoleGate::Action::BusyNow:
      setReply(reply_, echo, "busy");
      return;
    case ConsoleGate::Action::Run:
      break;
  }
  const EntryResult r = parse(raw);
  switch (r.kind) {
    case EntryKind::None:
      break;
    case EntryKind::Command:
      if (!reportOnly(r.cmd)) {
        setReply(reply_, echo, "not available over BLE without bonding");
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
      setReply(reply_, echo, r.count ? "status line once a second" : "status line off");
      break;
    case EntryKind::TooLarge:
      setReply(reply_, echo, "number out of range");
      break;
    case EntryKind::Unrecognised:
      setReply(reply_, echo, "unrecognised command");
      break;
  }
}

ConsoleCommand BleConsole::pollControl(uint32_t nowMs) {
  ConsoleCommand cmd;
  char raw[kBleCommandMax + 1];
  bool bonded = false;
  if (!ble_.takeControl(raw, bonded)) return cmd;
  char echo[kConsoleEchoBytes + 1];
  switch (controlGate_.command(raw, nowMs, controlReply_.sending() || actPending_, echo)) {
    case ConsoleGate::Action::Ignore:
    case ConsoleGate::Action::BusyLater:
      return cmd;
    case ConsoleGate::Action::BusyNow:
      setReply(controlReply_, echo, "busy");
      return cmd;
    case ConsoleGate::Action::Run:
      break;
  }
  const EntryResult r = parse(raw);
  const char* error = nullptr;
  if (!bonded) {
    error = "not bonded";
  } else if (r.kind == EntryKind::Command && controlCommand(r.cmd)) {
    cmd.kind = r.cmd;
    memcpy(cmd.word, r.word, sizeof(cmd.word));
  } else if (r.kind == EntryKind::Command || r.kind == EntryKind::Count) {
    error = "not available";
  } else {
    error = "unrecognised command";
  }
  // Every command that runs goes through the confirm check: one that
  // doesn't need confirming cancels one waiting for its second write.
  const bool go = confirm_.check(echo, cmd.kind != CommandKind::None && needsConfirm(cmd.kind), nowMs);
  if (error) {
    setReply(controlReply_, echo, "error ", error);
    return ConsoleCommand();
  }
  if (!go) {
    setReply(controlReply_, echo, "confirm");
    return ConsoleCommand();
  }
  memcpy(controlEcho_, echo, sizeof(controlEcho_));
  return cmd;
}

void BleConsole::controlResult(const char* error, bool later) {
  if (error) {
    setReply(controlReply_, controlEcho_, "error ", error);
  } else {
    setReply(controlReply_, controlEcho_, "ok");
  }
  actPending_ = later && !error;
}

void BleConsole::statusLine(const char* line, size_t n) {
  if (n > 0 && !reply_.sending()) setReply(reply_, kStatusLineEcho, line, n);
}

}  // namespace gnimu
