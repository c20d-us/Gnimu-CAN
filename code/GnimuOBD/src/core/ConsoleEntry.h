// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace gnimu {

constexpr size_t decimalDigits(uint32_t v) { return v < 10 ? 1 : 1 + decimalDigits(v / 10); }

enum class EntryKind : uint8_t { None, Command, Count, TooLarge, Unrecognised };

// The console's commands, named once here where the letters are recognised:
// D Report, C Clear, V Version, P Protocol, L ToggleStatus, R Restart, E
// Events, B BondWindow, U ForgetBonds, S BondStatus, and the word PROFILE: alone
// ProfileShow, with a name ProfileSet. Everything downstream switches on
// these, so a new command can't go unrouted without a warning.
enum class CommandKind : uint8_t {
  None,
  Report,
  Clear,
  Version,
  Protocol,
  ToggleStatus,
  Restart,
  Events,
  ProfileShow,
  ProfileSet,
  BondWindow,
  ForgetBonds,
  BondStatus,
};

// Whether a command may come from an unbonded BLE client: only those that
// report, never ones that change the device (Gnimu protocol, Console).
inline bool reportOnly(CommandKind k) {
  switch (k) {
    case CommandKind::Report:
    case CommandKind::Version:
    case CommandKind::Protocol:
    case CommandKind::Events:
    case CommandKind::ProfileShow:
    case CommandKind::BondStatus:
      return true;
    case CommandKind::None:
    case CommandKind::ProfileSet:
    case CommandKind::Clear:
    case CommandKind::ToggleStatus:
    case CommandKind::Restart:
    case CommandKind::BondWindow:
    case CommandKind::ForgetBonds:
      return false;
  }
  return false;
}

// Whether a command is one BLE Control takes from a bonded client: those
// that change the device (Gnimu protocol, Control). L only changes what the
// USB console prints, so it stays there.
inline bool controlCommand(CommandKind k) {
  switch (k) {
    case CommandKind::Clear:
    case CommandKind::Restart:
    case CommandKind::ProfileSet:
    case CommandKind::BondWindow:
    case CommandKind::ForgetBonds:
      return true;
    case CommandKind::None:
    case CommandKind::Report:
    case CommandKind::Version:
    case CommandKind::Protocol:
    case CommandKind::ToggleStatus:
    case CommandKind::Events:
    case CommandKind::ProfileShow:
    case CommandKind::BondStatus:
      return false;
  }
  return false;
}

// Whether a Control command takes two writes (Gnimu protocol, Confirming):
// U erases the bonds, and PROFILE <name> replaces the saved binding and
// restarts the device.
inline bool needsConfirm(CommandKind k) { return k == CommandKind::ForgetBonds || k == CommandKind::ProfileSet; }

struct EntryResult {
  EntryKind kind = EntryKind::None;
  CommandKind cmd = CommandKind::None;  // Command only
  uint32_t count = 0;                   // Count only
  bool hasArg = false;                  // Command only: "E 20"
  uint32_t arg = 0;
  char word[16] = {};                   // ProfileSet only: the profile's name, lower case
};

// Collects console input into entries ended by Enter (CR or LF). An entry is
// one command letter (D, C, V, P, L, R, E, B, U, S), E followed by a space and a
// number 1..MaxCount, a number 0..MaxCount, or PROFILE, alone or with a
// space and a profile name (letters, digits and hyphens, up to 15);
// anything else is rejected whole, so "Love" or "1g6" do nothing. Letters
// may be lower case.
template <uint32_t MaxCount>
class ConsoleEntry {
 public:
  // The longest valid entry: "PROFILE " and a 15-character name, or "E " and
  // MaxCount's digits.
  static constexpr size_t kMaxDigits = decimalDigits(MaxCount);
  static constexpr size_t kCapacity = 2 + kMaxDigits > 23 ? 2 + kMaxDigits : 23;
  static_assert(kMaxDigits <= 9, "a 10-digit count could overflow uint32_t while parsing");

  // One byte in; a non-None result when it ends an entry. An empty entry (the
  // LF of a CR+LF pair) is None.
  EntryResult feed(char c) {
    if (ended_) reset();
    if (c != '\r' && c != '\n') {
      if (c >= 'a' && c <= 'z') c = static_cast<char>(c - 'a' + 'A');
      if (c < '0' || c > '9') allDigits_ = false;
      if (len_ < kCapacity) {
        buf_[len_++] = (c < 0x20 || c > 0x7E) ? '?' : c;
      } else {
        overflow_ = true;
      }
      return {};
    }
    ended_ = true;
    buf_[len_] = '\0';
    return classify();
  }

  // Abandons the entry in progress.
  void reset() {
    len_ = 0;
    overflow_ = false;
    allDigits_ = true;
    ended_ = false;
    buf_[0] = '\0';
  }

  // The entry just ended, as far as it fit, with non-printables as '?'. Valid
  // until the next feed().
  const char* text() const { return buf_; }
  bool truncated() const { return overflow_; }

 private:
  EntryResult classify() const {
    EntryResult r;
    if (len_ == 0) return r;
    if (allDigits_) {
      // Too many digits can only mean too large; otherwise parse and compare.
      uint32_t v = 0;
      for (size_t i = 0; i < len_ && i <= kMaxDigits; i++) v = v * 10 + static_cast<uint32_t>(buf_[i] - '0');
      if (overflow_ || len_ > kMaxDigits || v > MaxCount) {
        r.kind = EntryKind::TooLarge;
      } else {
        r.kind = EntryKind::Count;
        r.count = v;
      }
      return r;
    }
    if (!overflow_ && len_ >= 3 && buf_[0] == 'E' && buf_[1] == ' ') {
      // E with a count: the last n events.
      if (len_ - 2 > kMaxDigits) {
        r.kind = EntryKind::TooLarge;
        return r;
      }
      uint32_t v = 0;
      for (size_t i = 2; i < len_; i++) {
        if (buf_[i] < '0' || buf_[i] > '9') {
          r.kind = EntryKind::Unrecognised;
          return r;
        }
        v = v * 10 + static_cast<uint32_t>(buf_[i] - '0');
      }
      if (v == 0 || v > MaxCount) {
        r.kind = EntryKind::TooLarge;
        return r;
      }
      r.kind = EntryKind::Command;
      r.cmd = CommandKind::Events;
      r.hasArg = true;
      r.arg = v;
      return r;
    }
    if (!overflow_ && len_ >= 7 && memcmp(buf_, "PROFILE", 7) == 0) return profile();
    const CommandKind k = len_ == 1 && !overflow_ ? commandFor(buf_[0]) : CommandKind::None;
    r.kind = k == CommandKind::None ? EntryKind::Unrecognised : EntryKind::Command;
    r.cmd = k;
    return r;
  }

  // PROFILE alone, or with a space and a name, lower-cased back.
  EntryResult profile() const {
    EntryResult r;
    r.kind = EntryKind::Command;
    if (len_ == 7) {
      r.cmd = CommandKind::ProfileShow;
      return r;
    }
    const size_t n = len_ - 8;
    if (buf_[7] != ' ' || n < 1 || n >= sizeof(r.word)) {
      r.kind = EntryKind::Unrecognised;
      return r;
    }
    for (size_t i = 0; i < n; i++) {
      const char c = buf_[8 + i];
      if (!((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '-')) {
        r.kind = EntryKind::Unrecognised;
        return r;
      }
      r.word[i] = c >= 'A' && c <= 'Z' ? static_cast<char>(c - 'A' + 'a') : c;
    }
    r.word[n] = '\0';
    r.cmd = CommandKind::ProfileSet;
    return r;
  }

  static CommandKind commandFor(char c) {
    switch (c) {
      case 'D':
        return CommandKind::Report;
      case 'C':
        return CommandKind::Clear;
      case 'V':
        return CommandKind::Version;
      case 'P':
        return CommandKind::Protocol;
      case 'L':
        return CommandKind::ToggleStatus;
      case 'R':
        return CommandKind::Restart;
      case 'E':
        return CommandKind::Events;
      case 'B':
        return CommandKind::BondWindow;
      case 'U':
        return CommandKind::ForgetBonds;
      case 'S':
        return CommandKind::BondStatus;
      default:
        return CommandKind::None;
    }
  }

  char buf_[kCapacity + 1] = {};
  size_t len_ = 0;
  bool overflow_ = false;
  bool allDigits_ = true;
  bool ended_ = false;
};

}  // namespace gnimu
