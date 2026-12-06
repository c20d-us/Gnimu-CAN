// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

// The vehicle identification number (Mode 0x09 PID 02), and choosing the
// profile a vehicle session runs from the one bound to a VIN
// (docs/polling-proposal.md, Choosing the profile). Pure logic.

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "CanFrame.h"
#include "ReadRequest.h"

namespace gnimu {
namespace vin {

constexpr size_t kLength = 17;
constexpr uint8_t kModeVehicleInfo = 0x09;
constexpr uint8_t kPidVin = 0x02;
// The longest reply: 0x49 0x02, a count byte, the VIN, and room for the
// padding some ECUs put before it.
constexpr size_t kMaxReplyBytes = 24;

inline CanFrame request(uint32_t id) { return readOnlyRequest<kModeVehicleInfo>(id, &kPidVin, 1); }

// The VIN from a reply's payload (0x49 0x02, usually a count byte of 1, then
// 17 characters; some ECUs pad before it with zeros). Checked only loosely:
// 17 printable characters, no spaces, since nothing depends on it beyond the
// maker code and an exact match. False for anything else.
inline bool parse(const uint8_t* payload, size_t len, char (&out)[kLength + 1]) {
  out[0] = '\0';
  if (len < 2 + kLength || len > kMaxReplyBytes || payload[0] != kModeVehicleInfo + 0x40 || payload[1] != kPidVin)
    return false;
  const uint8_t* v = payload + len - kLength;
  for (size_t i = 0; i < kLength; i++)
    if (v[i] <= ' ' || v[i] > '~') return false;
  memcpy(out, v, kLength);
  out[kLength] = '\0';
  return true;
}

// The maker code: VIN positions 1-3.
inline bool makerIs(const char* vin, const char* code) {
  return strlen(vin) == kLength && strlen(code) == 3 && strncmp(vin, code, 3) == 0;
}

}  // namespace vin

// The saved binding: a profile and the VIN it was set for. An empty profile
// is unbound (obd2 everywhere).
struct ProfileBinding {
  char profile[16] = {};
  char vin[vin::kLength + 1] = {};
  bool bound() const { return profile[0] != '\0'; }
};

// Why a vehicle session runs the profile it does.
enum class SessionReason : uint8_t {
  Unbound,  // no binding: obd2
  Match,    // the bound profile: the VIN matches
  NoVin,    // obd2: the car gave no VIN
  OtherVin, // obd2: a different car
};

// The bound profile only on an exact VIN match; obd2 otherwise. `vin` is ""
// when the car gave none.
inline SessionReason chooseSession(const ProfileBinding& b, const char* vin) {
  if (!b.bound()) return SessionReason::Unbound;
  if (vin[0] == '\0') return SessionReason::NoVin;
  return strcmp(vin, b.vin) == 0 ? SessionReason::Match : SessionReason::OtherVin;
}

inline const char* sessionReasonText(SessionReason r) {
  switch (r) {
    case SessionReason::Unbound:
      return "no profile bound";
    case SessionReason::Match:
      return "VIN matches";
    case SessionReason::NoVin:
      return "no VIN from the car";
    case SessionReason::OtherVin:
      return "VIN differs";
  }
  return "";
}

}  // namespace gnimu
