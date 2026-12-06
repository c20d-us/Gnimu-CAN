// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

// Every request the firmware sends is built here, and only for services that
// read (docs/polling-proposal.md, Reads only): Mode 0x01 current data, Mode
// 0x09 vehicle information, Mode 0x21 (manufacturer data, should a car need
// it) and UDS 0x22 ReadDataByIdentifier. Anything else fails to compile, so
// no profile, on any car, can write data (0x2E), control outputs (0x2F), run
// routines (0x31), reset an ECU (0x11), turn off communication (0x28) or
// change the diagnostic session (0x10). The worst a wrong profile can do is
// read the wrong thing.

#include <stddef.h>
#include <stdint.h>

#include "CanFrame.h"

namespace gnimu {

constexpr uint8_t kRequestPadByte = 0x55;  // ISO 15765-4's recommended padding

constexpr bool isReadService(uint8_t service) {
  return service == 0x01 || service == 0x09 || service == 0x21 || service == 0x22;
}

// A request for `Service` to `id`: an ISO-TP single frame, the service then
// `n` parameter bytes (at most 6), padded to 8 bytes.
template <uint8_t Service>
inline CanFrame readOnlyRequest(uint32_t id, const uint8_t* params, size_t n) {
  static_assert(isReadService(Service), "the firmware sends only services that read (ReadRequest.h)");
  if (n > 6) n = 6;
  CanFrame f = {id, false, 8, {static_cast<uint8_t>(1 + n), Service, kRequestPadByte, kRequestPadByte,
                               kRequestPadByte, kRequestPadByte, kRequestPadByte, kRequestPadByte}};
  for (size_t i = 0; i < n; i++) f.data[2 + i] = params[i];
  return f;
}

}  // namespace gnimu
