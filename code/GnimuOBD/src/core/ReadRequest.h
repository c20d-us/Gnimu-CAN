// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

// Every frame the firmware sends is built here (docs/architecture.md, Vehicle
// profiles, Reads only): requests only for services that read - Mode 0x01 current
// data, Mode 0x09 vehicle information, Mode 0x21 (manufacturer data, should
// a car need it) and UDS 0x22 ReadDataByIdentifier - and the ISO-TP flow
// control that asks for the rest of a reply. A request for anything else
// fails to compile, so no profile, on any car, can write data (0x2E), control
// outputs (0x2F), run routines (0x31), reset an ECU (0x11), turn off
// communication (0x28) or change the diagnostic session (0x10). The worst a
// wrong profile can do is read the wrong thing.
//
// The send paths (core/CanIo.h) take only a TxFrame, which only the two
// builders here make, so a CanFrame put together elsewhere can't be sent by
// mistake.

#include <stddef.h>
#include <stdint.h>

#include "CanFrame.h"

namespace gnimu {

constexpr uint8_t kRequestPadByte = 0x55;  // ISO 15765-4's recommended padding

constexpr bool isReadService(uint8_t service) {
  return service == 0x01 || service == 0x09 || service == 0x21 || service == 0x22;
}

class TxFrame;
template <uint8_t Service>
TxFrame readOnlyRequest(uint32_t id, const uint8_t* params, size_t n);
TxFrame flowControl(uint32_t id);

// A frame the firmware may send: a CanFrame only readOnlyRequest and
// flowControl make. Default-constructed, it's empty, to hold a builder's
// result.
class TxFrame : public CanFrame {
 public:
  TxFrame() : CanFrame{} {}

 private:
  explicit TxFrame(const CanFrame& f) : CanFrame(f) {}
  template <uint8_t Service>
  friend TxFrame readOnlyRequest(uint32_t id, const uint8_t* params, size_t n);
  friend TxFrame flowControl(uint32_t id);
};

// A request for `Service` to `id`: an ISO-TP single frame, the service then
// `n` parameter bytes (at most 6), padded to 8 bytes.
template <uint8_t Service>
inline TxFrame readOnlyRequest(uint32_t id, const uint8_t* params, size_t n) {
  static_assert(isReadService(Service), "the firmware sends only services that read (ReadRequest.h)");
  if (n > 6) n = 6;
  CanFrame f = {id, false, 8, {static_cast<uint8_t>(1 + n), Service, kRequestPadByte, kRequestPadByte,
                               kRequestPadByte, kRequestPadByte, kRequestPadByte, kRequestPadByte}};
  for (size_t i = 0; i < n; i++) f.data[2 + i] = params[i];
  return TxFrame(f);
}

// The ISO-TP flow control a receiver sends to `id` after a first frame:
// continue, send the rest with no limit on the block size, no gap between
// frames.
inline TxFrame flowControl(uint32_t id) {
  return TxFrame(CanFrame{id, false, 8,
                          {0x30, 0x00, 0x00, kRequestPadByte, kRequestPadByte, kRequestPadByte, kRequestPadByte,
                           kRequestPadByte}});
}

}  // namespace gnimu
