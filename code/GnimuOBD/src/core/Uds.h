// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "CanFrame.h"
#include "List.h"
#include "Obd2.h"
#include "ReadRequest.h"
#include "vendor/gnimu_frame/layout_v1.h"

namespace gnimu {
namespace uds {

namespace frame = gnimu_frame::v1;

// UDS (ISO 14229) 0x22 ReadDataByIdentifier over the OBD-II path: normal
// 11-bit addressing, the same request and response IDs as Mode 0x01, frames
// padded to 8 bytes (docs/architecture.md, Vehicle profiles). A request asks
// for one or more 16-bit data identifiers (DIDs); the reply is 0x62, then
// each DID followed by its data.
constexpr uint8_t kReadDataByIdentifier = 0x22;
constexpr uint8_t kPositiveResponse = 0x40;  // added to the service in a reply

// The most DIDs one request can carry in a single frame: 7 bytes of payload,
// the service and three DIDs. A functional request (0x7DF) must be a single
// frame. A car may take fewer: the M2's DME answers at most 2.
constexpr size_t kMaxDidsPerRequest = 3;
// The longest DID data this code reads.
constexpr size_t kMaxDidBytes = 4;
// The longest reply to a request: 0x62, then each DID and its data.
constexpr size_t kMaxReplyBytes = 1 + kMaxDidsPerRequest * (2 + kMaxDidBytes);

// A 0x22 request for `count` DIDs (1 to kMaxDidsPerRequest) to `requestId`:
// a single frame, padded to 8 bytes.
inline TxFrame readRequest(const uint16_t* dids, size_t count, uint32_t requestId) {
  if (count > kMaxDidsPerRequest) count = kMaxDidsPerRequest;
  uint8_t params[2 * kMaxDidsPerRequest];
  for (size_t i = 0; i < count; i++) {
    params[2 * i] = static_cast<uint8_t>(dids[i] >> 8);
    params[2 * i + 1] = static_cast<uint8_t>(dids[i]);
  }
  return readOnlyRequest<kReadDataByIdentifier>(requestId, params, 2 * count);
}

// Splits a reply to a request for several DIDs: its payload is 0x62, then
// each DID the ECU answers followed by its data bytes, in the order asked,
// and nothing after. An ECU may leave out a DID it can't read, but not
// reorder them. `dids` and `lengths` are what was asked for and each one's
// data length; `offsets[i]` gets where dids[i]'s data starts in `payload`,
// or 0 when the reply left it out. False when the reply doesn't split
// exactly (a DID not asked for, repeated or out of order, a length that
// doesn't add up, nothing answered): the whole reply is untrustworthy.
inline bool splitReadReply(const uint8_t* payload, size_t len, const uint16_t* dids, const uint8_t* lengths,
                           size_t count, uint8_t* offsets) {
  for (size_t j = 0; j < count; j++) offsets[j] = 0;
  if (len < 1 || payload[0] != kReadDataByIdentifier + kPositiveResponse) return false;
  size_t at = 1;
  size_t j = 0;  // the next DID it may be
  size_t answered = 0;
  while (at < len) {
    if (at + 2 > len) return false;
    const uint16_t did = static_cast<uint16_t>((payload[at] << 8) | payload[at + 1]);
    while (j < count && dids[j] != did) j++;
    if (j == count || at + 2 + lengths[j] > len) return false;
    offsets[j] = static_cast<uint8_t>(at + 2);
    at += 2 + lengths[j];
    j++;
    answered++;
  }
  return answered > 0;
}

// True, filling `nrc`, when `f`'s payload is a single-frame negative response
// to a 0x22 request: 7F 22 and a response code. The ID is the caller's to
// check. Obd2.h has the codes: isNotSupported(), kResponsePending,
// kBusyRepeatRequest.
inline bool parseNegativeReply(const CanFrame& f, uint8_t& nrc) {
  if (f.extended || f.len < 4) return false;
  if (f.data[0] != 0x03 || f.data[1] != obd2::kNegativeResponse || f.data[2] != kReadDataByIdentifier) return false;
  nrc = f.data[3];
  return true;
}

// Whether `f` is a frame of a 0x22 reply: a single frame starting 0x62 or
// 7F 22, or a first frame starting 0x62. Kept away from the Mode 0x01
// poller, so a 0x22 reply that comes after its request timed out can't
// count against Mode 0x01.
inline bool isReplyFrame(const CanFrame& f) {
  if (f.extended || f.len < 3) return false;
  const uint8_t type = f.data[0] >> 4;
  if (type == 0)
    return f.data[1] == kReadDataByIdentifier + kPositiveResponse ||
           (f.data[1] == obd2::kNegativeResponse && f.data[2] == kReadDataByIdentifier);
  return type == 1 && f.data[2] == kReadDataByIdentifier + kPositiveResponse;
}

// A raw value with a meaning of its own: bmw-f87's gear, where 7 is reverse
// and the frame wants -1.
struct ValueMap {
  int32_t raw;
  float value;
};

// How a DID's data becomes a frame field's value: raw * scale + offset, where
// raw is the first `bytes` data bytes, big-endian, signed (two's complement)
// when `isSigned`. `bytes` is all of the DID's data, used or not: a reply to
// several DIDs is split by it. These come from the car maker, not a standard,
// so each vehicle profile has its own table (src/vehicles).
//
// Beyond that common form: a value map, checked first; a Mode 0x01 PID whose
// value is subtracted (a pressure read as absolute, minus barometric pressure:
// the PID is polled as a helper); and, for anything stranger, a function of
// the data bytes in place of the rest. Entries name their fields, and every
// field has a default, so a field added later changes no existing profile.
struct DidDecoder {
  frame::Field field = {};  // the frame field it fills
  uint16_t did = 0;
  uint8_t bytes = 1;  // data bytes in the reply, 1 to kMaxDidBytes
  bool isSigned = false;
  float scale = 1.0f;
  float offset = 0.0f;
  const char* name = "";  // for the console
  const char* unit = "";
  List<ValueMap> map = {};
  uint8_t minusPid = 0;  // 0: nothing subtracted
  float (*function)(const uint8_t* data) = nullptr;
  uint32_t every = 1;  // its period in the poll schedule's ticks (core/PollTicks.h)
};

// The raw value of a DID's data: big-endian, sign-extended when signed.
inline int32_t raw(const DidDecoder& d, const uint8_t* data) {
  uint32_t v = 0;
  for (uint8_t i = 0; i < d.bytes; i++) v = (v << 8) | data[i];
  if (d.isSigned && d.bytes < 4 && (v & (1u << (8 * d.bytes - 1)))) v |= ~0u << (8 * d.bytes);
  return static_cast<int32_t>(v);
}

// The DID's own value, before anything is subtracted (minusPid is the
// caller's: it needs another channel's value).
inline float decode(const DidDecoder& d, const uint8_t* data) {
  if (d.function) return d.function(data);
  const int32_t r = raw(d, data);
  for (const ValueMap& m : d.map)
    if (m.raw == r) return m.value;
  return static_cast<float>(r) * d.scale + d.offset;
}

}  // namespace uds
}  // namespace gnimu
