// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

// UDS 0x22: the request frame, splitting replies (DIDs left out, out of
// order, lengths that don't add up), negative responses, and the decoders,
// including the bmw-f87 profile's against replies the M2 gave.

#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "../code/GnimuCAN/src/core/Uds.h"
#include "../code/GnimuCAN/src/vehicles/bmw_f87.h"

using namespace gnimu;

static bool near(float a, float b) { return fabsf(a - b) < 1e-3f; }

static void testRequest() {
  const uint16_t one[] = {0x586F};
  CanFrame f = uds::readRequest(one, 1, 0x7DF);
  const uint8_t want1[8] = {0x03, 0x22, 0x58, 0x6F, 0x55, 0x55, 0x55, 0x55};
  assert(f.id == 0x7DF && !f.extended && f.len == 8);
  for (int i = 0; i < 8; i++) assert(f.data[i] == want1[i]);

  const uint16_t two[] = {0x58B7, 0x5881};
  f = uds::readRequest(two, 2, 0x7E0);
  const uint8_t want2[8] = {0x05, 0x22, 0x58, 0xB7, 0x58, 0x81, 0x55, 0x55};
  assert(f.id == 0x7E0);
  for (int i = 0; i < 8; i++) assert(f.data[i] == want2[i]);

  // More than fits a single frame is capped.
  const uint16_t four[] = {1, 2, 3, 4};
  f = uds::readRequest(four, 4, 0x7DF);
  assert(f.data[0] == 0x07 && f.data[6] == 0 && f.data[7] == 3);
}

static void testSplit() {
  const uint16_t dids[] = {0x5881, 0x586F};
  const uint8_t lengths[] = {1, 2};
  uint8_t offsets[2];

  // Both, in order.
  const uint8_t both[] = {0x62, 0x58, 0x81, 0x03, 0x58, 0x6F, 0x0A, 0xB4};
  assert(uds::splitReadReply(both, sizeof(both), dids, lengths, 2, offsets));
  assert(offsets[0] == 3 && offsets[1] == 6);

  // The first left out, then the second left out.
  const uint8_t second[] = {0x62, 0x58, 0x6F, 0x0A, 0xB4};
  assert(uds::splitReadReply(second, sizeof(second), dids, lengths, 2, offsets));
  assert(offsets[0] == 0 && offsets[1] == 3);
  const uint8_t first[] = {0x62, 0x58, 0x81, 0x03};
  assert(uds::splitReadReply(first, sizeof(first), dids, lengths, 2, offsets));
  assert(offsets[0] == 3 && offsets[1] == 0);

  // Out of order, repeated, not asked for, short, long, nothing, not 0x62.
  const uint8_t swapped[] = {0x62, 0x58, 0x6F, 0x0A, 0xB4, 0x58, 0x81, 0x03};
  assert(!uds::splitReadReply(swapped, sizeof(swapped), dids, lengths, 2, offsets));
  const uint8_t twice[] = {0x62, 0x58, 0x81, 0x03, 0x58, 0x81, 0x03};
  assert(!uds::splitReadReply(twice, sizeof(twice), dids, lengths, 2, offsets));
  const uint8_t other[] = {0x62, 0x43, 0x00, 0x80};
  assert(!uds::splitReadReply(other, sizeof(other), dids, lengths, 2, offsets));
  const uint8_t shortData[] = {0x62, 0x58, 0x6F, 0x0A};
  assert(!uds::splitReadReply(shortData, sizeof(shortData), dids, lengths, 2, offsets));
  const uint8_t extra[] = {0x62, 0x58, 0x81, 0x03, 0x00};
  assert(!uds::splitReadReply(extra, sizeof(extra), dids, lengths, 2, offsets));
  const uint8_t halfDid[] = {0x62, 0x58, 0x81, 0x03, 0x58};
  assert(!uds::splitReadReply(halfDid, sizeof(halfDid), dids, lengths, 2, offsets));
  const uint8_t empty[] = {0x62};
  assert(!uds::splitReadReply(empty, sizeof(empty), dids, lengths, 2, offsets));
  const uint8_t mode01[] = {0x41, 0x0C, 0x0B, 0xB8};
  assert(!uds::splitReadReply(mode01, sizeof(mode01), dids, lengths, 2, offsets));
  assert(offsets[0] == 0 && offsets[1] == 0);
}

static void testNegative() {
  uint8_t nrc = 0;
  const CanFrame refused = {0x7E8, false, 8, {0x03, 0x7F, 0x22, 0x31, 0xAA, 0xAA, 0xAA, 0xAA}};
  assert(uds::parseNegativeReply(refused, nrc) && nrc == 0x31);
  assert(obd2::isNotSupported(nrc));
  // A Mode 0x01 negative response isn't a 0x22 one.
  const CanFrame mode01 = {0x7E8, false, 8, {0x03, 0x7F, 0x01, 0x31, 0xAA, 0xAA, 0xAA, 0xAA}};
  assert(!uds::parseNegativeReply(mode01, nrc));
  const CanFrame positive = {0x7E8, false, 8, {0x04, 0x62, 0x58, 0x81, 0x00, 0xAA, 0xAA, 0xAA}};
  assert(!uds::parseNegativeReply(positive, nrc));
  const CanFrame shortFrame = {0x7E8, false, 3, {0x03, 0x7F, 0x22}};
  assert(!uds::parseNegativeReply(shortFrame, nrc));
}

static void testReplyFrames() {
  const CanFrame single = {0x7E8, false, 8, {0x04, 0x62, 0x58, 0x81, 0x00, 0xAA, 0xAA, 0xAA}};
  const CanFrame first = {0x7E8, false, 8, {0x10, 0x08, 0x62, 0x58, 0x81, 0x00, 0x58, 0x6F}};
  const CanFrame refused = {0x7E8, false, 8, {0x03, 0x7F, 0x22, 0x31, 0xAA, 0xAA, 0xAA, 0xAA}};
  assert(uds::isReplyFrame(single) && uds::isReplyFrame(first) && uds::isReplyFrame(refused));
  // Mode 0x01's replies and negative responses, flow control, and a
  // consecutive frame (it can't be told apart, and goes to whoever waits).
  const CanFrame mode01 = {0x7E8, false, 8, {0x04, 0x41, 0x0C, 0x0B, 0xB8, 0x55, 0x55, 0x55}};
  const CanFrame mode01First = {0x7E8, false, 8, {0x10, 0x0A, 0x41, 0x0C, 0x0B, 0xB8, 0x11, 0x20}};
  const CanFrame mode01Refused = {0x7E8, false, 8, {0x03, 0x7F, 0x01, 0x31, 0x55, 0x55, 0x55, 0x55}};
  const CanFrame fc = {0x7E8, false, 8, {0x30, 0x00, 0x00, 0x55, 0x55, 0x55, 0x55, 0x55}};
  const CanFrame cf = {0x7E8, false, 8, {0x21, 0x62, 0x00, 0x55, 0x55, 0x55, 0x55, 0x55}};
  assert(!uds::isReplyFrame(mode01) && !uds::isReplyFrame(mode01First) && !uds::isReplyFrame(mode01Refused));
  assert(!uds::isReplyFrame(fc) && !uds::isReplyFrame(cf));
  CanFrame ext = single;
  ext.extended = true;
  assert(!uds::isReplyFrame(ext));
}

static void testDecode() {
  using F = gnimu_frame::v1::Field;
  const uds::DidDecoder u8 = {F::CoolantTemp, 0x4300, 1, false, 0.75f, -48.0f, "Coolant", "C"};
  const uint8_t coolant[] = {0x9C};  // 156 * 0.75 - 48 = 69
  assert(uds::raw(u8, coolant) == 156);
  assert(near(uds::decode(u8, coolant), 69.0f));

  const uds::DidDecoder s8 = {F::Gear, 1, 1, true, 1.0f, 0.0f, "", ""};
  const uint8_t minus1[] = {0xFF};
  const uint8_t plus3[] = {0x03};
  assert(uds::raw(s8, minus1) == -1 && uds::raw(s8, plus3) == 3);

  const uds::DidDecoder s16 = {F::Gear, 1, 2, true, 0.1f, 0.0f, "", ""};
  const uint8_t neg[] = {0xFF, 0x38};  // -200
  assert(uds::raw(s16, neg) == -200 && near(uds::decode(s16, neg), -20.0f));
  const uds::DidDecoder u16 = {F::Gear, 1, 2, false, 1.0f, 0.0f, "", ""};
  assert(uds::raw(u16, neg) == 0xFF38);

  const uds::DidDecoder s32 = {F::Gear, 1, 4, true, 1.0f, 0.0f, "", ""};
  const uint8_t big[] = {0xFF, 0xFF, 0xFF, 0xFE};
  assert(uds::raw(s32, big) == -2);
}

// The decoders' value maps and functions, which a profile may use where
// scale and offset can't say it.
static float tenths(const uint8_t* d) { return static_cast<float>(d[0]) / 10.0f + static_cast<float>(d[1]); }
static void testMapAndFunction() {
  using F = gnimu_frame::v1::Field;
  static constexpr uds::ValueMap kGears[] = {{7, -1.0f}, {0, 0.0f}};
  const uds::DidDecoder gear = {.field = F::Gear, .did = 0x5881, .map = kGears};
  const uint8_t reverse[] = {7}, neutral[] = {0}, third[] = {3};
  assert(near(uds::decode(gear, reverse), -1.0f) && near(uds::decode(gear, neutral), 0.0f));
  // Not in the map: scale and offset, as without one.
  assert(near(uds::decode(gear, third), 3.0f));
  // A function wins over both.
  const uds::DidDecoder f = {.field = F::Gear, .did = 1, .bytes = 2, .scale = 100.0f, .map = kGears,
                             .function = tenths};
  const uint8_t raw[] = {7, 2};
  assert(near(uds::decode(f, raw), 2.7f));
}

// The bmw-f87 profile's decoders against what the M2 gave (docs/uds-probe-test.md,
// Results; docs/refresh-test.md). Subtracting barometric pressure is the
// link's (tests/test_cars_bmw_f87.cpp).
static const uds::DidDecoder& f87Did(uint16_t did) {
  for (const uds::DidDecoder& d : vehicle::kBmwF87.dids)
    if (d.did == did) return d;
  assert(false);
  return vehicle::kBmwF87.dids[0];
}
static void testBmwF87() {
  using F = gnimu_frame::v1::Field;
  const vehicle::Profile& f87 = vehicle::kBmwF87;
  assert(f87.dids.count == 6 && f87.ecu.didsPerRequest == 2);
  const uds::DidDecoder& rpm = f87Did(0x4807);
  const uds::DidDecoder& pedal = f87Did(0x480B);
  const uds::DidDecoder& throttle = f87Did(0x4600);
  const uds::DidDecoder& boost = f87Did(0x4205);
  const uds::DidDecoder& gear = f87Did(0x5881);
  const uds::DidDecoder& oil = f87Did(0x586F);
  assert(rpm.field == F::EngineSpeed && pedal.field == F::AcceleratorPedal && throttle.field == F::ThrottlePosition);
  assert(boost.field == F::Boost && gear.field == F::Gear && oil.field == F::OilPressure);
  // 05 62 48 07 0B 4C: 723 rpm at idle.
  const uint8_t idleRpm[] = {0x0B, 0x4C};
  assert(near(uds::decode(rpm, idleRpm), 723.0f));
  const uint8_t zero[] = {0x00, 0x00}, full[] = {0xFF, 0xFF};
  assert(near(uds::decode(pedal, zero), 0.0f) && near(uds::decode(pedal, full), 100.0f));
  const uint8_t opening[] = {0x00, 0x8C};  // 140 / 4096: 3.4 %, at idle
  assert(fabsf(uds::decode(throttle, opening) - 3.42f) < 0.01f);
  // 1011.2 hPa at idle: 101.1 kPa absolute, before barometric is subtracted.
  const uint8_t ambient[] = {0x32, 0x8F};  // 12943 x 0.078125 hPa
  assert(fabsf(uds::decode(boost, ambient) - 101.12f) < 0.01f);
  assert(boost.minusPid == 0x33 && oil.minusPid == 0x33);
  // Gear: neutral 0, forward 1-6, reverse 7 sent as -1.
  const uint8_t neutral[] = {0}, third[] = {3}, reverse[] = {7};
  assert(near(uds::decode(gear, neutral), 0.0f) && near(uds::decode(gear, third), 3.0f));
  assert(near(uds::decode(gear, reverse), -1.0f));
  const uint8_t idle[] = {0x0A, 0xB4};  // 2,740 hPa
  assert(near(uds::decode(oil, idle), 274.0f));
  // From the refresh probe (m2-refresh-1.log, 2026-12-05): 05 62 58 6F 0A 15.
  const uint8_t probe[] = {0x0A, 0x15};  // 2,581 hPa
  assert(near(uds::decode(oil, probe), 258.1f));
  // A pair fits a request, and its reply splits: 4807 480B as the probe's
  // MULTI got it, in two frames.
  const uint16_t dids[] = {rpm.did, pedal.did};
  const uint8_t lengths[] = {rpm.bytes, pedal.bytes};
  const uint8_t reply[] = {0x62, 0x48, 0x07, 0x0B, 0x4C, 0x48, 0x0B, 0x00, 0x00};
  uint8_t offsets[2];
  assert(uds::splitReadReply(reply, sizeof(reply), dids, lengths, 2, offsets));
}

int main() {
  testRequest();
  testSplit();
  testNegative();
  testReplyFrames();
  testDecode();
  testMapAndFunction();
  testBmwF87();
  printf("uds: all tests passed\n");
  return 0;
}
