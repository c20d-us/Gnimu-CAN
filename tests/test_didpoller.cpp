// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

// 0x22 polling, as the poll schedule drives it: each DID asked for alone
// before it joins the rotation, and again every retryMs while it doesn't
// answer, one leaving the rotation after going unanswered alone, two-frame
// replies and flow control to the physical address, timeouts, DIDs left out
// and going silent, refusals of a DID and of several, the fall back to one
// DID per request, other traffic ignored, how long the ECU has been silent,
// stopping, a DID not scheduled, and a profile with no DIDs.

#include <assert.h>
#include <stdio.h>

#include <initializer_list>

#include "../code/GnimuOBD/src/core/DidPoller.h"

using namespace gnimu;
using F = gnimu_frame::v1::Field;

static const uds::DidDecoder kDecoders[] = {
    {F::BrakePressure, 0x58B7, 1, false, 1.0f, 0.0f, "Brake", ""},
    {F::Gear, 0x5881, 1, true, 1.0f, 0.0f, "Gear", ""},
    {F::OilPressure, 0x586F, 2, true, 0.1f, 0.0f, "Oil", "kPa"},
};
enum { kBrake, kGear, kOil };
static const DidPollerConfig kConfig = {50, 5000, 3, 3};
static const uint32_t kPhysical = 0x7E0;
static const uint32_t kReply = 0x7E8;

using Poller = DidPoller<3>;

static CanFrame frame(uint32_t id, const uint8_t (&d)[8]) {
  CanFrame f = {id, false, 8, {}};
  for (int i = 0; i < 8; i++) f.data[i] = d[i];
  return f;
}

static uint16_t did(const CanFrame& req, int j) {
  return static_cast<uint16_t>((req.data[2 + 2 * j] << 8) | req.data[3 + 2 * j]);
}

// The request for DIDs `idx`, as the schedule asks.
static bool ask(Poller& p, std::initializer_list<uint8_t> idx, uint32_t now, TxFrame& req) {
  return p.sendDids(idx.begin(), idx.size(), now, req);
}

// A single-frame reply for one 1-byte DID, or one 2-byte DID.
static CanFrame one(uint16_t d, uint8_t a) {
  const uint8_t b[8] = {0x04, 0x62, static_cast<uint8_t>(d >> 8), static_cast<uint8_t>(d), a, 0xAA, 0xAA, 0xAA};
  return frame(kReply, b);
}
static CanFrame oneWide(uint16_t d, uint8_t hi, uint8_t lo) {
  const uint8_t b[8] = {0x05, 0x62, static_cast<uint8_t>(d >> 8), static_cast<uint8_t>(d), hi, lo, 0xAA, 0xAA};
  return frame(kReply, b);
}
static CanFrame negative(uint8_t nrc) {
  const uint8_t b[8] = {0x03, 0x7F, 0x22, nrc, 0xAA, 0xAA, 0xAA, 0xAA};
  return frame(kReply, b);
}

// Brake and gear: 7 bytes, a single frame.
static CanFrame brakeGear(uint8_t brake, uint8_t gear) {
  const uint8_t b[8] = {0x07, 0x62, 0x58, 0xB7, brake, 0x58, 0x81, gear};
  return frame(kReply, b);
}

// Brake and oil: 8 bytes, a first frame and one consecutive frame.
static void brakeOil(Poller& p, uint32_t now, uint8_t brake, uint8_t hi, uint8_t lo) {
  const uint8_t ff[8] = {0x10, 0x08, 0x62, 0x58, 0xB7, brake, 0x58, 0x6F};
  assert(!p.onFrame(frame(kReply, ff), now));
  TxFrame fc;
  assert(p.takeFlowControl(fc));
  assert(fc.id == kPhysical && fc.data[0] == 0x30 && fc.data[1] == 0 && fc.data[2] == 0);
  assert(!p.takeFlowControl(fc));
  const uint8_t cf[8] = {0x21, hi, lo, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA};
  assert(p.onFrame(frame(kReply, cf), now + 1));
}

// A request sent at `sentMs` goes unanswered: still waiting 1 ms before the
// timeout, timed out at it.
static void unanswered(Poller& p, uint32_t sentMs) {
  p.checkTimeout(sentMs + kConfig.timeoutMs - 1);
  assert(p.busy());
  p.checkTimeout(sentMs + kConfig.timeoutMs);
  assert(!p.busy());
}

// Starts a session at t=0 and answers each DID asked for alone to join, in
// table order. Returns the time after.
static uint32_t joinAll(Poller& p) {
  p.start(kPhysical, 0x7DF, 0);
  TxFrame req;
  uint32_t t = 0;
  for (size_t k = 0; k < 3; k++) {
    t += 25;
    assert(!p.inRotation(k) && p.channel(k).state == ChannelState::Unknown);
    const size_t j = p.joinDue(t);
    assert(j == k);  // table order
    const uint8_t idx[] = {static_cast<uint8_t>(j)};
    assert(p.sendDids(idx, 1, t, req));
    assert(req.id == 0x7DF && req.data[0] == 0x03 && did(req, 0) == kDecoders[k].did);
    assert(p.joinDue(t) == (k + 1 < 3 ? k + 1 : 3));  // the one in flight isn't due again
    assert(p.onFrame(k == kOil ? oneWide(kDecoders[k].did, 0x0A, 0xB4) : one(kDecoders[k].did, 0), t + 10));
    assert(p.inRotation(k) && p.channel(k).state == ChannelState::Polling);
  }
  assert(p.joinDue(t) == 3);
  return t;
}

static void testJoinThenPairs() {
  Poller p(kDecoders, 3, kConfig);
  uint32_t t = joinAll(p);
  TxFrame req;
  // In the rotation: the schedule's pairs, one request at a time.
  t += 25;
  assert(ask(p, {kBrake, kGear}, t, req) && req.data[0] == 0x05 && did(req, 0) == 0x58B7 && did(req, 1) == 0x5881);
  assert(p.busy() && !ask(p, {kOil}, t, req));
  assert(p.onFrame(brakeGear(3, 2), t + 10));
  assert(p.channel(kBrake).data[0] == 3 && p.channel(kGear).data[0] == 2);
  // Brake and oil: a reply in two frames, flow control to the ECU.
  t += 25;
  assert(ask(p, {kBrake, kOil}, t, req));
  brakeOil(p, t + 10, 4, 0x0A, 0x15);
  assert(p.channel(kOil).data[0] == 0x0A && p.channel(kOil).data[1] == 0x15 && p.channel(kOil).replies == 2);
  const DidStats& s = p.stats();
  assert(s.requests == 5 && s.replies == 5 && s.timeouts == 0 && !p.singles());
}

// Only DIDs in the rotation go in a request the schedule asks for.
static void testOnlyInRotation() {
  Poller p(kDecoders, 3, kConfig);
  p.start(kPhysical, 0x7DF, 0);
  TxFrame req;
  // None in the rotation yet: asking for several sends nothing.
  assert(!ask(p, {kBrake, kGear}, 10, req) && p.stats().requests == 0);
  // Brake joins; a pair asked with gear still waiting carries brake alone.
  assert(ask(p, {kBrake}, 10, req) && p.onFrame(one(0x58B7, 1), 20));
  assert(ask(p, {kBrake, kGear}, 30, req) && req.data[0] == 0x03 && did(req, 0) == 0x58B7);
  assert(p.onFrame(one(0x58B7, 2), 40));
}

// Unanswered when asked alone to join: asked again retryMs later. In the
// rotation, asked alone and unanswered silentAfter times in a row: out
// again.
static void testJoinRetry() {
  Poller p(kDecoders, 3, kConfig);
  p.start(kPhysical, 0x7DF, 0);
  TxFrame req;
  assert(p.joinDue(0) == kBrake && ask(p, {kBrake}, 0, req));
  unanswered(p, 0);
  assert(p.channel(kBrake).state == ChannelState::Unsupported);
  // Gear next; brake again only after retryMs.
  assert(p.joinDue(60) == kGear);
  assert(ask(p, {kGear}, 60, req) && p.onFrame(one(0x5881, 1), 70));
  assert(ask(p, {kOil}, 80, req) && p.onFrame(oneWide(0x586F, 1, 2), 90));
  assert(p.joinDue(5049) == 3 && p.joinDue(5050) == kBrake);
  assert(ask(p, {kBrake}, 5050, req) && p.onFrame(one(0x58B7, 7), 5060));
  assert(p.inRotation(kBrake));
  // "Conditions not correct" to one joining: not yet, retryMs.
  Poller q(kDecoders, 3, kConfig);
  q.start(kPhysical, 0x7DF, 0);
  assert(ask(q, {kBrake}, 0, req) && q.onFrame(negative(0x22), 10));
  assert(q.channel(kBrake).state == ChannelState::Unsupported && q.joinDue(20) == kGear);
  // Gear, in the rotation and asked alone, unanswered three times: out.
  assert(ask(q, {kGear}, 20, req) && q.onFrame(one(0x5881, 1), 30));
  uint32_t t = 100;
  for (int k = 0; k < 3; k++, t += 100) {
    assert(q.inRotation(kGear) && ask(q, {kGear}, t, req));
    unanswered(q, t);
  }
  assert(!q.inRotation(kGear) && q.channel(kGear).state == ChannelState::Unsupported);
}

static void testTimeoutAndFallBack() {
  Poller p(kDecoders, 3, kConfig);
  uint32_t t = joinAll(p);
  TxFrame req;
  // Three pair requests in a row go unanswered and time out.
  for (int k = 0; k < 3; k++) {
    t += 100;
    assert(!p.singles());
    assert(ask(p, {kBrake, kGear}, t, req) && req.data[0] == 0x05);
    unanswered(p, t);
  }
  const DidStats& s = p.stats();
  assert(s.timeouts == 3 && p.singles());
  assert(p.takeFellBack() && !p.takeFellBack());
  // Each DID in the requests that failed missed 3 in a row: silent, still
  // in the rotation.
  assert(p.channel(kBrake).misses == 3 && p.channel(kBrake).state == ChannelState::Silent && p.inRotation(kBrake));
  // C clears the counts, not what they decided.
  p.clearStats();
  assert(p.stats().timeouts == 0 && p.stats().requests == 0 && p.singles());
  assert(p.channel(kBrake).misses == 0 && p.channel(kBrake).requests == 0 && p.channel(kBrake).missesInRow == 3);
  assert(p.channel(kBrake).state == ChannelState::Silent);
  // One DID per request from here, whatever the chunk.
  t += 100;
  assert(ask(p, {kBrake, kGear}, t, req) && req.data[0] == 0x03 && did(req, 0) == 0x58B7);
  assert(p.onFrame(one(0x58B7, 5), t + 10));
  assert(p.channel(kBrake).state == ChannelState::Polling && p.channel(kBrake).missesInRow == 0);
  // A new session asks for two again.
  p.start(kPhysical, 0x7DF, t);
  assert(!p.singles() && p.stats().timeouts == 0);
}

static void testPairFailuresCountInRow() {
  Poller p(kDecoders, 3, kConfig);
  uint32_t t = joinAll(p);
  TxFrame req;
  // Two failures, a good pair reply, two more: no fall back.
  for (int k = 0; k < 5; k++) {
    t += 100;
    assert(ask(p, {kBrake, kGear}, t, req));
    if (k == 2) {
      assert(p.onFrame(brakeGear(1, 1), t + 10));
    } else {
      unanswered(p, t);
    }
  }
  assert(p.stats().timeouts == 4 && !p.singles());
  // A malformed reply counts too.
  t += 100;
  assert(ask(p, {kBrake, kGear}, t, req));
  const uint8_t bad[8] = {0x07, 0x62, 0x58, 0x81, 0x01, 0x58, 0xB7, 0x01};  // out of order
  assert(p.onFrame(frame(kReply, bad), t + 10));
  assert(p.stats().malformed == 1 && p.singles());  // third in a row, with the two before
  assert(p.channel(kBrake).state != ChannelState::Refused);
}

// Refused as a pair: about asking for two, not about the DIDs. Refused
// alone: that DID is dropped for the session.
static void testRefused() {
  Poller p(kDecoders, 3, kConfig);
  uint32_t t = joinAll(p);
  TxFrame req;
  for (int k = 0; k < 3; k++) {
    t += 25;
    assert(ask(p, {kBrake, kGear}, t, req) && p.onFrame(negative(0x31), t + 10));
  }
  assert(p.stats().refused == 3 && p.singles());
  for (size_t i = 0; i < 3; i++) assert(p.inRotation(i));
  t += 25;
  assert(ask(p, {kOil}, t, req) && p.onFrame(negative(0x31), t + 10));
  assert(p.channel(kOil).state == ChannelState::Refused && !p.inRotation(kOil));
  assert(!ask(p, {kOil}, t + 25, req) && p.joinDue(t + 100000) == 3);
  // Refused when asked alone to join: never asked again.
  Poller q(kDecoders, 3, kConfig);
  q.start(kPhysical, 0x7DF, 0);
  assert(ask(q, {kBrake}, 0, req) && q.onFrame(negative(0x31), 10));
  assert(q.channel(kBrake).state == ChannelState::Refused && q.joinDue(100000) == kGear);
}

static void testLeftOutAndSilent() {
  Poller p(kDecoders, 3, kConfig);
  uint32_t t = joinAll(p);
  TxFrame req;
  // Gear left out of three replies: silent, still asked for; then back.
  for (int k = 0; k < 3; k++) {
    t += 25;
    assert(ask(p, {kBrake, kGear}, t, req));
    assert(p.onFrame(one(0x58B7, 9), t + 10));
  }
  assert(p.channel(kGear).state == ChannelState::Silent && p.channel(kGear).misses == 3 && p.inRotation(kGear));
  assert(p.channel(kBrake).state == ChannelState::Polling && !p.singles() && p.stats().malformed == 0);
  t += 25;
  assert(ask(p, {kBrake, kGear}, t, req) && p.onFrame(brakeGear(9, 2), t + 10));
  assert(p.channel(kGear).state == ChannelState::Polling && p.channel(kGear).missesInRow == 0);
}

static void testOtherTraffic() {
  Poller p(kDecoders, 3, kConfig);
  uint32_t t = joinAll(p) + 25;
  TxFrame req;
  assert(ask(p, {kBrake, kGear}, t, req));
  // A late Mode 0x01 reply, its negative response, another ECU, an
  // extended ID: none of them ours, the request still waits.
  const uint8_t mode01[8] = {0x04, 0x41, 0x0C, 0x0B, 0xB8, 0x55, 0x55, 0x55};
  assert(!p.onFrame(frame(kReply, mode01), t + 1));
  const uint8_t mode01First[8] = {0x10, 0x0A, 0x41, 0x0C, 0x0B, 0xB8, 0x11, 0x20};
  assert(!p.onFrame(frame(kReply, mode01First), t + 1));
  const uint8_t neg01[8] = {0x03, 0x7F, 0x01, 0x31, 0x55, 0x55, 0x55, 0x55};
  assert(!p.onFrame(frame(kReply, neg01), t + 1));
  CanFrame otherEcu = brakeGear(1, 1);
  otherEcu.id = 0x7E9;
  assert(!p.onFrame(otherEcu, t + 2));
  CanFrame ext = brakeGear(1, 1);
  ext.extended = true;
  assert(!p.onFrame(ext, t + 2));
  assert(p.busy());
  // "Pending" keeps it waiting, and counts as the ECU answering; then the
  // reply.
  assert(p.onFrame(negative(0x78), t + 40));
  assert(p.silentForMs(t + 40) == 0);
  p.checkTimeout(t + 60);
  assert(p.busy());
  assert(p.onFrame(brakeGear(4, 4), t + 70));
  assert(!p.busy() && p.channel(kBrake).data[0] == 4);
  // Nothing in flight: a reply is ignored.
  assert(!p.onFrame(brakeGear(5, 5), t + 71));
  assert(p.channel(kBrake).data[0] == 4 && p.silentForMs(t + 170) == 100);
}

static void testSendIdStop() {
  Poller p(kDecoders, 3, kConfig);
  uint32_t t = joinAll(p) + 25;
  TxFrame req;
  p.setSendId(kPhysical);
  assert(ask(p, {kBrake, kGear}, t, req) && req.id == kPhysical);
  // Stopped with a request in flight: nothing more, its reply ignored.
  p.stop();
  assert(!p.busy() && !p.active() && p.joinDue(t) == 3);
  assert(!p.onFrame(brakeGear(1, 1), t + 2));
  assert(!ask(p, {kBrake}, t + 25, req));
  // Started again: everything asked for alone first.
  p.start(kPhysical, 0x7DF, t);
  for (size_t i = 0; i < 3; i++) assert(p.channel(i).state == ChannelState::Unknown && !p.inRotation(i));
  assert(p.joinDue(t) == kBrake && ask(p, {kBrake}, t, req) && req.id == 0x7DF);
}

// A DID with every 0 isn't scheduled: off, never asked.
static void testNotScheduled() {
  uds::DidDecoder d[3] = {kDecoders[0], kDecoders[1], kDecoders[2]};
  d[kGear].every = 0;
  Poller p(d, 3, kConfig);
  p.start(kPhysical, 0x7DF, 0);
  assert(p.channel(kGear).state == ChannelState::Off && p.channel(kGear).every == 0);
  TxFrame req;
  assert(ask(p, {kBrake}, 0, req) && p.onFrame(one(0x58B7, 1), 10));
  assert(p.joinDue(20) == kOil);
  assert(!ask(p, {kGear}, 20, req));
}

// The obd2 profile: no DIDs, nothing ever sent.
static void testNoDids() {
  DidPoller<1> p(nullptr, 0, kConfig);
  p.start(kPhysical, 0x7DF, 0);
  TxFrame req;
  const uint8_t idx[] = {0};
  assert(!p.active() && p.joinDue(0) == 0 && !p.sendDids(idx, 1, 0, req));
  assert(p.stats().requests == 0 && p.channelCount() == 0);
}

int main() {
  testJoinThenPairs();
  testOnlyInRotation();
  testJoinRetry();
  testTimeoutAndFallBack();
  testPairFailuresCountInRow();
  testRefused();
  testLeftOutAndSilent();
  testOtherTraffic();
  testSendIdStop();
  testNotScheduled();
  testNoDids();
  printf("didpoller: all tests passed\n");
  return 0;
}
