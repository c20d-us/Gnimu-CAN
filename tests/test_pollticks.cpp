// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

// The one schedule's ticks (core/PollTicks.h): Mode 0x01 and 0x22 requests
// in one rotation, slowest first, a DID waiting to join asked for alone
// last, at most maxPerTick a tick, one request in flight between the two
// pollers, and a tick that comes before the last one's requests have gone:
// late, its requests dropped, their channels' turns skipped.
// A silent channel, one PID per request, rests between its retries.

#include <assert.h>
#include <stdio.h>

#include "../code/GnimuOBD/src/core/PollTicks.h"

using namespace gnimu;
using F = gnimu_frame::v1::Field;

// RPM every tick (20 ms), Throttle every 2.
static const PollChannelConfig kPids[] = {{0x0C, 20, 2}, {0x11, 40, 1}};
static const PollerConfig kObd = {50, 9, 3, 5000, 3, 6, 3};
// One PID per request, always.
static const PollerConfig kObdSingle = {50, 9, 3, 5000, 3, 1, 3};
// PID 00 bitmap: 0C and 11, and no bitmap after it.
static const uint32_t kSupport = (1u << (32 - 0x0C)) | (1u << (32 - 0x11));
// Gear and oil every 2 ticks, brake every 4.
static const uds::DidDecoder kDids[] = {
    {.field = F::Gear, .did = 0x5881, .bytes = 1, .every = 2},
    {.field = F::OilPressure, .did = 0x586F, .bytes = 1, .every = 2},
    {.field = F::BrakePressure, .did = 0x58B7, .bytes = 1, .every = 4},
};
static const DidPollerConfig kDid = {50, 5000, 3, 3};

static CanFrame frameOf(const uint8_t* d, size_t n) {
  CanFrame f = {};
  f.id = 0x7E8;
  f.len = 8;
  for (size_t i = 0; i < 8; i++) f.data[i] = i < n ? d[i] : 0x55;
  return f;
}

static bool isDid(const CanFrame& req) { return req.data[1] == 0x22; }
static size_t count(const CanFrame& req) { return isDid(req) ? (req.data[0] - 1u) / 2 : req.data[0] - 1u; }

// The ECU's reply to `req`, in one frame (every value 1 byte, RPM 2): Mode
// 0x01 to the PIDs, 0x22 to the DIDs.
static CanFrame answer(const CanFrame& req) {
  uint8_t d[8] = {};
  size_t n = 1;
  d[n++] = static_cast<uint8_t>(req.data[1] + 0x40);
  for (size_t i = 0; i < count(req); i++) {
    if (isDid(req)) {
      d[n++] = req.data[2 + 2 * i];
      d[n++] = req.data[3 + 2 * i];
      d[n++] = 7;
    } else {
      d[n++] = req.data[2 + i];
      d[n++] = 0x10;
      if (req.data[2 + i] == 0x0C) d[n++] = 0x20;
    }
  }
  d[0] = static_cast<uint8_t>(n - 1);
  return frameOf(d, n);
}

struct Rig {
  ObdPoller<2> obd;
  DidPoller<3> did{kDids, 3, kDid};
  PollTicks<2, 3> ticks;
  uint32_t now = 0;
  explicit Rig(uint8_t maxPerTick = 2, const PollerConfig& oc = kObd)
      : obd(kPids, oc), ticks(obd, did, {20, 6, 2, maxPerTick}) {
    // The first PID alone, answered: support known, ready for the schedule.
    obd.start(0x7E0, kSupport, 0);
    TxFrame req;
    assert(obd.next(0, req) && !isDid(req));
    obd.onFrame(answer(req), 5);
    assert(obd.ready());
    did.start(0x7E0, 0x7DF, 20);
    ticks.start();
    assert(obd.scheduled() && !obd.ready());
    now = 20;
  }
  void deliver(const CanFrame& req, uint32_t t) {
    const CanFrame r = answer(req);
    if (isDid(req)) {
      assert(did.onFrame(r, t));
    } else {
      assert(obd.onFrame(r, t));
    }
  }
  // A tick, every request it sends answered at once. Returns how many went.
  size_t tickAnswered(CanFrame* sent = nullptr) {
    ticks.tick(now);
    TxFrame req;
    size_t n = 0;
    while (ticks.next(now + 1, req)) {
      if (sent) sent[n] = req;
      n++;
      deliver(req, now + 2);
    }
    now += 20;
    return n;
  }
};

// Each DID asked for alone first, after the tick's other requests, one a
// tick while there's room; then the DIDs in pairs.
static void testJoinThenPairs() {
  Rig r;
  CanFrame sent[4];
  // Tick 0: Mode 0x01, then gear asked for alone.
  assert(r.tickAnswered(sent) == 2);
  assert(!isDid(sent[0]) && isDid(sent[1]) && count(sent[1]) == 1 && sent[1].data[2] == 0x58);
  assert(r.did.inRotation(0) && !r.did.inRotation(1));
  // Oil, then brake, join on the next ticks with room.
  for (int k = 0; k < 6; k++) r.tickAnswered();
  for (size_t j = 0; j < 3; j++) assert(r.did.inRotation(j));
  // From here, gear and oil in one request on their ticks.
  bool paired = false;
  for (int k = 0; k < 8; k++) {
    const size_t n = r.tickAnswered(sent);
    assert(n <= 2);
    for (size_t i = 0; i < n; i++)
      if (isDid(sent[i]) && count(sent[i]) == 2) paired = true;
  }
  assert(paired && r.ticks.stats().late == 0 && r.ticks.stats().dropped == 0);
  assert(r.ticks.stats().busiest <= 2);
  assert(r.ticks.every(RequestKind::Did, 2) == 4 && r.ticks.every(RequestKind::Mode01, 1) == 2);
}

// The slowest channel's request first: the DIDs (every 2 and 4) before
// Mode 0x01 (RPM every tick), so a full tick drops the fast ones.
static void testSlowestFirst() {
  Rig r;
  for (int k = 0; k < 8; k++) r.tickAnswered();  // the DIDs joined
  CanFrame sent[4];
  for (int k = 0; k < 8; k++) {
    const size_t n = r.tickAnswered(sent);
    if (n == 2) assert(isDid(sent[0]) && !isDid(sent[1]));
  }
}

// One request in flight between them: the tick's next waits for the reply.
// A tick that comes first drops what's left: late, and the channels in the
// dropped requests skip a turn.
static void testLateAndDropped() {
  Rig r;
  for (int k = 0; k < 8; k++) r.tickAnswered();
  // Find a tick with two requests; answer neither in time.
  TxFrame req;
  for (int k = 0; k < 8; k++) {
    r.ticks.tick(r.now);
    assert(r.ticks.next(r.now + 1, req));
    if (!isDid(req)) {  // RPM alone: answered, the tick has nothing else
      r.deliver(req, r.now + 2);
      assert(!r.ticks.next(r.now + 3, req));
      r.now += 20;
      continue;
    }
    // The DIDs went first; Mode 0x01 waits for their reply.
    TxFrame other;
    assert(r.did.busy() && !r.ticks.next(r.now + 10, other));
    r.did.checkTimeout(r.now + 50);  // unanswered past the next tick
    r.now += 20;
    r.ticks.tick(r.now);
    const TickStats& s = r.ticks.stats();
    assert(s.late == 1 && s.dropped == 1);
    assert(r.ticks.skipped(RequestKind::Mode01, 0) == 1);  // RPM was in it
    assert(r.ticks.skipped(RequestKind::Did, 0) == 0);     // gear went
    // C clears the counts; the schedule carries on.
    r.ticks.clearStats();
    assert(r.ticks.stats().late == 0 && r.ticks.stats().dropped == 0 && r.ticks.stats().ticks == 0);
    assert(r.ticks.skipped(RequestKind::Mode01, 0) == 0 && r.ticks.started());
    return;
  }
  assert(false);
}

// At most maxPerTick a tick: the rest are dropped at the next tick, and a
// DID waiting to join waits, not counted.
static void testMaxPerTick() {
  Rig r(1);
  CanFrame sent[4];
  // Tick 0: Mode 0x01 only; gear's join doesn't fit, and isn't dropped.
  assert(r.tickAnswered(sent) == 1 && !isDid(sent[0]));
  assert(!r.did.inRotation(0) && r.ticks.stats().dropped == 0);
  // No DID ever joins while each tick is full.
  for (int k = 0; k < 10; k++) assert(r.tickAnswered() == 1);
  assert(r.did.stats().requests == 0 && r.ticks.stats().late == 0);
}

// One PID per request, a channel that stops answering is asked only every
// 5 s (silentRetryMs), not every turn, each costing a timeout; the others
// keep theirs.
static void testSilentRests() {
  Rig r(2, kObdSingle);
  assert(!r.obd.bundling());
  uint32_t silentAt = 0, throttleAfter = 0;
  const uint32_t rpmBefore = r.obd.channel(0).replies;
  TxFrame req;
  while (r.now < 15000) {
    r.ticks.tick(r.now);
    bool timedOut = false;
    while (!timedOut && r.ticks.next(r.now + 1, req)) {
      if (!isDid(req) && req.data[2] == 0x11) {  // Throttle: never answered
        if (silentAt) throttleAfter++;
        r.obd.checkTimeout(r.now + 51);
        timedOut = true;
      } else {
        r.deliver(req, r.now + 2);
      }
    }
    if (!silentAt && r.obd.channel(1).state == ChannelState::Silent) silentAt = r.now;
    r.now += timedOut ? 60 : 20;
  }
  // Silent after 3 timeouts; then asked about every 5 s, twice by 15 s.
  assert(silentAt > 0 && silentAt < 500);
  assert(throttleAfter >= 2 && throttleAfter <= 3);
  assert(r.obd.channel(0).replies - rpmBefore > 500);
}

// Stopped, nothing goes; started again, from the first tick.
static void testStop() {
  Rig r;
  r.ticks.stop();
  r.ticks.tick(r.now);
  TxFrame req;
  assert(!r.ticks.started() && !r.ticks.next(r.now, req));
  r.ticks.start();
  assert(r.tickAnswered() > 0 && r.ticks.stats().ticks == 1);
}

int main() {
  testJoinThenPairs();
  testSlowestFirst();
  testLateAndDropped();
  testMaxPerTick();
  testStop();
  testSilentRests();
  printf("pollticks: all tests passed\n");
  return 0;
}
