// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

// The OBD-II request/reply codec and the gateway probe's policy.

#include <assert.h>
#include <stdio.h>

#include "../code/GnimuOBD/src/core/Obd2.h"
#include "../code/GnimuOBD/src/core/ProbePolicy.h"
#include "../code/GnimuOBD/src/core/RepeatLog.h"

using namespace gnimu;

static CanFrame frame(uint32_t id, uint8_t len, const uint8_t (&d)[8]) {
  CanFrame f = {id, false, len, {}};
  for (int i = 0; i < 8; i++) f.data[i] = d[i];
  return f;
}

static void testRequestIsPaddedSingleFrame() {
  const CanFrame f = obd2::mode01Request(0x0C);
  assert(f.id == 0x7DF && !f.extended && f.len == 8);
  const uint8_t want[8] = {0x02, 0x01, 0x0C, 0x55, 0x55, 0x55, 0x55, 0x55};
  for (int i = 0; i < 8; i++) assert(f.data[i] == want[i]);
  assert(obd2::mode01Request(0x11, 0x7E0).id == 0x7E0);
}

static void testParsesRpmReply() {
  // Engine ECU, RPM: 4 bytes of payload after the PCI (41 0C A B).
  const CanFrame f = frame(0x7E8, 8, {0x04, 0x41, 0x0C, 0x1A, 0xF8, 0x55, 0x55, 0x55});
  obd2::Mode01Reply r;
  assert(obd2::parseMode01Reply(f, 0x0C, r));
  assert(r.ecu == 0 && r.pid == 0x0C && r.len == 2 && r.data[0] == 0x1A && r.data[1] == 0xF8);
  assert(r.data[2] == 0 && r.data[3] == 0);  // only the valid bytes are copied
}

static void testParsesSecondEcu() {
  const CanFrame f = frame(0x7E9, 8, {0x06, 0x41, 0x00, 0xBE, 0x1F, 0xA8, 0x13, 0x55});
  obd2::Mode01Reply r;
  assert(obd2::parseMode01Reply(f, 0x00, r));
  assert(r.ecu == 1 && r.len == 4);
}

static void testRejectsOtherFrames() {
  obd2::Mode01Reply r;
  // Not a response ID.
  assert(!obd2::parseMode01Reply(frame(0x7DF, 8, {0x04, 0x41, 0x0C, 1, 2, 0, 0, 0}), 0x0C, r));
  assert(!obd2::parseMode01Reply(frame(0x7F0, 8, {0x04, 0x41, 0x0C, 1, 2, 0, 0, 0}), 0x0C, r));
  // Another PID.
  assert(!obd2::parseMode01Reply(frame(0x7E8, 8, {0x04, 0x41, 0x0D, 1, 2, 0, 0, 0}), 0x0C, r));
  // A negative response (7F 01 12).
  assert(!obd2::parseMode01Reply(frame(0x7E8, 8, {0x03, 0x7F, 0x01, 0x12, 0, 0, 0, 0}), 0x0C, r));
  // A first frame of a multi-frame reply (PCI 1x).
  assert(!obd2::parseMode01Reply(frame(0x7E8, 8, {0x10, 0x14, 0x49, 0x02, 0, 0, 0, 0}), 0x0C, r));
  // A payload length longer than the frame.
  assert(!obd2::parseMode01Reply(frame(0x7E8, 4, {0x06, 0x41, 0x0C, 1, 0, 0, 0, 0}), 0x0C, r));
  // An extended (29-bit) frame.
  CanFrame ext = frame(0x7E8, 8, {0x04, 0x41, 0x0C, 1, 2, 0, 0, 0});
  ext.extended = true;
  assert(!obd2::parseMode01Reply(ext, 0x0C, r));
}

static ProbePolicy policy() { return ProbePolicy({5000}); }

// A probe only on a silent bus: with traffic there's no need.
static void testProbeNeedsASilentBus() {
  ProbePolicy p = policy();
  assert(p.due(true, 0));
  assert(!p.due(false, 0));
}

// One probe every 5 s for as long as the bus is silent, with no cap.
static void testProbesKeepComingEveryInterval() {
  ProbePolicy p = policy();
  uint32_t now = 3000;
  for (uint32_t i = 0; i < 100; i++) {
    assert(p.due(true, now));
    p.record(ProbeResult::NoAck, now);
    assert(p.attempts() == i + 1);
    assert(!p.due(true, now + 4999));  // waiting out the interval
    now += 5000;
  }
  assert(p.due(true, now));
  assert(p.last() == ProbeResult::NoAck);
  p.reset();  // a vehicle found
  assert(p.attempts() == 0 && p.last() == ProbeResult::None);
  assert(p.due(true, now + 1));  // lost again: no wait for the first
}

// A result every 5 s, the same each time: logged the first time, then
// every 12th in a row; a change at once; after a reset, at once again.
static void testRepeatLog() {
  RepeatLog log(12);
  uint32_t logged = 0;
  for (uint32_t i = 0; i < 300; i++) logged += log.see(2) ? 1 : 0;  // 300 probes, 25 minutes
  assert(logged == 1 + 300 / 12 && log.inRow() == 300);
  assert(log.see(3) && log.inRow() == 1);  // a change
  assert(!log.see(3));
  log.reset();
  assert(log.see(3));  // something happened in between
  RepeatLog every(0);  // 0 taken as 1: every line
  assert(every.see(1) && every.see(1));
}

int main() {
  testRequestIsPaddedSingleFrame();
  testParsesRpmReply();
  testParsesSecondEcu();
  testRejectsOtherFrames();
  testProbeNeedsASilentBus();
  testProbesKeepComingEveryInterval();
  testRepeatLog();
  printf("test_can: ok\n");
  return 0;
}
