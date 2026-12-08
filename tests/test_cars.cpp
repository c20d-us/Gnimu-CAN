// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

// The generic profile (obd2) against every car model (CarModels.h): finds
// the ECU, has valid values within a few seconds, never asks a busy ECU,
// never goes over the request cap, never reports a value the car didn't
// send.

#include "CarModels.h"

using namespace gnimu;
using namespace gnimu::fake;

namespace {

// The M2: requests to 0x7E0 go unanswered, so it switches to 0x7DF and
// polls everything but 0x77 there, several PIDs per request.
void testM2() {
  Run r(m2());
  r.car.run(r.bus, r.summary, 30000);
  expectSafe(r, "M2");
  assert(r.car.stats.found == 1 && r.car.stats.lost == 0);
  assert(r.summary.responseId == 0x7E8 && r.summary.requestId == 0x7DF);
  assert(r.car.logged("asking everyone (0x7DF) instead"));
  assert(r.summary.bundles.active && !r.summary.bundles.fellBack);
  expectFreshWithin(r, 3000, {0x77});
  // Mode 0x01 only: 0x22 is the bmw-f87 profile's, and none is bound.
  assert(r.car.stats.didRequests == 0);
  assert(r.car.logged("OBD: VIN WBS2U7C00TEST0001"));
  assert(r.car.logged("Vehicle profile: obd2 (no profile bound)"));
  assert(strcmp(r.summary.vin, kM2Vin) == 0 && r.summary.profileReason == SessionReason::Unbound);
}

// The Santa Cruz: both ECUs answer discovery, the transmission first; the
// engine is chosen and polled at its own address, coolant from 0x67.
void testSantaCruz() {
  Run r(santaCruz());
  r.car.run(r.bus, r.summary, 30000);
  expectSafe(r, "Santa Cruz");
  assert(r.car.stats.found == 1 && r.car.stats.lost == 0);
  assert(r.summary.responseId == 0x7E8 && r.summary.requestId == 0x7E0);
  assert(r.summary.answeredEcus == 0x03);
  assert(r.summary.bundles.active && !r.summary.bundles.fellBack);
  expectFreshWithin(r, 3000, {0x5C, 0x77});
  assert(r.car.logged("OBD: PID 67 Coolant supported"));
  // Both answer the VIN request; only the engine's reply is taken, and only
  // the engine gets flow control (expectSafe: none stray).
  assert(strcmp(r.summary.vin, kSantaCruzVin) == 0);
}

// The Santa Cruz switching off as on 2026-11-27: the engine stops, the ECU
// stops answering multi-PID requests, then everything. The one PID asked
// alone (RPM) reads 0, so multi-PID stays; then the car is lost.
void testSantaCruzSwitchOff() {
  Run r(santaCruz(20000, 25000, 27000));
  r.car.run(r.bus, r.summary, 35000);
  expectSafe(r, "Santa Cruz switch-off");
  assert(r.car.logged("with the engine stopped (0 rpm) - keeping them"));
  assert(!r.summary.bundles.fellBack);
  assert(r.car.stats.lost == 1 && !r.summary.ecuFound);
  // Nothing fresh once it's lost.
  for (size_t i = 0; i < VehicleLink::kChannels; i++) assert(!r.summary.channels[i].fresh);
}

// Replies of 35-45 ms: longer than the tick, within the timeout. On obd2's
// 50 ms tick they fit, so this runs on a 25 ms tick, where they don't: ticks
// run late and drop requests, whose channels are carried to the next tick.
// Slower values, but every channel fresh (barometric pressure too, so
// boost), and nothing asked while the ECU is still answering.
void testSlowEcu() {
  Run r(slowEcu());
  r.link.setTick(25);
  r.car.run(r.bus, r.summary, 30000);
  expectSafe(r, "slow ECU");
  assert(r.car.stats.found == 1 && r.car.stats.lost == 0);
  const TickStats& t = r.summary.ticks;
  printf("  slow ECU on 25 ms: ticks %u, late %u, dropped %u\n", static_cast<unsigned>(t.ticks),
         static_cast<unsigned>(t.late), static_cast<unsigned>(t.dropped));
  assert(t.late > 0 && t.dropped > 0);
  expectFreshWithin(r, 5000, {});
}

// Flow control never arrives, so no reply of several frames does: multi-PID
// fails, one PID alone fits a frame and is answered, the engine is running:
// one PID per request.
void testDropsFlowControl() {
  Run r(dropsFlowControl());
  r.car.run(r.bus, r.summary, 30000);
  expectSafe(r, "drops flow control");
  assert(r.car.stats.found == 1 && r.car.stats.lost == 0);
  expectFreshWithin(r, 5000, {});
}

// An ECU that ignores requests for several PIDs: one PID per request.
void testOnePidOnly() {
  Run r(onePidOnly());
  r.car.run(r.bus, r.summary, 30000);
  expectSafe(r, "one PID only");
  assert(r.car.stats.found == 1 && r.car.stats.lost == 0);
  assert(r.summary.bundles.fellBack);
  expectFreshWithin(r, 5000, {});
}

// The same, answering within 2-4 ms: only the schedule and the request cap
// hold the link back. On obd2's 50 ms tick, one PID per request asks for
// about 85 a second, within the cap's 5 a tick (100 a second), so every
// channel keeps its rate and no tick is late.
void testQuickOnePidOnly() {
  Run r(quickOnePidOnly());
  r.car.run(r.bus, r.summary, 30000);
  expectSafe(r, "quick, one PID only");
  assert(r.summary.bundles.fellBack);
  const uint32_t tick = r.link.tickMs();
  const uint32_t perSecond = config::maxRequestsPerTick(tick) * 1000 / tick;
  printf("quick, one PID only: max %lu a second, ticks %lu, late %lu\n",
         static_cast<unsigned long>(r.car.stats.maxPerSecond), static_cast<unsigned long>(r.summary.ticks.ticks),
         static_cast<unsigned long>(r.summary.ticks.late));
  assert(r.car.stats.maxPerSecond <= perSecond + 1 && r.summary.ticks.late * 20 < r.summary.ticks.ticks);
  expectFreshWithin(r, 5000, {});
}

// The transmission answers discovery first and supports a polled PID
// (speed); the engine is still the one chosen.
void testTransmissionFirst() {
  Run r(transmissionFirst());
  r.car.run(r.bus, r.summary, 20000);
  expectSafe(r, "transmission first");
  assert(r.summary.responseId == 0x7E8 && r.summary.answeredEcus == 0x03);
  expectFreshWithin(r, 3000, {});
}

// The plain engine, and one that answers "busy": neither ever sees a
// request while it is answering (expectSafe), so the busy answer never comes.
void testPlainAndBusy() {
  Run plain({plainEngine()});
  plain.car.run(plain.bus, plain.summary, 20000);
  expectSafe(plain, "plain");
  assert(plain.summary.requestId == 0x7E0 && plain.summary.bundles.active);
  expectFreshWithin(plain, 3000, {});
  Run busy(busyAnswers());
  busy.car.run(busy.bus, busy.summary, 20000);
  expectSafe(busy, "busy answers");
  expectFreshWithin(busy, 3000, {});
}

// Switched on late, off, and on again: found each time, nothing fresh while
// it's away.
void testOffAndOn() {
  std::vector<EcuModel> ecus = {plainEngine()};
  ecus[0].onAtMs = 5000;
  ecus[0].offAtMs = 15000;
  Run r(ecus);
  r.car.run(r.bus, r.summary, 14000);
  assert(r.car.stats.found == 1 && r.summary.ecuFound);
  r.car.run(r.bus, r.summary, 20000);
  assert(r.car.stats.lost == 1 && !r.summary.ecuFound);
  for (size_t i = 0; i < VehicleLink::kChannels; i++) assert(!r.summary.channels[i].fresh);
  expectSafe(r, "off and on");
}

// A car whose ECU stays quiet for 5 minutes (the ignition on, the engine
// not yet started): discovery asks every 5 s, and logs the first round,
// then one a minute, not 60 lines that push older events out of the log.
void testQuietEcuLogsOnceAMinute() {
  // The bus has traffic from the start (another module, answering nothing);
  // the engine ECU answers from 300 s.
  EcuModel other;
  other.index = 1;
  other.physical = other.functional = false;
  std::vector<EcuModel> ecus = {plainEngine(), other};
  ecus[0].onAtMs = 300000;
  Run r(ecus);
  r.car.run(r.bus, r.summary, 310000);
  size_t lines = 0;
  for (const std::string& l : r.car.lines)
    if (l.find("OBD: no ECU answered") != std::string::npos) lines++;
  printf("  quiet ECU for 300 s: %zu 'no ECU answered' lines\n", lines);
  assert(lines >= 5 && lines <= 7);
  assert(r.car.stats.found == 1 && r.summary.ecuFound);
  expectSafe(r, "quiet ECU");
}

// A gatewayed OBD port: silent until a scan tool asks. With no traffic at
// either rate, ObdBus probes at 500 kbit/s; the car answers, which confirms
// the rate, and discovery and polling go on as usual.
void testGatewayProbe() {
  Run r(m2());
  r.car.chatters = false;
  r.car.run(r.bus, r.summary, 30000);
  assert(r.car.stats.probes == 1 && r.car.stats.found == 1 && r.summary.ecuFound);
  bool answered = false;
  for (const std::string& l : r.car.lines)
    if (l.find("gateway probe 1 at 500 kbit/s: an ECU answered") != std::string::npos) answered = true;
  assert(answered);
  expectSafe(r, "gateway probe");
  expectFreshWithin(r, 3000, {0x77});
}

// A silent bus nobody answers (the car off, or not a car): a probe every
// kProbeIntervalMs, none acknowledged, nothing else sent.
void testProbeUnanswered() {
  std::vector<EcuModel> ecus = {plainEngine()};
  ecus[0].onAtMs = kNever;
  Run r(ecus);
  r.car.chatters = false;
  r.car.run(r.bus, r.summary, 30000);
  assert(r.car.stats.probes >= 4 && r.car.stats.probes <= 6);
  assert(r.bus.summary().probes == r.car.stats.probes && r.bus.summary().lastProbe == ProbeResult::NoAck);
  assert(r.car.stats.found == 0 && r.car.sent().empty());  // nothing acknowledged
  expectBusSafe(r.car, "probe unanswered");
}

// On USB alone the controller never starts; when 12V arrives, the car is
// found; when it goes, the vehicle is lost and CAN stops.
void testSupply() {
  Run r({plainEngine()});
  r.car.hasSupply = false;
  r.car.run(r.bus, r.summary, 10000);
  assert(r.car.sent().empty() && r.car.stats.found == 0 && r.bus.summary().noSupply);
  r.car.hasSupply = true;
  r.car.run(r.bus, r.summary, 20000);
  assert(r.car.stats.found == 1 && r.summary.ecuFound && !r.bus.summary().noSupply);
  r.car.hasSupply = false;
  const size_t sent = r.car.sent().size();
  r.car.run(r.bus, r.summary, 25000);
  assert(r.car.stats.lost == 1 && !r.summary.ecuFound && r.car.sent().size() == sent);
  expectBusSafe(r.car, "supply");
}

}  // namespace

int main() {
  testM2();
  testSantaCruz();
  testSantaCruzSwitchOff();
  testSlowEcu();
  testDropsFlowControl();
  testOnePidOnly();
  testQuickOnePidOnly();
  testTransmissionFirst();
  testPlainAndBusy();
  testOffAndOn();
  testQuietEcuLogsOnceAMinute();
  testGatewayProbe();
  testProbeUnanswered();
  testSupply();
  printf("cars (obd2): all tests passed\n");
  return 0;
}
