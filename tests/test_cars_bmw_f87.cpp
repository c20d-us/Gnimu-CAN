// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

// Bound profiles: bmw-f87 on its own car, the M2, and on cars it isn't for;
// the binding only on an exact VIN match; and every profile on every car
// model.

#include "CarModels.h"

using namespace gnimu;
using namespace gnimu::fake;

namespace {

size_t didIndex(uint16_t did) {
  for (size_t i = 0; i < vehicle::kBmwF87.dids.count; i++)
    if (vehicle::kBmwF87.dids[i].did == did) return i;
  assert(false);
  return 0;
}

// The M2, bound to bmw-f87: Mode 0x01 through 0x7DF as with obd2, then each
// DID alone, then two to a request on the one schedule.
void testM2() {
  Run r(m2(), bind("bmw-f87", kM2Vin));
  r.car.run(r.link, r.summary, 30000);
  expectSafe(r, "M2, bmw-f87");
  assert(r.car.stats.found == 1 && r.car.stats.lost == 0);
  assert(r.car.logged("Vehicle profile: bmw-f87 (VIN matches)"));
  assert(r.summary.profileReason == SessionReason::Match && strcmp(r.summary.profile, "bmw-f87") == 0);
  assert(r.summary.requestId == 0x7DF && r.summary.bundles.active && !r.summary.bundles.fellBack);
  expectFreshWithin(r, 3000, {0x77});
  assert(r.car.logged("UDS: 0x22 polling via 0x7DF"));
  assert(r.car.logged("UDS: DID 5881 Gear answered - polling"));
  assert(r.car.logged("UDS: DID 586F Oil press answered - polling"));
  assert(r.summary.didActive && r.summary.didCount == vehicle::kBmwF87.dids.count);
  for (size_t i = 0; i < r.summary.didCount; i++) {
    assert(r.summary.dids[i].fresh && r.car.didFreshAt(i) - r.car.stats.foundAtMs < 3000);
  }
  const DidStats& d = r.summary.didStats;
  // A 40 ms tick: RPM, pedal, throttle and boost every tick, two to a
  // request, gear and oil pressure every other, so 2-3 0x22 requests a tick
  // (about 62 a second) and the slow Mode 0x01 channels beside them. A tick
  // with a slow Mode 0x01 reply (a fifth of them, up to 22 ms) now and then
  // doesn't finish: about 1 in 70 late in the model.
  const TickStats& t = r.summary.ticks;
  printf("M2: 0x22 %lu requests, Mode 0x01 %lu (%lu PIDs), ticks %lu, late %lu, dropped %lu, busiest %lu, "
         "max %lu a second\n",
         static_cast<unsigned long>(d.requests), static_cast<unsigned long>(r.summary.bundles.requests),
         static_cast<unsigned long>(r.summary.bundles.pidsAsked), static_cast<unsigned long>(t.ticks),
         static_cast<unsigned long>(t.late), static_cast<unsigned long>(t.dropped),
         static_cast<unsigned long>(t.busiest), static_cast<unsigned long>(r.car.stats.maxPerSecond));
  assert(d.requests > 1500 && t.ticks > 650 && t.late * 30 < t.ticks && t.dropped == t.late);
  const uint32_t tick = r.link.tickMs();
  assert(tick == vehicle::kBmwF87.tickMs && r.summary.tickMs == tick);
  assert(t.busiest <= config::maxRequestsPerTick(tick));
  assert(r.car.stats.maxPerSecond <= config::maxRequestsPerTick(tick) * 1000 / tick);
  assert(d.timeouts == 0 && d.malformed == 0 && d.refused == 0);
  // RPM, pedal, throttle and boost come over 0x22, not Mode 0x01; engine
  // speed for the link's own use comes from 4807.
  assert(r.link.table().rpm == VehicleLink::kChannels);
  float rpm = 0;
  assert(r.link.rpmFresh(rpm) && rpm >= 800.0f && rpm <= 6000.0f);
  for (size_t i = 0; i < r.summary.channelCount; i++) {
    const uint8_t pid = r.summary.channels[i].pid;
    assert(pid != 0x0C && pid != 0x11 && pid != 0x49 && pid != 0x0B);
  }
  // Boost and oil pressure: absolute, minus barometric pressure (101 kPa).
  // expectSafe has checked every fresh value against what the car sent.
  const DidChannelView& boost = r.summary.dids[didIndex(0x4205)];
  assert(boost.fresh && boost.value > -2.0f && boost.value < 120.0f);
  // Reverse (7) reads -1.
  const size_t gear = didIndex(0x5881);
  Run reverse(m2(), bind("bmw-f87", kM2Vin));
  reverse.car.run(reverse.link, reverse.summary, 9500);  // 8-10 s: the model's reverse
  assert(reverse.summary.dids[gear].fresh && reverse.summary.dids[gear].value == -1.0f);
}

// bmw-f87 bound to a car it isn't for (PROFILE's maker check aside),
// answering quickly: the DIDs are refused (0x31), each logged as refused
// and never asked again; Mode 0x01 carries on, asking everyone (0x7DF) from
// the start as the profile's ECU entry says.
void testOnOtherCar() {
  Run r({plainEngine()}, bind("bmw-f87", kPlainVin));
  r.car.run(r.link, r.summary, 30000);
  expectSafe(r, "plain engine, bmw-f87");
  assert(r.car.stats.found == 1 && r.car.stats.lost == 0);
  assert(r.summary.requestId == 0x7DF && r.summary.bundles.active);
  expectFreshWithin(r, 3000, {});
  assert(r.car.logged("UDS: DID 5881 Gear refused by the ECU - not polled"));
  assert(r.car.logged("UDS: DID 586F Oil press refused by the ECU - not polled"));
  for (size_t i = 0; i < r.summary.didCount; i++) assert(!r.summary.dids[i].fresh);
  // Each asked alone once, refused, and left alone.
  assert(r.summary.didStats.refused == 6 && r.car.stats.didRequests == 6);
}

// bmw-f87 bound to the Santa Cruz: each DID asked for alone (before build
// step 3, its replies of several frames left no time, and no 0x22 request
// was ever sent). The Santa Cruz refuses each DID, and
// the rest of Mode 0x01 carries on.
void testOnSantaCruz() {
  Run r(santaCruz(), bind("bmw-f87", kSantaCruzVin));
  r.car.run(r.link, r.summary, 30000);
  expectSafe(r, "Santa Cruz, bmw-f87");
  assert(r.car.stats.found == 1 && r.car.stats.lost == 0 && r.summary.bundles.active);
  assert(strcmp(r.summary.profile, "bmw-f87") == 0);
  expectFreshWithin(r, 3000, {0x5C, 0x77});
  assert(r.summary.didStats.refused == 6 && r.car.stats.didRequests == 6);
}

// Vehicle activity on the M2, where RPM comes over 0x22 (4807): running,
// then, once the engine stops, the ignition on, by RPM, not the supply
// voltage. (The multi-PID fall back's check reads RPM the same way.)
void testActivityFromDidRpm() {
  Run r(m2(15000), bind("bmw-f87", kM2Vin));
  r.car.run(r.link, r.summary, 14000);
  expectSafe(r, "M2, engine running");
  assert(r.car.logged("Polling: a tick every 40 ms") && r.summary.bundles.active);
  float rpm = 0;
  bool fresh = r.link.rpmFresh(rpm);
  assert(vehicleActivity(fresh, rpm, config::kEngineRunningMinRpm, SupplyLevel::Parked) ==
         VehicleActivity::EngineRunning);
  r.car.run(r.link, r.summary, 16000);
  expectSafe(r, "M2, engine stopped");
  fresh = r.link.rpmFresh(rpm);
  assert(fresh && rpm == 0.0f);
  assert(vehicleActivity(fresh, rpm, config::kEngineRunningMinRpm, SupplyLevel::EngineRunning) ==
         VehicleActivity::IgnitionOn);
}

// Bound to the M2, in another car: obd2, and no 0x22 request at all.
void testOtherVin() {
  Run r({plainEngine()}, bind("bmw-f87", kM2Vin));
  r.car.run(r.link, r.summary, 20000);
  expectSafe(r, "plain engine, bound to the M2");
  assert(r.car.logged("Vehicle profile: obd2 (VIN differs, bound to bmw-f87)"));
  assert(r.summary.profileReason == SessionReason::OtherVin && strcmp(r.summary.profile, "obd2") == 0);
  assert(strcmp(r.summary.bound, "bmw-f87") == 0);
  assert(r.summary.didCount == 0 && r.car.stats.didRequests == 0);
  expectFreshWithin(r, 3000, {});
}

// Bound to the M2, in an M2 that gives no VIN: obd2, since it can't be told
// from any other car; asked 3 times (kVinAttempts), so found 900 ms later
// than with one.
void testNoVin() {
  std::vector<EcuModel> ecus = m2();
  ecus[0].vin = "";
  Run r(ecus, bind("bmw-f87", kM2Vin));
  r.car.run(r.link, r.summary, 20000);
  expectSafe(r, "M2 without a VIN");
  assert(r.car.logged("OBD: no VIN from 0x7E8 (asked 3 times)"));
  assert(r.car.stats.vinRequests == config::kVinAttempts);
  assert(r.car.logged("Vehicle profile: obd2 (no VIN from the car, bound to bmw-f87)"));
  assert(r.summary.profileReason == SessionReason::NoVin && r.summary.vin[0] == '\0');
  assert(r.car.stats.didRequests == 0);
  expectFreshWithin(r, 3000, {0x77});
}

// Bound to the M2, and its first VIN reply lost: asked again, and the
// session still runs bmw-f87, not obd2 for the whole drive.
void testVinLostOnce() {
  std::vector<EcuModel> ecus = m2();
  ecus[0].vinIgnored = 1;
  Run r(ecus, bind("bmw-f87", kM2Vin));
  r.car.run(r.link, r.summary, 20000);
  expectSafe(r, "M2, first VIN reply lost");
  assert(r.car.stats.vinRequests == 2);
  assert(r.summary.profileReason == SessionReason::Match);
  assert(r.car.logged("Vehicle profile: bmw-f87 (VIN matches)"));
  assert(r.car.stats.didRequests > 0);
}

// Every profile bound to every car model: whatever a profile asks for, no
// car is ever asked while busy, over the cap, or for too much, and nothing
// is reported the car didn't send (expectSafe).
void testEveryProfileOnEveryCar() {
  const std::vector<std::pair<const char*, std::vector<EcuModel>>> cars = {
      {"plain", {plainEngine()}},         {"M2", m2()},
      {"Santa Cruz", santaCruz()},        {"slow ECU", slowEcu()},
      {"drops flow control", dropsFlowControl()}, {"one PID only", onePidOnly()},
      {"quick, one PID only", quickOnePidOnly()}, {"transmission first", transmissionFirst()},
      {"busy answers", busyAnswers()},
  };
  for (const vehicle::Profile* p : vehicle::kProfiles) {
    for (const auto& car : cars) {
      const ProfileBinding b = p == &vehicle::kObd2 ? ProfileBinding{} : bind(p->name, car.second[0].vin);
      Run r(car.second, b);
      r.car.run(r.link, r.summary, 20000);
      char name[64];
      snprintf(name, sizeof(name), "%s, %s", car.first, p->name);
      expectSafe(r, name);
      assert(r.car.stats.found == 1 && r.car.stats.lost == 0);
      // A car whose flow control never arrives can't finish the VIN's
      // reply of several frames: obd2, as for any car without a VIN.
      const bool vinRead = car.second[0].flowControl;
      assert((r.summary.vin[0] != '\0') == vinRead);
      assert(strcmp(r.summary.profile, vinRead ? p->name : "obd2") == 0);
      // The schedule the device built is never busier than the one the
      // build checked for the profile it runs (fewer, if the car lacks a
      // channel): the two lists of channels haven't drifted apart.
      unsigned logged = 0;
      for (const std::string& l : r.car.lines)
        if (sscanf(l.c_str(), "Polling: a tick every %*u ms, the busiest with %u requests", &logged) == 1) break;
      const vehicle::Profile* running = vehicle::find(r.summary.profile);
      assert(logged > 0 && running && logged <= config::busiestTick(*running, r.link.tickMs()));
      if (strcmp(car.first, "plain") == 0 || (strcmp(car.first, "M2") == 0 && running == p))
        assert(logged == config::busiestTick(*running, r.link.tickMs()));
    }
  }
}

}  // namespace

int main() {
  testM2();
  testOnOtherCar();
  testOnSantaCruz();
  testActivityFromDidRpm();
  testOtherVin();
  testNoVin();
  testVinLostOnce();
  testEveryProfileOnEveryCar();
  printf("cars (bound profiles): all tests passed\n");
  return 0;
}
