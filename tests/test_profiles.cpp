// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

// Vehicle profiles: the VIN's reply and maker code, choosing a session's
// profile from the binding, finding profiles by name, Mode 0x01 changes
// against Config.h's table, the checks every profile passes when the
// firmware compiles, and the poll table built from a profile (helper PIDs
// polled for a DID's subtracted value).

#include <assert.h>
#include <stdio.h>
#include <string.h>

#include <initializer_list>

#include "../code/GnimuOBD/src/app/VehicleLink.h"

using namespace gnimu;
using namespace gnimu::vehicle;
using F = gnimu_frame::v1::Field;

static void testVinParse() {
  char vin[vin::kLength + 1];
  // 49 02 01, then the VIN.
  const uint8_t reply[] = {0x49, 0x02, 0x01, 'W', 'B', 'S', '2', 'U', '7', 'C', '0', '0',
                           'T',  'E',  'S',  'T', '0', '0', '0', '1'};
  assert(vin::parse(reply, sizeof(reply), vin) && strcmp(vin, "WBS2U7C00TEST0001") == 0);
  // Padded before the VIN with zeros, no count byte: the last 17 bytes.
  const uint8_t padded[] = {0x49, 0x02, 0x01, 0x00, 0x00, 0x00, '1', 'G', '1', 'T', 'E', 'S', 'T',
                            '0',  '0',  '0',  '0',  '0',  '0',  '0', '0', '0', '1'};
  assert(vin::parse(padded, sizeof(padded), vin) && strcmp(vin, "1G1TEST0000000001") == 0);
  // Too short, the wrong reply, or a character that can't be in a VIN.
  assert(!vin::parse(reply, sizeof(reply) - 1, vin) && vin[0] == '\0');
  uint8_t other[sizeof(reply)];
  memcpy(other, reply, sizeof(reply));
  other[1] = 0x04;
  assert(!vin::parse(other, sizeof(other), vin));
  memcpy(other, reply, sizeof(reply));
  other[10] = ' ';
  assert(!vin::parse(other, sizeof(other), vin));
  other[10] = 0x00;
  assert(!vin::parse(other, sizeof(other), vin));
  // The request: 02 09 02, padded, sent where it's told.
  const CanFrame req = vin::request(0x7DF);
  assert(req.id == 0x7DF && req.len == 8 && req.data[0] == 2 && req.data[1] == 0x09 && req.data[2] == 0x02);
}

static void testMaker() {
  assert(vin::makerIs("WBS2U7C00TEST0001", "WBS"));
  assert(!vin::makerIs("WBS2U7C00TEST0001", "WBA"));
  assert(!vin::makerIs("WBS", "WBS"));           // not a VIN
  assert(!vin::makerIs("WBS2U7C00TEST0001", "WB"));  // not a maker code
}

static ProfileBinding binding(const char* profile, const char* v) {
  ProfileBinding b;
  snprintf(b.profile, sizeof(b.profile), "%s", profile);
  snprintf(b.vin, sizeof(b.vin), "%s", v);
  return b;
}

// The bound profile only on an exact VIN match.
static void testChooseSession() {
  const ProfileBinding none;
  assert(!none.bound() && chooseSession(none, "WBS2U7C00TEST0001") == SessionReason::Unbound);
  const ProfileBinding b = binding("bmw-f87", "WBS2U7C00TEST0001");
  assert(b.bound());
  assert(chooseSession(b, "WBS2U7C00TEST0001") == SessionReason::Match);
  assert(chooseSession(b, "WBS2U7C00TEST0002") == SessionReason::OtherVin);
  assert(chooseSession(b, "wbs2u7c00test0001") == SessionReason::OtherVin);  // exact, case and all
  assert(chooseSession(b, "") == SessionReason::NoVin);
  assert(strcmp(sessionReasonText(SessionReason::Match), "VIN matches") == 0);
}

static void testFind() {
  assert(find("obd2") == &kObd2 && find("bmw-f87") == &kBmwF87);
  assert(find("BMW-F87") == nullptr && find("") == nullptr && find("bmw") == nullptr);
  assert(kProfiles[0] == &kObd2 && kProfileCount >= 2);
  assert(maxDids() >= kBmwF87.dids.count);
}

// The rates: each profile's own frame rate and tick, 25 ms (40 Hz) by
// default; obd2 at 20 Hz, bmw-f87 at 25 Hz, each polling on a tick of its
// frame period.
static void testFrameRate() {
  static_assert(Profile{}.frameMs == 25 && Profile{}.tickMs == 25, "the defaults");
  assert(kObd2.frameMs == 50 && kObd2.tickMs == 50 && frameHz(kObd2) == 20);
  assert(kBmwF87.frameMs == 40 && kBmwF87.tickMs == 40 && frameHz(kBmwF87) == 25);
  static_assert(frameHz(Profile{.frameMs = 50}) == 20 && frameHz(Profile{.frameMs = 40}) == 25, "whole rates");
  static_assert(frameHz(Profile{.frameMs = 30}) == 33 && frameHz(Profile{.frameMs = 1000}) == 1, "rounded");
}

// Changes to Config.h's Mode 0x01 table, in its order; obd2 is the table.
static void testObdChanges() {
  config::ObdPoll polls[kMaxObdPolls] = {};
  const size_t all = obdPolls(kObd2, polls);
  assert(all == sizeof(config::kObdPolls) / sizeof(config::kObdPolls[0]));
  for (size_t i = 0; i < all; i++) assert(polls[i].field == config::kObdPolls[i].field);

  static constexpr ObdChange kChanges[] = {remove(F::ChargeAirCoolerTemp), every(F::CoolantTemp, 200)};
  constexpr Profile p = {.name = "test", .obdChanges = kChanges};
  static_assert(obdChangesValid(p), "a valid change");
  const size_t n = obdPolls(p, polls);
  assert(n == all - 1);
  for (size_t i = 0; i < n; i++) {
    assert(polls[i].field != F::ChargeAirCoolerTemp);
    if (polls[i].field == F::CoolantTemp) assert(polls[i].every == 200);
  }
  assert(pollsField(p, F::CoolantTemp) && !pollsField(p, F::ChargeAirCoolerTemp));

  // What the compile-time checks turn away.
  static constexpr ObdChange kAddExisting[] = {add(F::CoolantTemp, 40)};
  static_assert(!obdChangesValid(Profile{.obdChanges = kAddExisting}), "adds a field already polled");
  static constexpr ObdChange kTwice[] = {every(F::CoolantTemp, 80), remove(F::CoolantTemp)};
  static_assert(!obdChangesValid(Profile{.obdChanges = kTwice}), "the same field twice");
  static constexpr uds::DidDecoder kPolledField[] = {{.field = F::CoolantTemp, .did = 0x1234}};
  static_assert(!didsValid(Profile{.dids = kPolledField}), "a DID for a field Mode 0x01 polls");
  static constexpr ObdChange kRemoveCoolant[] = {remove(F::CoolantTemp)};
  static_assert(didsValid(Profile{.obdChanges = kRemoveCoolant, .dids = kPolledField}),
                "... fine once Mode 0x01 doesn't");
  static constexpr uds::DidDecoder kNotHelper[] = {{.field = F::Gear, .did = 0x1234, .minusPid = 0x0C}};
  static_assert(!didsValid(Profile{.dids = kNotHelper}), "subtracts a PID that isn't a helper");
  static constexpr uds::DidDecoder kNever[] = {{.field = F::Gear, .did = 0x1234, .every = 0}};
  static_assert(!didsValid(Profile{.dids = kNever}), "a DID never polled");
  static_assert(!ecuValid(Profile{.ecu = {.didsPerRequest = 4}}), "more DIDs than a single frame carries");
  static_assert(!ecuValid(Profile{.ecu = {.requestId = 0x7DF}}), "the functional ID isn't an ECU");
  static_assert(!ecuValid(Profile{.ecu = {.addressing = Addressing::Normal29}}), "not built yet");
  static constexpr const char* kBadMaker[] = {"WB"};
  static_assert(!makersValid(Profile{.makers = kBadMaker}), "a maker code is three characters");
}

// A DID subtracting barometric pressure: the helper channel is polled for
// it, though no Mode 0x01 channel needs it.
static void testPollTable() {
  link::PollTable t;
  link::buildPollTable(kObd2, t, 25);
  for (size_t i = 0; i < config::kDidSlots; i++) assert(t.didMinus[i] == link::kChannels);
  const size_t baro = link::helperChannel(t, 0x33);
  assert(baro < t.count && !t.fills[baro] && t.channels[baro].periodMs > 0);  // Boost subtracts it

  static constexpr ObdChange kNoBoost[] = {remove(F::Boost)};
  static constexpr uds::DidDecoder kOil[] = {{.field = F::OilPressure, .did = 0x586F, .bytes = 2, .minusPid = 0x33}};
  constexpr Profile p = {.name = "test", .obdChanges = kNoBoost, .dids = kOil};
  static_assert(didsValid(p) && obdChangesValid(p), "a valid profile");
  link::buildPollTable(p, t, 25);
  const size_t h = link::helperChannel(t, 0x33);
  assert(h < t.count && t.didMinus[0] == h);
  assert(t.channels[h].periodMs == config::kHelperPeriodMs);  // in whole ticks of 25 ms
  // Without the DID, nothing needs it: never asked.
  constexpr Profile q = {.name = "test", .obdChanges = kNoBoost};
  link::buildPollTable(q, t, 25);
  assert(t.channels[link::helperChannel(t, 0x33)].periodMs == 0);
  // A DID's period: its every, in ticks; bmw-f87's every third.
  assert(link::didPeriodMs(kBmwF87, 0, 40) == 40 && link::didPeriodMs(kBmwF87, 4, 40) == 80);  // RPM, gear
  assert(p.dids[0].every == 1);  // by default, every tick
  // bmw-f87: RPM, throttle, pedal and boost over 0x22, boost and oil
  // pressure each minus barometric pressure, and no Mode 0x01 RPM channel:
  // engine speed comes from its DID.
  link::buildPollTable(kBmwF87, t, kBmwF87.tickMs);
  assert(t.rpm == link::kChannels && t.didRpm < config::kDidSlots && kBmwF87.dids[t.didRpm].did == 0x4807);
  const size_t b = link::helperChannel(t, 0x33);
  size_t subtracted = 0;
  for (size_t i = 0; i < kBmwF87.dids.count; i++) subtracted += t.didMinus[i] == b ? 1 : 0;
  assert(subtracted == 2 && t.channels[b].periodMs > 0);
  for (F f : {F::EngineSpeed, F::ThrottlePosition, F::AcceleratorPedal, F::Boost}) assert(!pollsField(kBmwF87, f));
  assert(pollsField(kBmwF87, F::VehicleSpeed));
  link::buildPollTable(kObd2, t, 25);
  assert(t.rpm < link::kChannels && t.didRpm == config::kDidSlots);
}

// PROFILE <name>: what binding the car found does.
static void testDecideBinding() {
  const char* m2 = "WBS2U7C00TEST0001";
  ProfileBinding none, bound, next;
  snprintf(bound.profile, sizeof(bound.profile), "bmw-f87");
  snprintf(bound.vin, sizeof(bound.vin), "%s", m2);
  // Binds to the car found, by its VIN.
  assert(decideBinding("bmw-f87", none, true, m2, next) == BindOutcome::Bind);
  assert(strcmp(next.profile, "bmw-f87") == 0 && strcmp(next.vin, m2) == 0);
  assert(bindError(BindOutcome::Bind) == nullptr);
  // The same binding again changes nothing; another car of the maker rebinds.
  assert(decideBinding("bmw-f87", bound, true, m2, next) == BindOutcome::AlreadyBound && !next.bound());
  assert(decideBinding("bmw-f87", bound, true, "WBS2U7C00TEST0002", next) == BindOutcome::Bind);
  // obd2 clears a binding, car or not; with none it's already obd2.
  assert(decideBinding("obd2", bound, false, "", next) == BindOutcome::Clear && !next.bound());
  assert(decideBinding("obd2", none, true, m2, next) == BindOutcome::AlreadyObd2);
  assert(bindError(BindOutcome::Clear) == nullptr && bindError(BindOutcome::AlreadyObd2) == nullptr);
  // Refused: Control's error reason for each.
  assert(decideBinding("bmw-g87", none, true, m2, next) == BindOutcome::UnknownProfile);
  assert(strcmp(bindError(BindOutcome::UnknownProfile), "unknown profile") == 0);
  assert(decideBinding("bmw-f87", none, false, "", next) == BindOutcome::NoCar);
  assert(strcmp(bindError(BindOutcome::NoCar), "no car found") == 0);
  assert(decideBinding("bmw-f87", none, true, "", next) == BindOutcome::NoVin);
  assert(strcmp(bindError(BindOutcome::NoVin), "no vin") == 0);
  assert(decideBinding("bmw-f87", none, true, "KMHTEST0000000001", next) == BindOutcome::OtherMaker);
  assert(strcmp(bindError(BindOutcome::OtherMaker), "vin not for this profile") == 0 && !next.bound());
}

int main() {
  testVinParse();
  testDecideBinding();
  testMaker();
  testChooseSession();
  testFind();
  testFrameRate();
  testObdChanges();
  testPollTable();
  printf("profiles: all tests passed\n");
  return 0;
}
