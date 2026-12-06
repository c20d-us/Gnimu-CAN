// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

// A vehicle profile: everything that differs from car to car
// (docs/polling-proposal.md, Writing profiles). The defaults are the generic
// profile, obd2; a profile states only what differs, naming its fields:
//
//   constexpr Profile kBmwF87 = {.name = "bmw-f87", .makers = kMakers, ...};
//
// A setting added later gets a default here, so no existing profile changes.
// Facts go in profiles; behaviour stays in the shared code, which detects
// what each car does at run time (asking everyone, second-choice PIDs, the
// multi-PID fall back, a DID asked for alone before it joins). A profile may
// hint, but a hint is never the only way the code copes.
//
// Every profile is in every build (Profiles.h), and is checked when the
// firmware compiles.

#include <stddef.h>
#include <stdint.h>

#include "../../Config.h"
#include "../core/DidPoller.h"
#include "../core/List.h"
#include "../core/Obd2Pids.h"
#include "../core/Uds.h"

namespace gnimu {
namespace vehicle {

using F = gnimu_frame::v1::Field;

// A change to the generic Mode 0x01 table (Config.h's kObdPolls), so a
// profile never copies it, and improvements to it reach every profile.
// `every` counts poll ticks, as kObdPolls does.
struct ObdChange {
  enum class Kind : uint8_t { Remove, Every, Add };
  Kind kind = Kind::Every;
  F field = {};
  uint32_t every = 0;
};
constexpr ObdChange remove(F field) { return {ObdChange::Kind::Remove, field, 0}; }
constexpr ObdChange every(F field, uint32_t ticks) { return {ObdChange::Kind::Every, field, ticks}; }
constexpr ObdChange add(F field, uint32_t ticks) { return {ObdChange::Kind::Add, field, ticks}; }

// How the ECU's frames are addressed. Only normal 11-bit addressing is
// built; the others are named so a profile can say what its car needs, and
// fail to compile until it's built.
enum class Addressing : uint8_t { Normal11, Extended11, Normal29 };

// The ECU a profile's DIDs are read from.
struct Ecu {
  // Its physical request ID; replies come from it + 8, flow control goes to
  // it. 0: the ECU Mode 0x01 polls, as discovery found it.
  uint32_t requestId = 0;
  // A hint: it answers only requests sent to everyone (0x7DF), so ask that
  // way from the start. Without it, polling still finds out after 3
  // unanswered requests.
  bool functional = false;
  // The most DIDs it answers in one 0x22 request: the M2's DME, two.
  uint8_t didsPerRequest = 1;
  Addressing addressing = Addressing::Normal11;
};

struct Profile {
  const char* name = "obd2";
  // How often a Gnimu protocol frame goes out, with every field's latest
  // value: its own clock, apart from the poll schedule's tick. 20-1000 ms.
  // The bound profile's, from boot (the schema and Device info give it),
  // whichever profile a session runs.
  uint32_t frameMs = 25;
  // The poll schedule's tick (core/PollTicks.h): every channel's period is
  // a number of ticks (kObdPolls' `every`, a DID's `every`). 20-1000 ms. The
  // bound profile's, from boot, like frameMs: a session running obd2 under
  // another binding uses it too, with obd2's periods in it.
  uint32_t tickMs = 25;
  // The maker codes (VIN positions 1-3) it may be bound to. None: never
  // bound (obd2).
  List<const char*> makers = {};
  Ecu ecu = {};
  List<ObdChange> obdChanges = {};
  // Its 0x22 DIDs, each with its period in the poll schedule's ticks
  // (`every`, core/PollTicks.h).
  List<uds::DidDecoder> dids = {};
};

// Frames a second, rounded, for the schema, Device info and V.
constexpr uint32_t frameHz(const Profile& p) { return (1000 + p.frameMs / 2) / p.frameMs; }

// The Mode 0x01 channels a profile polls: kObdPolls with its changes, in
// kObdPolls' order, then any it adds. Returns how many; `out` holds at most
// kMaxObdPolls.
constexpr size_t kMaxObdPolls = obd2::kPidDecoderCount;
constexpr size_t obdPolls(const Profile& p, config::ObdPoll (&out)[kMaxObdPolls]) {
  size_t n = 0;
  for (const config::ObdPoll& poll : config::kObdPolls) {
    config::ObdPoll q = poll;
    bool removed = false;
    for (const ObdChange& c : p.obdChanges) {
      if (c.field != poll.field) continue;
      if (c.kind == ObdChange::Kind::Remove) removed = true;
      if (c.kind == ObdChange::Kind::Every) q.every = c.every;
    }
    if (!removed && n < kMaxObdPolls) out[n++] = q;
  }
  for (const ObdChange& c : p.obdChanges)
    if (c.kind == ObdChange::Kind::Add && n < kMaxObdPolls) out[n++] = {c.field, c.every};
  return n;
}

// Whether the profile polls `field` over Mode 0x01.
constexpr bool pollsField(const Profile& p, F field) {
  config::ObdPoll polls[kMaxObdPolls] = {};
  const size_t n = obdPolls(p, polls);
  for (size_t i = 0; i < n; i++)
    if (polls[i].field == field && polls[i].every > 0) return true;
  return false;
}

// What every profile must be, checked when the firmware compiles (Profiles.h).

constexpr bool makersValid(const Profile& p) {
  for (const char* m : p.makers)
    if (m == nullptr || m[0] == '\0' || m[1] == '\0' || m[2] == '\0' || m[3] != '\0') return false;
  return true;
}

// Each change names a field kObdPolls has (Remove, Every) or doesn't (Add),
// with a decoder, once.
constexpr bool obdChangesValid(const Profile& p) {
  for (size_t i = 0; i < p.obdChanges.count; i++) {
    const ObdChange& c = p.obdChanges[i];
    bool inTable = false;
    for (const config::ObdPoll& poll : config::kObdPolls) inTable = inTable || poll.field == c.field;
    if (!obd2::hasDecoder(c.field) || inTable == (c.kind == ObdChange::Kind::Add)) return false;
    for (size_t j = i + 1; j < p.obdChanges.count; j++)
      if (p.obdChanges[j].field == c.field) return false;
  }
  return true;
}

constexpr bool helperPid(uint8_t pid) {
  for (const obd2::PidDecoder& h : obd2::kHelperDecoders)
    if (h.pid == pid) return true;
  return false;
}

// Each DID: nonzero, 1-4 data bytes, once; its field once, and not also
// polled over Mode 0x01; anything subtracted a helper PID.
constexpr bool didsValid(const Profile& p) {
  for (size_t i = 0; i < p.dids.count; i++) {
    const uds::DidDecoder& d = p.dids[i];
    if (d.did == 0 || d.every < 1 || d.bytes < 1 || d.bytes > uds::kMaxDidBytes || d.name == nullptr || d.unit == nullptr)
      return false;
    if (pollsField(p, d.field) || (d.minusPid != 0 && !helperPid(d.minusPid))) return false;
    for (size_t j = i + 1; j < p.dids.count; j++)
      if (p.dids[j].did == d.did || p.dids[j].field == d.field) return false;
  }
  return true;
}

constexpr bool ecuValid(const Profile& p) {
  return p.ecu.addressing == Addressing::Normal11 && p.ecu.didsPerRequest >= 1 &&
         p.ecu.didsPerRequest <= uds::kMaxDidsPerRequest && (p.ecu.requestId == 0 || (p.ecu.requestId >= 0x7E0 && p.ecu.requestId <= 0x7E7));
}

}  // namespace vehicle
}  // namespace gnimu
