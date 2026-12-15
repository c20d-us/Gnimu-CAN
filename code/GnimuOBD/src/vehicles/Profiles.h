// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

// Every vehicle profile, in every build (docs/architecture.md, Vehicle
// profiles). The device runs one per vehicle session: the bound profile on
// its car, obd2 everywhere else (core/Vin.h). A new profile is a header
// here and a line in kProfiles; the checks below cover it.

#include <stdio.h>
#include <string.h>

#include "../core/Vin.h"
#include "Profile.h"
#include "bmw_f87.h"
#include "obd2.h"

namespace gnimu {
namespace vehicle {

// obd2 first: the default.
constexpr const Profile* kProfiles[] = {&kObd2, &kBmwF87};
constexpr size_t kProfileCount = sizeof(kProfiles) / sizeof(kProfiles[0]);

// The profile named `name`, or nullptr.
inline const Profile* find(const char* name) {
  for (const Profile* p : kProfiles)
    if (strcmp(p->name, name) == 0) return p;
  return nullptr;
}

// The profile bound to the car (obd2 for none, or one not in this build):
// its frame rate and tick are the device's, from boot.
inline const Profile& boundProfile(const ProfileBinding& b) {
  const Profile* p = b.bound() ? find(b.profile) : nullptr;
  return p ? *p : kObd2;
}

// What PROFILE <name> does, from the USB console or BLE Control.
enum class BindOutcome : uint8_t {
  Bind,            // binds the profile to this car (`next`)
  Clear,           // clears the binding: obd2 (`next` is unbound)
  AlreadyBound,    // that profile is bound to this car already
  AlreadyObd2,     // obd2 with none bound
  UnknownProfile,  // no profile by that name
  NoCar,           // binding needs the car found, polling
  NoVin,           // the car gave no VIN to bind to
  OtherMaker,      // the car's VIN isn't one the profile is for
};

// PROFILE <name>, given the binding now and the car found (`carFound`, with
// `vin`, "" for none). `next`: the binding to save, for Bind and Clear.
inline BindOutcome decideBinding(const char* name, const ProfileBinding& current, bool carFound, const char* vin,
                                 ProfileBinding& next) {
  next = ProfileBinding();
  const Profile* p = find(name);
  if (!p) return BindOutcome::UnknownProfile;
  if (p == &kObd2) return current.bound() ? BindOutcome::Clear : BindOutcome::AlreadyObd2;
  if (!carFound) return BindOutcome::NoCar;
  if (vin[0] == '\0') return BindOutcome::NoVin;
  bool maker = false;
  for (const char* m : p->makers) maker = maker || vin::makerIs(vin, m);
  if (!maker) return BindOutcome::OtherMaker;
  if (current.bound() && strcmp(current.profile, p->name) == 0 && strcmp(current.vin, vin) == 0)
    return BindOutcome::AlreadyBound;
  snprintf(next.profile, sizeof(next.profile), "%s", p->name);
  snprintf(next.vin, sizeof(next.vin), "%s", vin);
  return BindOutcome::Bind;
}

// Control's "error" reason for an outcome that binds nothing; nullptr for
// the others.
inline const char* bindError(BindOutcome o) {
  switch (o) {
    case BindOutcome::UnknownProfile:
      return "unknown profile";
    case BindOutcome::NoCar:
      return "no car found";
    case BindOutcome::NoVin:
      return "no vin";
    case BindOutcome::OtherMaker:
      return "vin not for this profile";
    case BindOutcome::Bind:
    case BindOutcome::Clear:
    case BindOutcome::AlreadyBound:
    case BindOutcome::AlreadyObd2:
      break;
  }
  return nullptr;
}

// The pollers are sized for the largest profile.
constexpr size_t maxDids() {
  size_t n = 1;  // a profile with none still has a (never used) DID poller
  for (const Profile* p : kProfiles) n = p->dids.count > n ? p->dids.count : n;
  return n;
}

constexpr bool sameName(const char* a, const char* b) {
  while (*a && *a == *b) a++, b++;
  return *a == *b;
}
// Names: lower case letters, digits and single hyphens, up to 15
// characters (they're typed in PROFILE commands and saved), each once.
constexpr bool namesValid() {
  for (size_t i = 0; i < kProfileCount; i++) {
    const char* n = kProfiles[i]->name;
    size_t len = 0;
    for (; n[len]; len++) {
      const char c = n[len];
      if (!((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || (c == '-' && len > 0 && n[len - 1] != '-')))
        return false;
    }
    if (len == 0 || len > 15 || n[len - 1] == '-') return false;
    for (size_t j = i + 1; j < kProfileCount; j++)
      if (sameName(n, kProfiles[j]->name)) return false;
  }
  return true;
}

template <typename Check>
constexpr bool everyProfile(Check check) {
  for (const Profile* p : kProfiles)
    if (!check(*p)) return false;
  return true;
}

static_assert(kProfiles[0] == &kObd2 && kObd2.makers.count == 0 && kObd2.dids.count == 0,
              "obd2 comes first, can't be bound, and reads no DIDs");
static_assert(namesValid(), "profile names: lower case, digits and hyphens, at most 15 characters, each once");
static_assert(everyProfile([](const Profile& p) { return &p == &kObd2 || p.makers.count > 0; }),
              "every profile but obd2 lists the maker codes it may be bound to");
static_assert(everyProfile([](const Profile& p) { return p.frameMs >= 20 && p.frameMs <= 1000; }),
              "a profile's frameMs must be 20-1000 ms: 50 frames a second at most");
static_assert(everyProfile([](const Profile& p) { return p.tickMs >= 20 && p.tickMs <= 1000; }),
              "a profile's tickMs must be 20-1000 ms");
static_assert(everyProfile(makersValid), "a maker code is VIN positions 1-3: three characters");
static_assert(everyProfile(ecuValid),
              "an ECU entry: normal 11-bit addressing (the only kind built), 1-3 DIDs a request, a request ID "
              "0x7E0-0x7E7 or 0");
static_assert(everyProfile(obdChangesValid),
              "a Mode 0x01 change names a field once: one in kObdPolls (remove, every) or not (add), with a decoder");
static_assert(everyProfile(didsValid),
              "a profile's DIDs: nonzero, every 1 tick or more, 1-4 bytes, each DID and field once, no field also "
              "polled over Mode 0x01, "
              "anything subtracted a helper PID");

}  // namespace vehicle
}  // namespace gnimu
