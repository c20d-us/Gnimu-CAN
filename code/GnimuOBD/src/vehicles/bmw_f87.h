// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

// BMW F87 (M2, N55 engine). Checked on the M2 (docs/uds-probe-test.md,
// docs/refresh-test.md).

#include "Profile.h"

namespace gnimu {
namespace vehicle {

namespace bmw_f87 {

// BMW's maker codes: WBS for BMW M GmbH.
constexpr const char* kMakers[] = {"WBS"};

// RPM, throttle, pedal and boost come over 0x22 instead of Mode 0x01.
// Barometric pressure (PID 0x33, a helper) is polled every 5 s to subtract.
// Speed every 5th tick (200 ms): the DME refreshes Mode 0x01 at 5 Hz.
constexpr vehicle::ObdChange kObdChanges[] = {
    every(F::VehicleSpeed, 5),
    remove(F::EngineSpeed),
    remove(F::ThrottlePosition),
    remove(F::AcceleratorPedal),
    remove(F::Boost),
};

// Gear: 0 neutral, 1-6 forward, 7 reverse, which the frame wants as -1.
constexpr uds::ValueMap kGearMap[] = {{7, -1.0f}};

// Brake pressure (58B7, 1 byte) is left out until its scaling is known.
// RPM, pedal, throttle and boost every tick (40 ms, 25 Hz); gear and oil
// pressure every other (80 ms).
constexpr uds::DidDecoder kDids[] = {
    {.field = F::EngineSpeed, .did = 0x4807, .bytes = 2, .scale = 0.25f, .name = "RPM", .unit = "rpm", .every = 1},
    {.field = F::AcceleratorPedal, .did = 0x480B, .bytes = 2, .scale = 100.0f / 65535.0f, .name = "Pedal",
     .unit = "%", .every = 1},
    {.field = F::ThrottlePosition, .did = 0x4600, .bytes = 2, .isSigned = true, .scale = 100.0f / 4096.0f,
     .name = "Throttle", .unit = "%", .every = 1},
    // Absolute hPa, so barometric pressure is subtracted for boost.
    {.field = F::Boost, .did = 0x4205, .bytes = 2, .scale = 0.078125f / 10.0f, .name = "Boost", .unit = "kPa",
     .minusPid = 0x33, .every = 1},
    {.field = F::Gear, .did = 0x5881, .bytes = 1, .isSigned = true, .name = "Gear", .map = kGearMap, .every = 2},
    // Absolute, so barometric pressure is subtracted.
    {.field = F::OilPressure, .did = 0x586F, .bytes = 2, .isSigned = true, .scale = 0.1f, .name = "Oil press",
     .unit = "kPa", .minusPid = 0x33, .every = 2},
};

}  // namespace bmw_f87

// BMW F87 (M2, N55 engine): Config.h's Mode 0x01 PIDs but the fast ones,
// which come over 0x22 from the DME with what Mode 0x01 doesn't have. The DME answers 0x22, and Mode
// 0x01, only on the OBD functional address (0x7DF -> 0x7E8), with flow
// control to 0x7E0, at most two DIDs per request. The DIDs and their scaling
// come from the N55 list:
// https://thesecretingredient.neocities.org/bmw/dme/n55/
// 25 frames a second on a 40 ms tick (decided 2026-12-05): RPM, pedal,
// throttle and boost every tick, two to a request, gear and oil pressure every
// other: 2-4 requests a tick, about 68 a second, within the DME's 100.
constexpr Profile kBmwF87 = {
    .name = "bmw-f87",
    .frameMs = 40,
    .tickMs = 40,
    .makers = bmw_f87::kMakers,
    .ecu = {.functional = true, .didsPerRequest = 2},
    .obdChanges = bmw_f87::kObdChanges,
    .dids = bmw_f87::kDids,
};

}  // namespace vehicle
}  // namespace gnimu
