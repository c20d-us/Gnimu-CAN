// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

// The generic profile: the defaults. Standard Mode 0x01 PIDs only (Config.h's
// kObdPolls), for any car with OBD-II over CAN, and never bound to a car: it
// runs whenever no profile is bound, or the car isn't the bound one.

#include "Profile.h"

namespace gnimu {
namespace vehicle {

// 20 frames a second (decided 2026-12-05): half the BLE load of 40, two-frame
// replies (the Santa Cruz's) fit the 50 ms tick easily, and it's still 4
// frames per refresh on a car like the M2, whose Mode 0x01 values refresh at
// 5 Hz (docs/polling-proposal.md, Rates).
constexpr Profile kObd2 = {.frameMs = 50, .tickMs = 50};

}  // namespace vehicle
}  // namespace gnimu
