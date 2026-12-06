// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

#include "../core/Vin.h"

namespace gnimu {

// The vehicle profile binding, kept in flash across power-offs
// (docs/polling-proposal.md, Choosing the profile).
struct ProfileStore {
  // The saved binding; unbound if there's none, or it can't be read.
  static ProfileBinding load();
  // Saves `b` (unbound clears it). False if the flash write failed.
  static bool save(const ProfileBinding& b);
};

}  // namespace gnimu
