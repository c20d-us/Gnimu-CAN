// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

// Two-layer guard: ARDUINO_ARCH_ESP32 is a compiler flag, safe before any
// include; CONFIG_IDF_TARGET_ESP32C6 only exists once sdkconfig.h is included.
#if defined(ARDUINO_ARCH_ESP32)
#include "sdkconfig.h"
#if CONFIG_IDF_TARGET_ESP32C6

#include <Preferences.h>

#include "../ProfileStore.h"

namespace gnimu {

namespace {
// The NVS namespace and keys. "gnimucan", from before the firmware was
// Gnimu-OBD: kept, so a binding saved by an earlier build carries over.
constexpr const char* kNamespace = "gnimucan";
constexpr const char* kProfileKey = "profile";
constexpr const char* kVinKey = "vin";
}  // namespace

ProfileBinding ProfileStore::load() {
  ProfileBinding b;
  Preferences prefs;
  if (!prefs.begin(kNamespace, true)) return b;  // nothing saved yet
  if (prefs.isKey(kProfileKey) && prefs.isKey(kVinKey)) {
    prefs.getString(kProfileKey, b.profile, sizeof(b.profile));
    prefs.getString(kVinKey, b.vin, sizeof(b.vin));
  }
  prefs.end();
  // Both or neither.
  if (b.profile[0] == '\0' || strlen(b.vin) != vin::kLength) b = ProfileBinding();
  return b;
}

bool ProfileStore::save(const ProfileBinding& b) {
  Preferences prefs;
  if (!prefs.begin(kNamespace, false)) return false;
  bool ok;
  if (b.bound()) {
    ok = prefs.putString(kProfileKey, b.profile) > 0 && prefs.putString(kVinKey, b.vin) > 0;
  } else {
    prefs.remove(kProfileKey);
    prefs.remove(kVinKey);
    ok = !prefs.isKey(kProfileKey) && !prefs.isKey(kVinKey);
  }
  prefs.end();
  return ok;
}

}  // namespace gnimu

#endif  // CONFIG_IDF_TARGET_ESP32C6
#endif  // ARDUINO_ARCH_ESP32
