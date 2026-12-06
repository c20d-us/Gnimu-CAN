// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

#include <stddef.h>

namespace gnimu {

// A constant table and its length, taken from an array, so a profile names a
// table once: `.dids = kDids`. Empty by default.
template <typename T>
struct List {
  const T* items = nullptr;
  size_t count = 0;

  constexpr List() = default;
  template <size_t N>
  constexpr List(const T (&a)[N]) : items(a), count(N) {}

  constexpr const T& operator[](size_t i) const { return items[i]; }
  constexpr const T* begin() const { return items; }
  constexpr const T* end() const { return items + count; }
};

}  // namespace gnimu
