// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

#include <stdint.h>

namespace gnimu {

// Whether to log a line that comes back every few seconds with the same
// result (a gateway probe of a sleeping car, a discovery nobody answers):
// the first time, whenever the result changes, then only every `every`th
// time in a row. Otherwise a long wait fills the rolling event log and
// pushes out what came before it, such as the drive. Pure logic.
class RepeatLog {
 public:
  explicit RepeatLog(uint32_t every) : every_(every > 0 ? every : 1) {}

  // A result (any small code for it): true when its line should be logged.
  bool see(uint8_t result) {
    if (inRow_ > 0 && result == last_) {
      inRow_++;
    } else {
      last_ = result;
      inRow_ = 1;
    }
    return inRow_ == 1 || inRow_ % every_ == 0;
  }

  // The same result this many times in a row, the last included.
  uint32_t inRow() const { return inRow_; }

  // Something else happened in between (traffic, a car found): the next
  // result is logged whatever it is.
  void reset() { inRow_ = 0; }

 private:
  uint32_t every_;
  uint32_t inRow_ = 0;
  uint8_t last_ = 0;
};

}  // namespace gnimu
