// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

#include <stdint.h>

namespace gnimu {

// How a gateway probe went (docs/architecture.md, Bring-up).
enum class ProbeResult : uint8_t {
  None,      // no probe yet
  Answered,  // an ECU replied: the bus is up at the probe rate
  NoAck,     // nothing acknowledged the frame: no node, or the wrong bit rate
  NoReply,   // acknowledged, but no ECU answered in time
  Error,     // the controller couldn't send at all
};

inline const char* probeResultText(ProbeResult r) {
  switch (r) {
    case ProbeResult::None:
      return "none";
    case ProbeResult::Answered:
      return "an ECU answered";
    case ProbeResult::NoAck:
      return "no acknowledgement";
    case ProbeResult::NoReply:
      return "acknowledged, no reply";
    case ProbeResult::Error:
      return "controller error";
  }
  return "unknown";
}

struct ProbeConfig {
  uint32_t intervalMs;  // between probes
};

// When to make a gateway probe: a silent bus, where the car may be on behind
// a gateway. One single frame every intervalMs for as long as the bus stays
// silent, with no cap, so a car started at any time is found. A parked car
// that never answers sees one frame every intervalMs for as long as the
// device is on: it's meant to be switched off or unplugged when not in use.
class ProbePolicy {
 public:
  explicit ProbePolicy(const ProbeConfig& c) : c_(c) {}

  // True when a probe should go now.
  bool due(bool busSilent, uint32_t nowMs) const {
    if (!busSilent) return false;
    return attempts_ == 0 || nowMs - lastMs_ >= c_.intervalMs;
  }

  // A probe's result; sentMs is when it went, so probes go every intervalMs
  // however long each waited for a reply.
  void record(ProbeResult r, uint32_t sentMs) {
    attempts_++;
    lastMs_ = sentMs;
    last_ = r;
  }

  // A vehicle was found: the count starts over, and if it's lost later, the
  // first probe may go as soon as the bus is silent.
  void reset() {
    attempts_ = 0;
    last_ = ProbeResult::None;
  }

  uint32_t attempts() const { return attempts_; }  // since boot, or the last vehicle found
  ProbeResult last() const { return last_; }
  const ProbeConfig& config() const { return c_; }

 private:
  ProbeConfig c_;
  uint32_t attempts_ = 0;
  uint32_t lastMs_ = 0;
  ProbeResult last_ = ProbeResult::None;
};

}  // namespace gnimu
