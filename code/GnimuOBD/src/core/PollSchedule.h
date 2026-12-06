// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

#include <stddef.h>
#include <stdint.h>

namespace gnimu {

// The one schedule (docs/polling-proposal.md, The schedule): every channel a
// vehicle profile polls, Mode 0x01 PIDs and 0x22 DIDs alike, on a tick of
// its own. Channel i is due in tick k when k % every[i] == offset[i]. A
// tick's Mode 0x01 PIDs go in one request (another past pidsPerRequest), its
// DIDs up to didsPerRequest a request. constexpr, so each profile's busiest
// tick is checked when the firmware compiles.

enum class RequestKind : uint8_t { Mode01, Did };

struct ScheduleLimits {
  uint8_t pidsPerRequest;
  uint8_t didsPerRequest;
};

// How many ticks the builder looks at: the schedule repeats after the least
// common multiple of the periods, and this caps it.
constexpr uint32_t kMaxScheduleTicks = 1000;
// The most channels it schedules.
constexpr size_t kMaxScheduleChannels = 64;

constexpr uint32_t greatestCommonDivisor(uint32_t a, uint32_t b) {
  while (b != 0) {
    const uint32_t t = a % b;
    a = b;
    b = t;
  }
  return a;
}

// The ticks after which the schedule repeats (every 0: not scheduled),
// capped at kMaxScheduleTicks.
constexpr uint32_t scheduleTicks(const uint32_t* every, size_t n) {
  uint32_t ticks = 1;
  for (size_t i = 0; i < n; i++) {
    if (every[i] == 0) continue;
    const uint64_t l = static_cast<uint64_t>(ticks) / greatestCommonDivisor(ticks, every[i]) * every[i];
    if (l >= kMaxScheduleTicks) return kMaxScheduleTicks;
    ticks = static_cast<uint32_t>(l);
  }
  return ticks;
}

// Whether the schedule repeats within kMaxScheduleTicks: if not, the
// builder sees only part of it, and its busiest tick may be under-counted.
constexpr bool repeatsWithinLimit(const uint32_t* every, size_t n) {
  uint32_t ticks = 1;
  for (size_t i = 0; i < n; i++) {
    if (every[i] == 0) continue;
    const uint64_t l = static_cast<uint64_t>(ticks) / greatestCommonDivisor(ticks, every[i]) * every[i];
    if (l > kMaxScheduleTicks) return false;
    ticks = static_cast<uint32_t>(l);
  }
  return true;
}

// Requests for `items` of one kind, `per` to a request.
constexpr uint32_t requestsFor(uint32_t items, uint8_t per) { return per == 0 ? items : (items + per - 1) / per; }

// Picks each channel's offset: fastest first (table order among equals),
// each taking the offset whose ticks then need the fewest requests at most,
// then that adds the fewest requests (so a PID joins a Mode 0x01 request
// already going, and DIDs pair up), then whose ticks carry the fewest
// channels, then the earliest. Deterministic: the same table always gives
// the same schedule. Returns the most requests any one tick needs.
constexpr uint32_t buildSchedule(const uint32_t* every, const RequestKind* kind, size_t n, ScheduleLimits lim,
                                 uint32_t* offset) {
  uint8_t pids[kMaxScheduleTicks] = {};
  uint8_t dids[kMaxScheduleTicks] = {};
  bool placed[kMaxScheduleChannels] = {};
  const uint32_t ticks = scheduleTicks(every, n);
  for (size_t i = 0; i < n; i++) offset[i] = 0;
  for (size_t round = 0; round < n && round < kMaxScheduleChannels; round++) {
    size_t pick = n;
    for (size_t i = 0; i < n && i < kMaxScheduleChannels; i++) {
      if (every[i] == 0 || placed[i]) continue;
      if (pick == n || every[i] < every[pick]) pick = i;
    }
    if (pick == n) break;
    placed[pick] = true;
    const uint32_t e = every[pick];
    const bool pid = kind[pick] == RequestKind::Mode01;
    uint32_t best = 0, bestWorst = UINT32_MAX, bestAdded = UINT32_MAX, bestLoad = UINT32_MAX;
    for (uint32_t o = 0; o < e && o < ticks; o++) {
      uint32_t worst = 0, added = 0, load = 0;
      for (uint32_t k = o; k < ticks; k += e) {
        const uint32_t before = requestsFor(pids[k], lim.pidsPerRequest) + requestsFor(dids[k], lim.didsPerRequest);
        const uint32_t after = requestsFor(pids[k] + (pid ? 1u : 0u), lim.pidsPerRequest) +
                               requestsFor(dids[k] + (pid ? 0u : 1u), lim.didsPerRequest);
        if (after > worst) worst = after;
        added += after - before;
        if (static_cast<uint32_t>(pids[k] + dids[k]) > load) load = pids[k] + dids[k];
      }
      const bool better = worst != bestWorst ? worst < bestWorst
                          : added != bestAdded ? added < bestAdded
                                               : load < bestLoad;
      if (better) {
        best = o;
        bestWorst = worst;
        bestAdded = added;
        bestLoad = load;
      }
    }
    offset[pick] = best;
    for (uint32_t k = best; k < ticks; k += e) {
      uint8_t& slot = pid ? pids[k] : dids[k];
      if (slot < UINT8_MAX) slot++;
    }
  }
  uint32_t busiest = 0;
  for (uint32_t k = 0; k < ticks; k++) {
    const uint32_t r = requestsFor(pids[k], lim.pidsPerRequest) + requestsFor(dids[k], lim.didsPerRequest);
    if (r > busiest) busiest = r;
  }
  return busiest;
}

}  // namespace gnimu
