// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "CanFrame.h"
#include "DidPoller.h"
#include "Obd2.h"
#include "ObdPoller.h"
#include "PollSchedule.h"

namespace gnimu {

struct PollTicksConfig {
  uint32_t tickMs;         // the tick: tick() comes once every tickMs
  uint8_t pidsPerRequest;  // Mode 0x01 PIDs in one request while bundling
  uint8_t didsPerRequest;  // DIDs in one 0x22 request, until it falls back
  uint8_t maxPerTick;      // the most requests sent in one tick: the total-rate cap
};

// How the ticks are going this session.
struct TickStats {
  uint32_t ticks;
  uint32_t late;     // ticks that came before the last one's requests had all gone
  uint32_t dropped;  // requests that never went: their tick ended first
  uint32_t busiest;  // the most requests one tick has planned
};

// The one schedule (docs/architecture.md, Polling): Mode 0x01 PIDs and 0x22 DIDs
// in one rotation, a tick every tickMs. start() places every channel on
// its own tick (core/PollSchedule.h); each tick() then plans that tick's
// requests, and next() sends them one at a time, while neither poller has
// a request in flight, at most maxPerTick a tick.
//
// A tick's plan: its Mode 0x01 PIDs, pidsPerRequest to a request (one while
// not bundling, and only the check channel while ObdPoller confirms before
// falling back), and its DIDs, didsPerRequest to a request (one after the
// 0x22 fall back). The requests go slowest channel first, then least
// recently sent, so a slow channel is never the one a full tick drops. A
// DID waiting to join the rotation is asked for alone last, if the tick has
// room; it stays due if not. A tick that comes before the last one's requests have
// all gone drops them: late, and each channel in them skips a turn, and is
// carried into the next tick's requests (so an ECU slower than the tick
// halves the rates, but starves no channel). Every channel is due at the
// first tick, and every Mode 0x01 channel again after its fall back to one
// PID per request: the first values come at once, not a period later. One
// PID per request, a channel that has stopped answering is left out until
// it has rested (ObdPoller::resting()), so it doesn't cost a timeout a turn.
template <size_t N, size_t M>
class PollTicks {
  static_assert(N + M <= kMaxScheduleChannels, "PollTicks: too many channels to schedule");

 public:
  PollTicks(ObdPoller<N>& obd, DidPoller<M>& did, const PollTicksConfig& c) : obd_(obd), did_(did), c_(c) {}

  // Starts the schedule: every Mode 0x01 channel on it (supported) at its
  // period, and every scheduled DID, placed on their ticks. Returns the
  // most requests any tick needs.
  uint32_t start() {
    uint32_t every[N + M] = {};
    RequestKind kind[N + M] = {};
    for (size_t i = 0; i < N; i++) {
      const PollChannel& ch = obd_.channel(i);
      kind[i] = RequestKind::Mode01;
      every[i] = obd_.onSchedule(i) && ch.targetPeriodMs > 0 ? ticksFor(ch.targetPeriodMs) : 0;
    }
    for (size_t j = 0; j < M; j++) {
      kind[N + j] = RequestKind::Did;
      every[N + j] = j < did_.channelCount() ? did_.channel(j).every : 0;
    }
    uint32_t offset[N + M] = {};
    const uint32_t busiest = buildSchedule(every, kind, N + M, {c_.pidsPerRequest, c_.didsPerRequest}, offset);
    for (size_t i = 0; i < N + M; i++) {
      every_[i] = every[i];
      offset_[i] = offset[i];
      skipped_[i] = 0;
      lastSent_[i] = 0;
      carried_[i] = true;  // everything at once, for the first values
    }
    stats_ = TickStats();
    tick_ = 0;
    count_ = planned_ = sent_ = 0;
    started_ = true;
    obd_.startSchedule();
    bundling_ = obd_.bundling();
    return busiest;
  }

  // The profile's ECU: the most DIDs it answers in one request. For the
  // next start().
  void setDidsPerRequest(uint8_t n) { c_.didsPerRequest = n; }
  // The tick, and the most requests in one. For the next start().
  void setTick(uint32_t tickMs, uint8_t maxPerTick) {
    c_.tickMs = tickMs;
    c_.maxPerTick = maxPerTick;
  }

  void stop() { started_ = false; }
  bool started() const { return started_; }

  // Every tickMs while started: drops what the last tick didn't send, then
  // plans this one's requests.
  void tick(uint32_t nowMs) {
    if (!started_) return;
    if (sent_ < planned_) {
      stats_.late++;
      for (size_t r = sent_; r < planned_; r++) {
        stats_.dropped++;
        for (size_t j = 0; j < req_[r].n; j++) {
          const size_t s = slot(req_[r].kind, req_[r].index[j]);
          if (skipped_[s] < UINT32_MAX) skipped_[s]++;
          carried_[s] = true;
        }
      }
    }
    if (bundling_ && !obd_.bundling()) {
      // Mode 0x01 fell back, its last requests failed: every PID again at
      // once, one per request.
      for (size_t i = 0; i < N; i++) carried_[i] = true;
    }
    bundling_ = obd_.bundling();
    stats_.ticks++;
    const uint32_t k = tick_++;
    count_ = sent_ = 0;
    planMode01(k, nowMs);
    planDids(k);
    sortRequests();
    planned_ = count_;
    if (planned_ > stats_.busiest) stats_.busiest = planned_;
    const size_t join = did_.joinDue(nowMs);
    if (join < did_.channelCount() && count_ < kMaxRequests) {
      Request& r = req_[count_++];
      r.kind = RequestKind::Did;
      r.n = 1;
      r.index[0] = static_cast<uint8_t>(join);
    }
  }

  // True, filling `out`, when the tick's next request should go now.
  bool next(uint32_t nowMs, TxFrame& out) {
    if (!started_ || obd_.busy() || did_.busy()) return false;
    while (sent_ < count_ && sent_ < c_.maxPerTick) {
      const Request& r = req_[sent_++];
      const bool sent = r.kind == RequestKind::Mode01 ? obd_.sendChannels(r.index, r.n, nowMs, out)
                                                      : did_.sendDids(r.index, r.n, nowMs, out);
      if (!sent) continue;  // nothing left in it on the schedule
      for (size_t j = 0; j < r.n; j++) {
        lastSent_[slot(r.kind, r.index[j])] = tick_;
        carried_[slot(r.kind, r.index[j])] = false;
      }
      return true;
    }
    return false;
  }

  const TickStats& stats() const { return stats_; }
  // Console C: the tick counts and each channel's skipped turns start again
  // from zero.
  void clearStats() {
    stats_ = TickStats();
    for (size_t i = 0; i < N + M; i++) skipped_[i] = 0;
  }
  // Turns channel `i` of a kind has skipped: its tick ended before its
  // request went.
  uint32_t skipped(RequestKind kind, size_t i) const { return inRange(kind, i) ? skipped_[slot(kind, i)] : 0; }
  // Its period in ticks; 0: not on the schedule.
  uint32_t every(RequestKind kind, size_t i) const { return inRange(kind, i) ? every_[slot(kind, i)] : 0; }
  uint32_t offset(RequestKind kind, size_t i) const { return inRange(kind, i) ? offset_[slot(kind, i)] : 0; }

 private:
  static constexpr size_t kMaxRequests = N + M + 1;
  struct Request {
    RequestKind kind;
    uint8_t n;
    uint8_t index[obd2::kMaxPidsPerRequest];
  };

  static size_t slot(RequestKind kind, size_t i) { return kind == RequestKind::Mode01 ? i : N + i; }
  static bool inRange(RequestKind kind, size_t i) { return kind == RequestKind::Mode01 ? i < N : i < M; }

  // A period in ticks, rounded to the nearest, at least 1.
  uint32_t ticksFor(uint32_t periodMs) const {
    const uint32_t t = (periodMs + c_.tickMs / 2) / c_.tickMs;
    return t > 0 ? t : 1;
  }

  // Its turn this tick, or carried from a dropped request.
  bool due(size_t s, uint32_t k) const { return every_[s] > 0 && (k % every_[s] == offset_[s] || carried_[s]); }

  // Before b in a request, or in the tick's order: slower first, then the
  // least recently sent.
  bool before(size_t a, size_t b) const {
    if (every_[a] != every_[b]) return every_[a] > every_[b];
    return lastSent_[a] < lastSent_[b];
  }

  // The due channels of a kind, in order, `per` to a request.
  void chunk(RequestKind kind, const uint8_t* due, size_t n, size_t per) {
    if (per == 0) per = 1;
    if (per > obd2::kMaxPidsPerRequest) per = obd2::kMaxPidsPerRequest;
    for (size_t j = 0; j < n && count_ < kMaxRequests; j += per) {
      Request& r = req_[count_++];
      r.kind = kind;
      r.n = 0;
      for (size_t x = j; x < n && x < j + per && r.n < obd2::kMaxPidsPerRequest; x++) r.index[r.n++] = due[x];
    }
  }

  // Sorts `due` (channel indexes of a kind) by before().
  void sortDue(RequestKind kind, uint8_t* due, size_t n) const {
    for (size_t a = 1; a < n; a++)
      for (size_t b = a; b > 0 && before(slot(kind, due[b]), slot(kind, due[b - 1])); b--) {
        const uint8_t t = due[b];
        due[b] = due[b - 1];
        due[b - 1] = t;
      }
  }

  void planMode01(uint32_t k, uint32_t nowMs) {
    if (obd_.confirming()) {
      // One PID asked alone before falling back: ObdPoller picks which.
      Request& r = req_[count_++];
      r.kind = RequestKind::Mode01;
      r.n = 0;
      return;
    }
    uint8_t due[N];
    size_t n = 0;
    for (size_t i = 0; i < N; i++) {
      if (!obd_.onSchedule(i) || !this->due(i, k)) continue;
      if (obd_.resting(i, nowMs)) {
        carried_[i] = true;  // asked at the first tick once it's rested
        continue;
      }
      due[n++] = static_cast<uint8_t>(i);
    }
    sortDue(RequestKind::Mode01, due, n);
    chunk(RequestKind::Mode01, due, n, obd_.bundling() ? c_.pidsPerRequest : 1);
  }

  void planDids(uint32_t k) {
    uint8_t due[M];
    size_t n = 0;
    for (size_t j = 0; j < M; j++)
      if (did_.inRotation(j) && this->due(N + j, k)) due[n++] = static_cast<uint8_t>(j);
    sortDue(RequestKind::Did, due, n);
    chunk(RequestKind::Did, due, n, did_.singles() ? 1 : c_.didsPerRequest);
  }

  // Whether request a goes before b: by their first channels, each its
  // request's slowest (sortDue). The check request, with no channels, goes
  // first.
  bool requestBefore(const Request& a, const Request& b) const {
    if (a.n == 0 || b.n == 0) return a.n == 0 && b.n != 0;
    return before(slot(a.kind, a.index[0]), slot(b.kind, b.index[0]));
  }

  // The tick's requests in before() order.
  void sortRequests() {
    for (size_t a = 1; a < count_; a++)
      for (size_t b = a; b > 0 && requestBefore(req_[b], req_[b - 1]); b--) {
        const Request t = req_[b];
        req_[b] = req_[b - 1];
        req_[b - 1] = t;
      }
  }

  ObdPoller<N>& obd_;
  DidPoller<M>& did_;
  PollTicksConfig c_;
  bool started_ = false;
  uint32_t every_[N + M] = {};
  uint32_t offset_[N + M] = {};
  uint32_t skipped_[N + M] = {};
  uint32_t lastSent_[N + M] = {};  // the tick count when last sent; 0: never
  bool carried_[N + M] = {};       // due until sent: in a dropped request, or the first tick
  bool bundling_ = false;          // Mode 0x01 was bundling at the last tick
  TickStats stats_ = {};
  uint32_t tick_ = 0;
  Request req_[kMaxRequests] = {};
  size_t count_ = 0;    // requests this tick, the join included
  size_t planned_ = 0;  // ... the join not included
  size_t sent_ = 0;     // requests taken so far this tick
};

}  // namespace gnimu
