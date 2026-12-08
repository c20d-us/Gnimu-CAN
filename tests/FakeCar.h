// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

// A fake car for the host tests: ECUs that answer the firmware's requests as
// a model says (docs/architecture.md, Testing), on a bus at 500 kbit/s
// that it plays as the CAN controller (CanRx and CanTx, core/CanIo.h), and a
// harness that runs ObdBus against it as App does: the can job every 1 ms,
// the poll tick every tickMs.
//
// As it runs, it checks what the firmware must never do on the bus:
// - transmit while listen-only, or with no 12V supply;
// - send a normal (retransmitted) frame at a rate other than the bus's;
// - a single-shot frame other than the gateway probe's, at its rate;
// - anything after a probe before the controller is listen-only again;
//
// and what every profile must do on every car:
// - never a request to an ECU still answering the last one;
// - never more requests in a second than the poller's gap allows (kMaxPerSecond);
// - never more PIDs or DIDs in a request than the firmware allows;
// - flow control only to the ECU's own physical address;
// - never a value the car didn't send: every fresh value in the summary
//   matches what the ECU served at some moment its reply could have left.
//
// - the VIN asked for with Mode 0x09 PID 02, and flow control for its reply.
//
// Every profile is in every build; a test binds one to a model's VIN (Run).

#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <functional>
#include <string>
#include <vector>

#include "../code/GnimuOBD/src/app/ObdBus.h"

namespace gnimu {
namespace fake {

// A value at time t, written into the reply's data bytes.
using Value = std::function<void(uint32_t t, uint8_t* out)>;

struct Pid {
  uint8_t pid;
  uint8_t len;
  Value value;
};

struct Did {
  uint16_t did;
  uint8_t len;
  Value value;
};

constexpr uint32_t kNever = 0xFFFFFFFFu;

// The request cap: before the schedule, a gap of 1000 /
// kMaxObdRequestsPerSec - 1 ms between requests (VehicleLink), so up to 112
// in a second against Config.h's 100 when the ECU answers within the gap;
// on it, maxRequestsPerTick a tick (80 a second at 2 and 25 ms).
// The most DIDs the modelled DME answers in one request: the M2's two.
constexpr size_t kCarDidsPerRequest = 2;
constexpr uint32_t kRequestGapMs = 1000 / config::kMaxObdRequestsPerSec - 1;
constexpr uint32_t kMaxPerSecond = (999 / kRequestGapMs) + 1;

// One ECU, answering on 0x7E8 + index.
struct EcuModel {
  uint8_t index = 0;
  bool physical = true;    // answers requests to 0x7E0 + index
  bool functional = true;  // answers requests to everyone, 0x7DF
  std::vector<Pid> pids;   // Mode 0x01, besides the support bitmaps
  std::vector<Did> dids;   // 0x22
  uint8_t maxPids = 6;     // a request with more goes unanswered
  uint8_t maxDids = 2;     // a request with more: NRC 0x13
  uint32_t replyMinMs = 8;  // request to reply (its first frame), spread evenly
  uint32_t replyMaxMs = 12;
  uint8_t latePercent = 0;  // this share of Mode 0x01 replies are later, up to lateMaxMs
  uint32_t lateMaxMs = 0;
  uint32_t discoveryReplyMs = 10;  // PID 0x00 to everyone
  uint32_t restAfterFcMs = 1;      // flow control to the rest of a long reply
  uint32_t refreshMs = 0;     // Mode 0x01 values change this often (0: any time)
  uint32_t didRefreshMs = 0;  // 0x22 values
  bool flowControl = true;    // false: the flow control never reaches it, and the reply is abandoned
  bool busyNrc = false;       // a request while busy: 7F <mode> 21 at once (else ignored)
  uint32_t multiOffAtMs = kNever;  // from here, requests for several PIDs go unanswered
  uint32_t onAtMs = 0;             // answers nothing before this ...
  uint32_t offAtMs = kNever;       // ... or from this
  std::string vin;                 // Mode 0x09 PID 02's answer; "" for no answer
  uint32_t vinIgnored = 0;         // the first this many VIN requests go unanswered (a lost reply)
};

// Big-endian `raw` in `len` bytes.
inline Value raw(uint8_t len, std::function<uint32_t(uint32_t)> f) {
  return [len, f](uint32_t t, uint8_t* out) {
    const uint32_t v = f(t);
    for (uint8_t i = 0; i < len; i++) out[i] = static_cast<uint8_t>(v >> (8 * (len - 1 - i)));
  };
}
inline Value fixed(uint8_t len, uint32_t v) {
  return raw(len, [v](uint32_t) { return v; });
}
// Up from lo to hi and back down over periodMs.
inline Value triangle(uint8_t len, uint32_t lo, uint32_t hi, uint32_t periodMs) {
  return raw(len, [=](uint32_t t) {
    const uint32_t p = t % periodMs, half = periodMs / 2;
    const uint32_t up = p < half ? p : periodMs - p;
    return lo + static_cast<uint32_t>(static_cast<uint64_t>(hi - lo) * up / half);
  });
}

struct Stats {
  uint32_t requests = 0;      // Mode 0x01, 0x09 and 0x22, not flow control
  uint32_t didRequests = 0;
  uint32_t vinRequests = 0;
  uint32_t maxPerSecond = 0;  // the most requests in any 1000 ms
  uint32_t busyRequests = 0;  // to the polled ECU while it was still answering
  uint32_t tooManyPids = 0;
  uint32_t tooManyDids = 0;
  uint32_t flowControls = 0;
  uint32_t strayFlowControls = 0;  // to an address no ECU has
  uint32_t wrongValues = 0;
  uint32_t found = 0;  // VehicleFound
  uint32_t lost = 0;   // VehicleLost
  uint32_t probes = 0;           // single-shot frames: gateway probes
  uint32_t sentListening = 0;    // frames sent while listen-only or stopped
  uint32_t wrongRateSends = 0;   // normal frames at a rate other than the bus's
  uint32_t badProbes = 0;        // single-shot frames not at the probe rate, or not a probe
  uint32_t afterProbeSends = 0;  // frames sent after a probe before listening again
  uint32_t noSupplyStarts = 0;   // the controller started with no 12V supply
  uint32_t foundAtMs = kNever;  // the first VehicleFound
};

class FakeCar : public CanRx, public CanTx, public LogPort {
 public:
  static constexpr uint32_t kBusRate = 500000;

  explicit FakeCar(std::vector<EcuModel> ecus) : ecus_(std::move(ecus)), state_(ecus_.size()) {
    for (uint32_t& f : freshAt_) f = kNever;
    for (uint32_t& f : didFreshAt_) f = kNever;
  }

  // The controller, as the firmware sees it.
  bool listen(uint32_t bitrate) override {
    start(bitrate);
    active_ = false;
    probing_ = false;
    return true;
  }
  void stop() override {
    running_ = active_ = probing_ = false;
    bitrate_ = 0;
    inbox_.clear();
  }
  bool receive(CanFrame& f) override {
    if (inbox_.empty()) return false;
    f = inbox_.front();
    inbox_.erase(inbox_.begin());
    return true;
  }
  CanStatus status() override {
    CanStatus c = {};
    c.running = running_;
    c.listenOnly = !active_;
    c.bitrate = bitrate_;
    c.busErrors = busErrors_;
    return c;
  }
  bool goActive(uint32_t bitrate) override {
    start(bitrate);
    active_ = true;
    return true;
  }
  bool send(const TxFrame& tx) override {
    if (!transmit()) return false;
    if (bitrate_ != kBusRate) stats.wrongRateSends++;
    deliverSent(tx);
    return true;
  }
  bool sendSingleShot(const TxFrame& f) override {
    if (!transmit()) return false;
    stats.probes++;
    if (bitrate_ != config::kGatewayProbeBitrate || f.id != obd2::kFunctionalRequestId || f.data[1] != 0x01 ||
        f.data[2] != 0x00)
      stats.badProbes++;
    probing_ = true;
    // Acknowledged by any node on the bus, at its rate.
    txOutcome_ = bitrate_ == kBusRate && on(now_) ? TxOutcome::Sent : TxOutcome::Failed;
    if (txOutcome_ == TxOutcome::Sent) deliverSent(f);
    return true;
  }
  TxOutcome txOutcome() override { return txOutcome_; }

  void log(const char* line) override {
    lines.push_back(line);
    if (verbose) printf("%7u  %s\n", static_cast<unsigned>(now_), line);
  }

  // Runs `bus` until `untilMs`, as App's can and poll jobs would.
  void run(ObdBus& bus, const ObdSummary& s, uint32_t untilMs) {
    while (now_ < untilMs) {
      const uint32_t t = ++now_;
      deliver(t);
      handle(bus.update(t, hasSupply), t);
      polledId_ = s.ecuFound ? s.responseId : 0;
      if (t % bus.link().tickMs() == 0) {
        bus.tick(t);
        check(bus.link(), s, t);
      }
    }
  }

  bool on(uint32_t t) const {
    for (const EcuModel& e : ecus_)
      if (t >= e.onAtMs && t < e.offAtMs) return true;
    return false;
  }
  // The first time each OBD channel and DID was fresh, kNever if never.
  uint32_t freshAt(size_t channel) const { return freshAt_[channel]; }
  uint32_t didFreshAt(size_t i) const { return didFreshAt_[i]; }
  bool logged(const char* text) const {
    for (const std::string& l : lines)
      if (l.find(text) != std::string::npos) return true;
    return false;
  }

  Stats stats;
  // Every frame that went on the bus, in order.
  const std::vector<CanFrame>& sent() const { return sent_; }
  std::vector<std::string> lines;
  std::vector<std::string> problems;  // what wrongValues found, for the failure message
  bool verbose = false;
  // The car's modules talk on the bus while it's on (a frame every 10 ms).
  // false: a gatewayed port, silent until a scan tool asks.
  bool chatters = true;
  // The board's 12V supply; false: on USB alone.
  bool hasSupply = true;

 private:
  struct Pending {
    uint32_t at;
    CanFrame f;
    size_t ecu;
    bool last;   // the reply's last frame: the ECU is free once it's out
    bool first;  // a first frame: the ECU waits for flow control
  };
  struct EcuState {
    bool busy = false;
    bool waitingFc = false;
    uint32_t fcDeadline = 0;
    std::vector<CanFrame> rest;  // a long reply's consecutive frames
  };

  bool ecuOn(const EcuModel& e, uint32_t t) const { return t >= e.onAtMs && t < e.offAtMs; }

  uint32_t random(uint32_t lo, uint32_t hi) {
    seed_ = seed_ * 1103515245u + 12345u;
    return hi > lo ? lo + (seed_ >> 8) % (hi - lo + 1) : lo;
  }

  void start(uint32_t bitrate) {
    if (!hasSupply) stats.noSupplyStarts++;
    running_ = true;
    bitrate_ = bitrate;
    busErrors_ = 0;
    inbox_.clear();
  }

  // A frame may go: the controller is active, and not still on a probe.
  bool transmit() {
    if (!running_ || !active_) {
      stats.sentListening++;
      return false;
    }
    if (probing_) stats.afterProbeSends++;
    return true;
  }

  void deliverSent(const CanFrame& f) {
    sent_.push_back(f);
    if (f.len >= 1 && (f.data[0] >> 4) == 3) {
      flowControl(f);
      return;
    }
    request(f);
  }

  // A frame on the bus: heard if the controller is running at the bus's
  // rate; at the other rate, a bus error.
  void hear(const CanFrame& f) {
    if (!running_) return;
    if (bitrate_ != kBusRate) {
      busErrors_++;
      return;
    }
    inbox_.push_back(f);
  }

  void handle(BusEvent e, uint32_t t) {
    if (e == BusEvent::VehicleFound) {
      stats.found++;
      if (stats.foundAtMs == kNever) stats.foundAtMs = t;
    }
    if (e == BusEvent::VehicleLost) stats.lost++;
  }

  // The frames due by `t`, in time order, as the can job's drain would see them.
  void deliver(uint32_t t) {
    if (chatters && on(t) && t % 10 == 0) hear(CanFrame{0x1A0, false, 8, {}});
    for (size_t i = 0; i < state_.size(); i++) {
      EcuState& st = state_[i];
      if (st.waitingFc && t >= st.fcDeadline) st = EcuState{};  // N_Bs: gave up on the flow control
    }
    for (;;) {
      size_t best = pending_.size();
      for (size_t i = 0; i < pending_.size(); i++)
        if (pending_[i].at <= t && (best == pending_.size() || pending_[i].at < pending_[best].at)) best = i;
      if (best == pending_.size()) return;
      const Pending p = pending_[best];
      pending_.erase(pending_.begin() + static_cast<long>(best));
      EcuState& st = state_[p.ecu];
      if (p.first) {
        if (ecus_[p.ecu].flowControl) {
          st.waitingFc = true;
          st.fcDeadline = t + 1000;
        } else {
          st = EcuState{};  // its flow control will never come: abandoned
        }
      }
      if (p.last) st.busy = false;
      hear(p.f);
    }
  }

  void queue(size_t ecu, uint32_t at, const uint8_t* payload, size_t n) {
    EcuState& st = state_[ecu];
    const uint32_t id = 0x7E8 + ecus_[ecu].index;
    CanFrame f = {id, false, 8, {0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55}};
    if (n <= 7) {
      f.data[0] = static_cast<uint8_t>(n);
      memcpy(f.data + 1, payload, n);
      pending_.push_back({at, f, ecu, true, false});
      return;
    }
    f.data[0] = static_cast<uint8_t>(0x10 | (n >> 8));
    f.data[1] = static_cast<uint8_t>(n);
    memcpy(f.data + 2, payload, 6);
    pending_.push_back({at, f, ecu, false, true});
    st.rest.clear();
    uint8_t seq = 1;
    for (size_t i = 6; i < n; i += 7, seq = static_cast<uint8_t>((seq + 1) & 0x0F)) {
      CanFrame c = {id, false, 8, {static_cast<uint8_t>(0x20 | seq), 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA}};
      memcpy(c.data + 1, payload + i, n - i < 7 ? n - i : 7);
      st.rest.push_back(c);
    }
  }

  void flowControl(const CanFrame& f) {
    stats.flowControls++;
    for (size_t i = 0; i < ecus_.size(); i++) {
      EcuState& st = state_[i];
      if (f.id != 0x7E0u + ecus_[i].index) continue;
      if (!st.waitingFc) return;  // lost (flowControl false), or late
      st.waitingFc = false;
      for (size_t k = 0; k < st.rest.size(); k++)
        pending_.push_back({now_ + ecus_[i].restAfterFcMs, st.rest[k], i, k + 1 == st.rest.size(), false});
      st.rest.clear();
      return;
    }
    stats.strayFlowControls++;
  }

  // The support bitmap for PIDs base+1 .. base+0x20, the last bit saying
  // whether a later one exists.
  uint32_t bitmap(const EcuModel& e, uint8_t base) const {
    uint32_t b = 0;
    for (const Pid& p : e.pids) {
      if (p.pid > base && p.pid <= base + 0x20) b |= 1u << (0x20 - (p.pid - base));
      if (p.pid > base + 0x20) b |= 1u;
    }
    return b;
  }

  void request(const CanFrame& f) {
    const uint32_t t = now_;
    stats.requests++;
    times_.push_back(t);
    while (times_.front() + 1000 <= t) times_.erase(times_.begin());
    if (times_.size() > stats.maxPerSecond) stats.maxPerSecond = static_cast<uint32_t>(times_.size());
    const uint8_t len = f.data[0] & 0x0F;
    const uint8_t mode = f.data[1];
    if (mode == 0x01 && len - 1u > config::kObdMaxPidsPerRequest) stats.tooManyPids++;
    if (mode == 0x22) {
      stats.didRequests++;
      if ((len - 1u) / 2 > kCarDidsPerRequest) stats.tooManyDids++;
    }
    for (size_t i = 0; i < ecus_.size(); i++) {
      const EcuModel& e = ecus_[i];
      const bool toIt = f.id == 0x7DF ? e.functional : f.id == 0x7E0u + e.index && e.physical;
      if (!toIt || !ecuOn(e, t)) continue;
      EcuState& st = state_[i];
      if (st.busy || st.waitingFc) {
        if (0x7E8u + e.index == polledId_) stats.busyRequests++;
        if (e.busyNrc) {
          const uint8_t nrc[] = {0x7F, mode, 0x21};
          queue(i, t + 1, nrc, 3);
          pending_.back().last = false;
        }
        continue;
      }
      uint8_t payload[64];
      size_t n = 0;
      uint32_t delay = random(e.replyMinMs, e.replyMaxMs);
      if (mode == 0x01 && random(0, 99) < e.latePercent) delay = random(e.replyMaxMs, e.lateMaxMs);
      if (mode == 0x01) {
        const size_t count = len - 1u;
        if (count > e.maxPids || (count > 1 && t >= e.multiOffAtMs)) continue;
        payload[n++] = 0x41;
        for (size_t k = 0; k < count; k++) {
          const uint8_t pid = f.data[2 + k];
          if (pid % 0x20 == 0) {
            if (pid != 0 && !(bitmap(e, static_cast<uint8_t>(pid - 0x20)) & 1u)) continue;
            const uint32_t b = bitmap(e, pid);
            const uint8_t bytes[] = {pid, static_cast<uint8_t>(b >> 24), static_cast<uint8_t>(b >> 16),
                                     static_cast<uint8_t>(b >> 8), static_cast<uint8_t>(b)};
            memcpy(payload + n, bytes, 5);
            n += 5;
            continue;
          }
          for (const Pid& p : e.pids) {
            if (p.pid != pid) continue;
            payload[n++] = pid;
            p.value(e.refreshMs ? t - t % e.refreshMs : t, payload + n);
            n += p.len;
          }
        }
        if (n == 1) continue;  // nothing it supports
        if (count == 1 && f.data[2] == 0x00 && f.id == 0x7DF) delay = e.discoveryReplyMs;
      } else if (mode == 0x09) {
        stats.vinRequests++;
        if (len != 2 || f.data[2] != 0x02 || e.vin.empty() || stats.vinRequests <= e.vinIgnored) continue;
        payload[n++] = 0x49;
        payload[n++] = 0x02;
        payload[n++] = 0x01;
        memcpy(payload + n, e.vin.data(), e.vin.size());
        n += e.vin.size();
      } else if (mode == 0x22) {
        const size_t count = (len - 1u) / 2;
        uint8_t nrc = 0;
        if (count > e.maxDids) nrc = 0x13;
        payload[n++] = 0x62;
        for (size_t k = 0; k < count && !nrc; k++) {
          const uint16_t did = static_cast<uint16_t>((f.data[2 + 2 * k] << 8) | f.data[3 + 2 * k]);
          const Did* d = nullptr;
          for (const Did& x : e.dids)
            if (x.did == did) d = &x;
          if (!d) {
            nrc = 0x31;
            break;
          }
          payload[n++] = static_cast<uint8_t>(did >> 8);
          payload[n++] = static_cast<uint8_t>(did);
          d->value(e.didRefreshMs ? t - t % e.didRefreshMs : t, payload + n);
          n += d->len;
        }
        if (nrc) {
          n = 0;
          payload[n++] = 0x7F;
          payload[n++] = 0x22;
          payload[n++] = nrc;
        }
      } else {
        continue;
      }
      st.busy = true;
      queue(i, t + delay, payload, n);
    }
  }

  // Every fresh value against what the polled ECU served.
  void check(const VehicleLink& link, const ObdSummary& s, uint32_t t) {
    if (!s.ecuFound) return;
    const EcuModel* ecu = nullptr;
    for (const EcuModel& e : ecus_)
      if (0x7E8u + e.index == s.responseId) ecu = &e;
    assert(ecu);
    // A value's reply arrived ageMs ago; the ECU read it up to this long before.
    const uint32_t latest = ecu->lateMaxMs > ecu->replyMaxMs ? ecu->lateMaxMs : ecu->replyMaxMs;
    const uint32_t window = latest + ecu->restAfterFcMs + 2;
    const link::PollTable& table = link.table();
    for (size_t i = 0; i < s.channelCount; i++) {
      const ObdChannelView& v = s.channels[i];
      if (!v.fresh) continue;
      if (freshAt_[i] == kNever) freshAt_[i] = t;
      const obd2::PidDecoder* alt = table.alts[i];
      const obd2::PidDecoder& d = alt && v.pid == alt->pid ? *alt : *table.decoders[i];
      const size_t m = table.minus[i];
      bool match = false;
      for (uint32_t back = 0; back <= window && !match && back + v.ageMs <= t; back++) {
        const uint32_t at = t - v.ageMs - back;
        float want = served(*ecu, v.pid, d, at);
        if (m < VehicleLink::kChannels) want -= served(*ecu, table.decoders[m]->pid, *table.decoders[m], at);
        match = fabsf(want - v.value) < 0.001f;
      }
      if (!match) wrong(t, d.name, v.value);
    }
    for (size_t i = 0; i < s.didCount; i++) {
      const DidChannelView& v = s.dids[i];
      if (!v.fresh) continue;
      if (didFreshAt_[i] == kNever) didFreshAt_[i] = t;
      const uds::DidDecoder& d = link.profile().dids[i];
      const size_t m = table.didMinus[i];
      bool match = false;
      for (uint32_t back = 0; back <= window && !match && back + v.ageMs <= t; back++) {
        const uint32_t at = t - v.ageMs - back;
        for (const Did& x : ecu->dids) {
          if (x.did != d.did) continue;
          uint8_t bytes[8] = {};
          x.value(ecu->didRefreshMs ? at - at % ecu->didRefreshMs : at, bytes);
          float want = uds::decode(d, bytes);
          if (m < VehicleLink::kChannels) want -= served(*ecu, table.decoders[m]->pid, *table.decoders[m], at);
          match = fabsf(want - v.value) < 0.001f;
        }
      }
      if (!match) wrong(t, d.name, v.value);
    }
  }

  float served(const EcuModel& e, uint8_t pid, const obd2::PidDecoder& d, uint32_t at) const {
    for (const Pid& p : e.pids) {
      if (p.pid != pid) continue;
      uint8_t bytes[8] = {};
      p.value(e.refreshMs ? at - at % e.refreshMs : at, bytes);
      return obd2::decode(d, bytes);
    }
    return NAN;
  }

  void wrong(uint32_t t, const char* name, float value) {
    stats.wrongValues++;
    char text[96];
    snprintf(text, sizeof(text), "%u ms: %s %.3f, not a value the car sent", static_cast<unsigned>(t), name,
             static_cast<double>(value));
    problems.push_back(text);
  }

  std::vector<EcuModel> ecus_;
  std::vector<EcuState> state_;
  std::vector<Pending> pending_;
  std::vector<CanFrame> sent_;
  std::vector<CanFrame> inbox_;  // heard, not yet received
  bool running_ = false;
  bool active_ = false;
  bool probing_ = false;  // a probe went: nothing more until listening again
  uint32_t bitrate_ = 0;
  uint32_t busErrors_ = 0;
  TxOutcome txOutcome_ = TxOutcome::Pending;
  std::vector<uint32_t> times_;  // requests in the last second
  uint32_t now_ = 0;
  uint32_t seed_ = 1;
  uint32_t polledId_ = 0;
  uint32_t freshAt_[VehicleLink::kChannels];
  uint32_t didFreshAt_[config::kDidSlots];

 public:
  FakeCar(const FakeCar&) = delete;
  FakeCar& operator=(const FakeCar&) = delete;
};

// The binding PROFILE <name> saves while `vin`'s car is connected.
inline ProfileBinding bind(const char* profile, const std::string& vin) {
  ProfileBinding b;
  snprintf(b.profile, sizeof(b.profile), "%s", profile);
  snprintf(b.vin, sizeof(b.vin), "%s", vin.c_str());
  return b;
}

// A link and the fake car it runs against, with the saved binding (none:
// obd2 everywhere).
struct Run {
  explicit Run(std::vector<EcuModel> ecus, ProfileBinding b = {})
      : binding(b), car(std::move(ecus)), bus(car, car, car, summary, binding), link(bus.link()) {}
  ObdSummary summary = {};
  ProfileBinding binding;
  FakeCar car;
  ObdBus bus;
  VehicleLink& link;
};

// What the firmware must never do on any bus.
inline void expectBusSafe(const FakeCar& car, const char* name) {
  const Stats& s = car.stats;
  if (s.sentListening || s.wrongRateSends || s.badProbes || s.afterProbeSends || s.noSupplyStarts) {
    printf("%s: sent listening %u, wrong rate %u, bad probes %u, after a probe %u, started with no 12V %u\n", name,
           s.sentListening, s.wrongRateSends, s.badProbes, s.afterProbeSends, s.noSupplyStarts);
    assert(false);
  }
}

// What every car must get, whatever else happens.
inline void expectSafe(const Run& r, const char* name) {
  const Stats& s = r.car.stats;
  for (const std::string& p : r.car.problems) printf("%s: %s\n", name, p.c_str());
  if (s.busyRequests || s.maxPerSecond > kMaxPerSecond || s.tooManyPids || s.tooManyDids ||
      s.strayFlowControls || s.wrongValues) {
    printf("%s: busy %u, most a second %u, too many PIDs %u DIDs %u, stray flow control %u, wrong values %u\n",
           name, s.busyRequests, s.maxPerSecond, s.tooManyPids, s.tooManyDids, s.strayFlowControls, s.wrongValues);
    assert(false);
  }
  expectBusSafe(r.car, name);
}

// Each channel fresh within `ms` of the ECU being found, but those the ECU
// doesn't support, which never are.
inline void expectFreshWithin(const Run& r, uint32_t ms, std::vector<uint8_t> unsupported) {
  const uint32_t found = r.car.stats.foundAtMs;
  assert(found != kNever);
  const link::PollTable& table = r.link.table();
  for (size_t i = 0; i < table.count; i++) {
    const ObdChannelView& v = r.summary.channels[i];
    bool expected = true;
    for (uint8_t pid : unsupported) expected = expected && table.decoders[i]->pid != pid;
    const uint32_t at = r.car.freshAt(i);
    if (expected != (at != kNever) || (expected && at - found > ms)) {
      printf("%s (PID %02X): fresh at %d ms, found at %u\n", v.name, v.pid, at == kNever ? -1 : int(at), found);
      assert(false);
    }
  }
}

}  // namespace fake
}  // namespace gnimu
