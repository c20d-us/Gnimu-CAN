// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

// Finding the ECU to poll and polling it: discovery (Mode 0x01 PID 0x00 to
// everyone), the VIN (Mode 0x09 PID 02) and with it the session's vehicle
// profile (src/vehicles, core/Vin.h), Mode 0x01 polling (core/ObdPoller.h)
// and the profile's 0x22 polling (core/DidPoller.h) on one schedule
// (core/PollTicks.h), and the console lines about them. No hardware: it sends frames and logs lines
// through a LinkPort, and App (or a host test's fake car) gives it the
// frames heard and the time.
//
// App keeps what decides when to ask: the bus search, the gateway probe, the
// run state, and the controller (listen-only or active). The sequence, from
// App's side:
//   restart(now)              traffic confirmed: discovery is due at once
//   due(now) -> discover()    App has put the controller in active mode
//   onFrame() for every frame heard, update() every can job, tick() every poll tick
//   update() returns EcuFound (VIN read, profile chosen, polling from here),
//   NoEcu (App goes back to listening), or VehicleLost (back to waiting)
//   stop()                    CAN off, or the bus went quiet

#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "../core/CanFrame.h"
#include "../core/DeviceStatus.h"
#include "../core/DidPoller.h"
#include "../core/IsoTp.h"
#include "../core/Obd2.h"
#include "../core/Obd2Pids.h"
#include "../core/ObdDiscovery.h"
#include "../core/ObdPoller.h"
#include "../core/PollTicks.h"
#include "../core/Report.h"
#include "../core/RepeatLog.h"
#include "../core/Uds.h"
#include "../core/VehicleActivity.h"
#include "../core/Vin.h"
#include "../protocol/frame_v1.h"
#include "../vehicles/Profiles.h"
#include "SystemConfig.h"

namespace gnimu {

// What VehicleLink needs from outside: sending a frame, and a console line.
class LinkPort {
 public:
  // False if the frame couldn't be queued.
  virtual bool send(const CanFrame& f) = 0;
  virtual void log(const char* line) = 0;

 protected:
  ~LinkPort() = default;
};

// What an update or a discovery came to, for App's run state.
enum class LinkEvent : uint8_t {
  None,
  NoEcu,        // discovery over with no ECU to poll: asked again when due()
  EcuFound,     // VIN read, profile chosen: polling from now on
  VehicleLost,  // the polled ECU stopped answering: discovery again when due()
};

namespace link {

// A profile's OBD channels: its Mode 0x01 polls (Config.h's kObdPolls with
// its changes), each with its decoder, then a slot for each helper PID
// (core/Obd2Pids.h), polled only when a channel subtracts it. Slots past
// `count` are unused (no PID, never asked).
constexpr size_t kChannels = config::kObdChannelCount;
struct PollTable {
  PollChannelConfig channels[kChannels];
  const obd2::PidDecoder* decoders[kChannels];
  const obd2::PidDecoder* alts[kChannels];  // the second-choice PID's decoder, or nullptr
  bool fills[kChannels];      // fills its frame field (helpers don't)
  size_t minus[kChannels];    // the helper channel subtracted; kChannels for none
  uint8_t wanted[kChannels];  // enabled PIDs in table order: what discovery looks for
  size_t wantedCount;
  size_t count;               // the polls, then the helpers
  size_t rpm;                 // the engine-speed channel; kChannels if there's none
  size_t didMinus[config::kDidSlots];  // each DID's subtracted helper channel; kChannels for none
  size_t didRpm;              // the engine-speed DID, if RPM comes over 0x22; kDidSlots if not
};

// The helper channel for `pid`, or kChannels.
inline size_t helperChannel(const PollTable& t, uint8_t pid) {
  for (size_t i = 0; i < t.count; i++)
    if (!t.fills[i] && t.decoders[i] && t.decoders[i]->pid == pid) return i;
  return kChannels;
}

// The table for `profile` on a tick of `tickMs`: each channel's period in ms.
inline void buildPollTable(const vehicle::Profile& profile, PollTable& p, uint32_t tickMs) {
  p = PollTable();
  p.rpm = kChannels;
  config::ObdPoll polls[vehicle::kMaxObdPolls] = {};
  const size_t n = vehicle::obdPolls(profile, polls);
  for (size_t i = 0; i < kChannels; i++) p.minus[i] = kChannels;
  for (size_t h = 0; h < obd2::kHelperDecoderCount; h++) {
    p.decoders[n + h] = &obd2::kHelperDecoders[h];
    p.channels[n + h] = {obd2::kHelperDecoders[h].pid, 0, obd2::kHelperDecoders[h].length};
  }
  p.count = n + obd2::kHelperDecoderCount;
  const uint32_t helperMs = config::helperEvery(tickMs) * tickMs;
  for (size_t i = 0; i < n; i++) {
    const obd2::PidDecoder* d = obd2::decoderFor(polls[i].field);
    const uint32_t period = polls[i].every * tickMs;
    p.decoders[i] = d;
    p.alts[i] = obd2::altFor(d->field);
    p.channels[i] = {d->pid, period, d->length};
    p.fills[i] = true;
    if (period > 0) p.wanted[p.wantedCount++] = d->pid;
    if (d->field == gnimu_frame::v1::Field::EngineSpeed) p.rpm = i;
    if (d->minusPid == 0) continue;
    p.minus[i] = helperChannel(p, d->minusPid);
    if (period > 0 && p.minus[i] < kChannels) p.channels[p.minus[i]].periodMs = helperMs;
  }
  // The DIDs' subtracted values: helpers too, polled while any DID needs one.
  for (size_t i = 0; i < config::kDidSlots; i++) p.didMinus[i] = kChannels;
  p.didRpm = config::kDidSlots;
  for (size_t i = 0; i < profile.dids.count && i < config::kDidSlots; i++) {
    if (profile.dids[i].field == gnimu_frame::v1::Field::EngineSpeed) p.didRpm = i;
    if (profile.dids[i].minusPid == 0) continue;
    p.didMinus[i] = helperChannel(p, profile.dids[i].minusPid);
    if (p.didMinus[i] < kChannels) p.channels[p.didMinus[i]].periodMs = helperMs;
  }
}

// How often the schedule asks for a profile's DID `i`, on a tick of `tickMs`.
inline uint32_t didPeriodMs(const vehicle::Profile& profile, size_t i, uint32_t tickMs) {
  return profile.dids[i].every * tickMs;
}

// How long a channel's value counts as fresh: kStalePeriods of its period,
// and never less than kChannelStaleMs.
inline uint32_t staleAfterMs(uint32_t periodMs) {
  return periodMs * config::kStalePeriods > config::kChannelStaleMs ? periodMs * config::kStalePeriods
                                                                    : config::kChannelStaleMs;
}

}  // namespace link

class VehicleLink {
 public:
  static constexpr size_t kChannels = link::kChannels;

  // `summary` is App's: the reports and the frame read it. VehicleLink fills
  // everything in it but `activity`. `binding` is the saved profile binding,
  // checked each time a car is found.
  VehicleLink(LinkPort& port, ObdSummary& summary, const ProfileBinding& binding)
      : port_(port),
        summary_(summary),
        binding_(binding),
        discovery_({config::kObdReplyTimeoutMs, config::kDiscoveryRetryMs}),
        // Before the schedule: the request cap as a minimum gap, 1 ms under
        // so the can job's tick jitter can't make a request wait a whole
        // extra tick.
        poller_(table_.channels,
                {config::kObdReplyTimeoutMs, 1000 / config::kMaxObdRequestsPerSec - 1, config::kSilentAfterTimeouts,
                 config::kSilentRetryMs, config::kAskEveryoneAfterTimeouts,
                 static_cast<uint8_t>(config::kObdMaxPidsPerRequest), config::kBundleFallBackAfter}),
        didPoller_(nullptr, 0,
                   {config::kObdReplyTimeoutMs, config::kSilentRetryMs, config::kDidSilentAfter,
                    config::kDidFallBackAfter}),
        // On the schedule: the request cap as requests per tick.
        ticks_(poller_, didPoller_,
               {vehicle::kObd2.tickMs, static_cast<uint8_t>(config::kObdMaxPidsPerRequest), 1,
                static_cast<uint8_t>(config::maxRequestsPerTick(vehicle::kObd2.tickMs))}) {
    // Until a car is found: obd2's tables, for discovery and the reports.
    setTick(vehicle::boundProfile(binding).tickMs);
  }

  // The poll tick: the bound profile's, from boot (App sets it once the
  // binding is loaded, with the poll job's period). Every session's periods
  // are in it.
  void setTick(uint32_t tickMs) {
    tickMs_ = tickMs;
    ticks_.setTick(tickMs, static_cast<uint8_t>(config::maxRequestsPerTick(tickMs)));
    useProfile(*profile_);
  }
  uint32_t tickMs() const { return tickMs_; }

  // Traffic confirmed: discovery is due at once.
  void restart(uint32_t nowMs) {
    discovery_.restart(nowMs);
    noEcuLog_.reset();
  }

  // Time to ask for the ECUs again (not while asking, or polling).
  bool due(uint32_t nowMs) const { return step_ == Step::Idle && discovery_.due(nowMs); }

  // Asks every ECU for its PID 0x00 bitmap, at `bitrate` (for the log). App
  // has the controller in active mode. NoEcu if the request couldn't go;
  // otherwise None, and update() collects the replies.
  LinkEvent discover(uint32_t nowMs, uint32_t bitrate) {
    rate_ = bitrate;
    step_ = Step::Discovering;
    discovery_.begin(nowMs);
    // Not queued: the round ends at once with no replies, and backs off.
    if (!port_.send(obd2::mode01Request(0x00))) return finishDiscovery(nowMs);
    return LinkEvent::None;
  }

  // CAN off, or the bus went quiet: whatever was found goes.
  void stop() {
    step_ = Step::Idle;
    didPoller_.stop();
    ticks_.stop();
    summary_.ecuFound = false;
    summary_.nothingToPoll = false;
    summary_.answeredEcus = 0;
  }

  // Finding the ECU: discovery, then its VIN.
  bool discovering() const { return step_ == Step::Discovering || step_ == Step::ReadingVin; }
  bool polling() const { return step_ == Step::Polling; }
  // The VIN the car gave this session; "" for none, or no car found yet.
  const char* vin() const { return vin_; }
  // The profile this session runs (obd2 until a car is found), and its Mode
  // 0x01 table.
  const vehicle::Profile& profile() const { return *profile_; }
  const link::PollTable& table() const { return table_; }

  // Every frame heard. True if it was this link's: a discovery or VIN reply,
  // or anything while polling.
  bool onFrame(const CanFrame& f, uint32_t nowMs) {
    if (step_ == Step::ReadingVin) {
      // Only the chosen ECU's reply; any other answering the functional
      // request is left to give up.
      if (f.id != responseId_ || f.extended || vinDone_) return true;
      switch (vinRx_.frame(f.data, f.len)) {
        case VinRx::Step::SendFlowControl:
          port_.send(obd2::flowControl(responseId_ - 8));
          break;
        case VinRx::Step::Complete:
          vin::parse(vinRx_.payload(), vinRx_.length(), vin_);
          vinDone_ = true;
          break;
        case VinRx::Step::Failed:
          vinDone_ = true;
          break;
        case VinRx::Step::More:
          break;
      }
      return true;
    }
    if (step_ == Step::Polling) {
      // The DID poller's frames (DidPoller::wants) go only to it: a 0x22
      // reply must never count against Mode 0x01.
      CanFrame fc;
      if (didPoller_.wants(f)) {
        didPoller_.onFrame(f, nowMs);
        if (didPoller_.takeFlowControl(fc)) port_.send(fc);
        return true;
      }
      poller_.onFrame(f, nowMs);
      // A reply's first frame: the rest follows once the ECU has flow control.
      if (poller_.takeFlowControl(fc)) port_.send(fc);
      return true;
    }
    if (step_ != Step::Discovering) return false;
    obd2::Mode01Reply r;
    if (obd2::parseMode01Reply(f, 0x00, r) && r.len == 4) {
      discovery_.reply(r.ecu, (static_cast<uint32_t>(r.data[0]) << 24) | (static_cast<uint32_t>(r.data[1]) << 16) |
                                  (static_cast<uint32_t>(r.data[2]) << 8) | r.data[3]);
    }
    return true;
  }

  // Every can job, after the frames: discovery's replies collected, the VIN
  // waited for, or polling's timeouts, log lines, and the next request.
  LinkEvent update(uint32_t nowMs) {
    if (step_ == Step::ReadingVin) {
      if (!vinDone_ && nowMs - vinSentMs_ < config::kVinReplyMs) return LinkEvent::None;
      // No VIN yet (no reply, or one that didn't parse): asked again, up to
      // kVinAttempts in all.
      if (vin_[0] == '\0' && vinAttempts_ < config::kVinAttempts) {
        askVin(nowMs);
        return LinkEvent::None;
      }
      return startSession(nowMs);
    }
    if (step_ != Step::Polling) {
      refresh(nowMs);
      if (step_ == Step::Discovering && discovery_.collected(nowMs)) return finishDiscovery(nowMs);
      return LinkEvent::None;
    }
    poller_.checkTimeout(nowMs);
    didPoller_.checkTimeout(nowMs);
    if (poller_.takeSwitchedToEveryone()) {
      // Remembered for the rest of the boot: the same car, the same gateway.
      askEveryone_ = true;
      summary_.requestId = poller_.sendId();
      log("OBD: no replies to requests sent to 0x%03lX - asking everyone (0x%03lX) instead",
          static_cast<unsigned long>(poller_.requestId()), static_cast<unsigned long>(poller_.sendId()));
    }
    if (poller_.checkAnswered()) {
      // Multi-PID requests failed, one PID alone was answered: is the
      // engine running? RPM says, from whichever source fills it (over 0x22,
      // still polled until the fall back); with none, the answer is enough.
      refresh(nowMs);
      float rpm = 0.0f;
      const bool running = !hasRpm() || (rpmFresh(rpm) && rpm >= config::kEngineRunningMinRpm);
      poller_.settleCheck(running);
      if (!running) {
        log("OBD: multi-PID requests failed with the engine stopped (%ld rpm) - keeping them",
            static_cast<long>(rpm));
      }
    }
    if (poller_.takeFellBack()) {
      log("OBD: multi-PID requests failed %u times in a row (%s), one PID alone answered - one PID per request "
          "until the car is found again",
          static_cast<unsigned>(config::kBundleFallBackAfter), bundleFaultText(poller_.bundleStats().fault));
    }
    logSupport();
    manageDids();
    refresh(nowMs);
    // A reply of either kind keeps the car: the ECU is still there.
    uint32_t silentMs = poller_.silentForMs(nowMs);
    if (didPoller_.active() && didPoller_.silentForMs(nowMs) < silentMs) silentMs = didPoller_.silentForMs(nowMs);
    if (silentMs >= config::kVehicleLostMs) {
      log("OBD: no replies for %lu s - waiting for the vehicle",
          static_cast<unsigned long>(config::kVehicleLostMs / 1000));
      step_ = Step::Idle;
      summary_.ecuFound = false;
      didPoller_.stop();
      ticks_.stop();
      return LinkEvent::VehicleLost;
    }
    // One request in flight between them: the tick's, in its order, once
    // the schedule runs; before that, the bitmaps and the first replies.
    CanFrame request;
    if (ticks_.started() ? ticks_.next(nowMs, request) : poller_.next(nowMs, request)) port_.send(request);
    return LinkEvent::None;
  }

  // The schedule's tick, every tickMs while polling: it starts at the
  // first tick once the ECU has answered and every channel's support is
  // known, and each tick plans its requests (core/PollTicks.h).
  void tick(uint32_t nowMs) {
    if (step_ != Step::Polling) return;
    if (!ticks_.started() && poller_.ready()) startSchedule(nowMs);
    ticks_.tick(nowMs);
  }

  // Copies what polling knows into the summary, for the reports and the frame.
  void refresh(uint32_t nowMs) {
    const link::PollTable& t = table_;
    summary_.profile = profile_->name;
    summary_.channelCount = static_cast<uint8_t>(t.count);
    for (size_t i = 0; i < t.count; i++) {
      const PollChannel& c = poller_.channel(i);
      // The second-choice PID's decoder, when the channel is asking for it.
      const obd2::PidDecoder* alt = t.alts[i];
      const obd2::PidDecoder& d = alt && c.pid == alt->pid ? *alt : *t.decoders[i];
      ObdChannelView& v = summary_.channels[i];
      v.name = d.name;
      v.unit = d.unit;
      v.pid = c.pid;
      v.state = c.state;
      v.periodMs = c.targetPeriodMs;
      v.requests = c.requests;
      v.replies = c.replies;
      v.timeouts = c.timeouts;
      v.skipped = ticks_.skipped(RequestKind::Mode01, i);
      v.replyAvgMs = c.replies ? c.replyMsTotal / c.replies : 0;
      v.replyMaxMs = c.replyMsMax;
      v.ageMs = c.valid ? nowMs - c.lastReplyMs : 0;
      v.fresh = summary_.ecuFound && c.valid && v.ageMs <= link::staleAfterMs(c.targetPeriodMs);
      v.value = c.valid ? obd2::decode(d, c.data) : 0.0f;
      subtract(t.minus[i], nowMs, v.fresh, v.value);
    }
    summary_.bundles = poller_.bundleStats();
    summary_.bundling = config::kObdMaxPidsPerRequest > 1;
    summary_.ticking = ticks_.started();
    summary_.tickMs = tickMs_;
    summary_.ticks = ticks_.stats();
    summary_.didCount = static_cast<uint8_t>(profile_->dids.count);
    summary_.didActive = didPoller_.active();
    summary_.didsPerRequest = profile_->ecu.didsPerRequest;
    summary_.didStats = didPoller_.stats();
    for (size_t i = 0; i < profile_->dids.count; i++) {
      const DidChannel& c = didPoller_.channel(i);
      const uds::DidDecoder& d = profile_->dids[i];
      DidChannelView& v = summary_.dids[i];
      v.name = d.name;
      v.unit = d.unit;
      v.did = d.did;
      v.state = c.state;
      v.periodMs = link::didPeriodMs(*profile_, i, tickMs_);
      v.requests = c.requests;
      v.replies = c.replies;
      v.misses = c.misses;
      v.skipped = ticks_.skipped(RequestKind::Did, i);
      v.replyAvgMs = c.replies ? c.replyMsTotal / c.replies : 0;
      v.replyMaxMs = c.replyMsMax;
      v.ageMs = c.valid ? nowMs - c.lastReplyMs : 0;
      v.fresh = summary_.ecuFound && didPoller_.active() && c.valid && v.ageMs <= link::staleAfterMs(v.periodMs);
      v.value = c.valid ? uds::decode(d, c.data) : 0.0f;
      subtract(t.didMinus[i], nowMs, v.fresh, v.value);
    }
  }

  // Engine speed, from whichever source fills it this session (a Mode 0x01
  // channel, or a 0x22 DID), as of the last refresh(); true when it's fresh.
  bool rpmFresh(float& rpm) const {
    if (table_.rpm < kChannels) {
      const ObdChannelView& v = summary_.channels[table_.rpm];
      rpm = v.value;
      return v.fresh;
    }
    if (table_.didRpm < config::kDidSlots) {
      const DidChannelView& v = summary_.dids[table_.didRpm];
      rpm = v.value;
      return v.fresh;
    }
    return false;
  }
  // Whether this session's profile reads engine speed at all.
  bool hasRpm() const { return table_.rpm < kChannels || table_.didRpm < config::kDidSlots; }

  // The fresh values, from the last refresh(), into a frame.
  void encode(gnimu_frame::v1::Encoder& enc) const {
    for (size_t i = 0; i < table_.count; i++) {
      const ObdChannelView& v = summary_.channels[i];
      if (v.fresh && table_.fills[i]) enc.set(table_.decoders[i]->field, v.value);
    }
    for (size_t i = 0; i < profile_->dids.count; i++) {
      const DidChannelView& v = summary_.dids[i];
      if (v.fresh) enc.set(profile_->dids[i].field, v.value);
    }
  }

 private:
  enum class Step : uint8_t { Idle, Discovering, ReadingVin, Polling };
  using VinRx = IsoTpReceiver<vin::kMaxReplyBytes>;

  // A console line, formatted as Console::log formats it.
  void log(const char* fmt, ...) __attribute__((format(printf, 2, 3))) {
    char buf[160];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    port_.log(buf);
  }

  // A difference: helper channel `m` (kChannels: none) subtracted, and fresh
  // only while the helper is too.
  void subtract(size_t m, uint32_t nowMs, bool& fresh, float& value) const {
    if (m >= kChannels) return;
    const PollChannel& h = poller_.channel(m);
    const bool helperFresh = h.valid && nowMs - h.lastReplyMs <= link::staleAfterMs(h.targetPeriodMs);
    fresh = fresh && helperFresh;
    if (h.valid) value -= obd2::decode(*table_.decoders[m], h.data);
  }

  // The session's profile: its tables into the pollers.
  void useProfile(const vehicle::Profile& p) {
    profile_ = &p;
    link::buildPollTable(p, table_, tickMs_);
    poller_.setChannels(table_.channels);
    for (size_t i = 0; i < table_.count; i++) {
      const obd2::PidDecoder* alt = table_.alts[i];
      if (alt) poller_.setAlternate(i, alt->pid, alt->length);
    }
    // Before falling back to one PID per request, one PID asked alone says
    // whether the ECU still answers: RPM if Mode 0x01 polls it (its value
    // then says whether the engine is running), else the first scheduled.
    poller_.setCheckChannel(table_.rpm);
    didPoller_.setTables(p.dids.items, p.dids.count);
    ticks_.setDidsPerRequest(p.ecu.didsPerRequest);
    summary_.profile = p.name;
  }

  LinkEvent finishDiscovery(uint32_t now) {
    step_ = Step::Idle;
    // What discovery looks for: obd2's PIDs, the ones any car may have.
    useProfile(vehicle::kObd2);
    const EcuChoice c = discovery_.finish(table_.wanted, table_.wantedCount, now);
    summary_.answeredEcus = c.answered;
    // A round that found nothing, the same every 5 s: logged the first time,
    // on a change, then once a minute (core/RepeatLog.h).
    enum : uint8_t { kNoAnswer = 1, kNothingToPoll };
    if (c.answered == 0) {
      if (noEcuLog_.see(kNoAnswer)) {
        log("OBD: no ECU answered at %lu kbit/s (try %lu) - asking again in %lu s",
            static_cast<unsigned long>(rate_ / 1000), static_cast<unsigned long>(discovery_.failures()),
            static_cast<unsigned long>(discovery_.retryInMs() / 1000));
      }
      return LinkEvent::NoEcu;
    }
    const bool logRound = c.chosen || noEcuLog_.see(kNothingToPoll);
    if (c.chosen) noEcuLog_.reset();
    char ids[obd2::kResponseIdsTextMax];
    obd2::formatResponseIds(ids, sizeof(ids), c.answered);
    if (logRound) log("OBD: answered: %s", ids);
    // What each answering ECU offers, once a boot: the same car each time.
    if (!bitmapsLogged_) {
      bitmapsLogged_ = true;
      for (uint8_t e = 0; e < 8; e++)
        if (c.answered & (1u << e)) logBitmap(obd2::kFirstResponseId + e, 0x00, discovery_.bitmap(e));
    }

    if (!c.chosen) {
      // Nothing to ask for: stay waiting, and ask again in 5 s (kDiscoveryRetryMs).
      if (logRound) {
        log("OBD: no ECU supports the polled PIDs (try %lu) - asking again in %lu s \xE2\x9D\x8C",
            static_cast<unsigned long>(discovery_.failures()),
            static_cast<unsigned long>(discovery_.retryInMs() / 1000));
      }
      summary_.nothingToPoll = true;
      return LinkEvent::NoEcu;
    }

    // The VIN next, asked of everyone (gateways pass that), taking only the
    // chosen ECU's reply; then the session's profile, and polling.
    responseId_ = obd2::kFirstResponseId + c.ecu;
    supportBitmap_ = c.bitmap;
    step_ = Step::ReadingVin;
    vin_[0] = '\0';
    vinAttempts_ = 0;
    askVin(now);
    return LinkEvent::None;
  }

  // Asks everyone for the VIN; update() waits for it, and asks again if it
  // doesn't come.
  void askVin(uint32_t now) {
    vinAttempts_++;
    vinDone_ = false;
    vinRx_.reset();
    vinSentMs_ = now;
    if (!port_.send(vin::request(obd2::kFunctionalRequestId))) vinDone_ = true;
  }

  // The VIN read, or not: the session's profile, and polling.
  LinkEvent startSession(uint32_t now) {
    const uint32_t responseId = responseId_;
    if (vin_[0] != '\0') {
      log("OBD: VIN %s", vin_);
    } else {
      log("OBD: no VIN from 0x%03lX (asked %u times)", static_cast<unsigned long>(responseId),
          static_cast<unsigned>(vinAttempts_));
    }
    const vehicle::Profile* bound = binding_.bound() ? vehicle::find(binding_.profile) : nullptr;
    const SessionReason reason = bound ? chooseSession(binding_, vin_) : SessionReason::Unbound;
    useProfile(reason == SessionReason::Match ? *bound : vehicle::kObd2);
    summary_.profileReason = reason;
    memcpy(summary_.vin, vin_, sizeof(summary_.vin));
    memcpy(summary_.bound, binding_.profile, sizeof(summary_.bound));
    if (bound && reason != SessionReason::Match) {
      log("Vehicle profile: %s (%s, bound to %s)", profile_->name, sessionReasonText(reason), bound->name);
    } else {
      log("Vehicle profile: %s (%s)", profile_->name, sessionReasonText(reason));
    }
    // An ECU's physical request ID is its response ID minus 8.
    const uint32_t requestId = responseId - 8;
    const bool everyone = askEveryone_ || (profile_->ecu.functional && profile_->ecu.requestId == 0);
    poller_.start(requestId, supportBitmap_, now, everyone);
    didPoller_.stop();  // starts with the schedule
    ticks_.stop();
    step_ = Step::Polling;
    log("OBD: ECU 0x%03lX chosen, polling via 0x%03lX \xE2\x9C\x85", static_cast<unsigned long>(responseId),
        static_cast<unsigned long>(poller_.sendId()));
    supportLogged_ = false;
    logSupport();
    summary_.ecuFound = true;
    summary_.nothingToPoll = false;
    summary_.responseId = responseId;
    summary_.requestId = poller_.sendId();
    return LinkEvent::EcuFound;
  }

  // Once every channel's support is known (the later bitmaps read), which are
  // polled, once per vehicle session.
  void logSupport() {
    if (supportLogged_ || !poller_.supportKnown()) return;
    supportLogged_ = true;
    // The chosen ECU's later bitmaps, those read, once a boot.
    if (!laterBitmapsLogged_) {
      laterBitmapsLogged_ = true;
      for (unsigned base = 0x20; base < 0x100; base += 0x20) {
        uint32_t bitmap = 0;
        if (poller_.laterBitmap(static_cast<uint8_t>(base), bitmap))
          logBitmap(poller_.requestId() + 8, static_cast<uint8_t>(base), bitmap);
      }
    }
    for (size_t i = 0; i < table_.count; i++) {
      const PollChannel& ch = poller_.channel(i);
      if (ch.state == ChannelState::Off) continue;
      log("OBD: PID %02X %s %s", static_cast<unsigned>(ch.pid), table_.decoders[i]->name,
          ch.asked() ? "supported \xE2\x9C\x85" : "not supported - not polled \xE2\x9D\x8C");
    }
  }

  // A support bitmap and the PIDs it lists, a console line at a time.
  void logBitmap(uint32_t responseId, uint8_t base, uint32_t bitmap) {
    char text[obd2::kSupportLinesMax];
    const size_t len = obd2::formatSupportLines(text, sizeof(text), responseId, base, bitmap, kReportLineColumns);
    for (size_t start = 0, i = 0; i < len; i++) {
      if (text[i] != '\n') continue;
      log("%.*s", static_cast<int>(i - start), text + start);
      start = i + 1;
    }
  }

  // The schedule, at the first tick once support is known: the 0x22 DIDs
  // start with it, and the log says which channels go how often.
  void startSchedule(uint32_t nowMs) {
    if (profile_->dids.count > 0) {
      didPoller_.start(didRequestId(), didSendId(), nowMs);
      for (size_t i = 0; i < profile_->dids.count; i++) didLogged_[i] = didPoller_.channel(i).state;
      log("UDS: 0x22 polling via 0x%03lX, asking for each DID alone first", static_cast<unsigned long>(didSendId()));
    }
    const uint32_t busiest = ticks_.start();
    log("Polling: a tick every %lu ms, the busiest with %lu requests", static_cast<unsigned long>(tickMs_),
        static_cast<unsigned long>(busiest));
    // One line per period, fastest first, Mode 0x01 PIDs then DIDs.
    uint32_t shown = 0;
    for (;;) {
      uint32_t every = 0;
      for (size_t i = 0; i < kChannels + config::kDidSlots; i++) {
        const uint32_t e = i < kChannels ? ticks_.every(RequestKind::Mode01, i)
                                         : ticks_.every(RequestKind::Did, i - kChannels);
        if (e > shown && (every == 0 || e < every)) every = e;
      }
      if (every == 0) return;
      char names[160];
      size_t len = 0;
      names[0] = '\0';
      for (size_t i = 0; i < table_.count && len < sizeof(names); i++) {
        if (ticks_.every(RequestKind::Mode01, i) != every) continue;
        const int w = snprintf(names + len, sizeof(names) - len, "%s%s", len ? ", " : "", table_.decoders[i]->name);
        if (w > 0) len += static_cast<size_t>(w);
      }
      for (size_t i = 0; i < profile_->dids.count && len < sizeof(names); i++) {
        if (ticks_.every(RequestKind::Did, i) != every) continue;
        const int w = snprintf(names + len, sizeof(names) - len, "%sDID %04X %s", len ? ", " : "",
                               static_cast<unsigned>(profile_->dids[i].did), profile_->dids[i].name);
        if (w > 0) len += static_cast<size_t>(w);
      }
      log("Polling: every %lu ms: %s", static_cast<unsigned long>(every * tickMs_), names);
      shown = every;
    }
  }

  // The profile's ECU entry: its own request ID, or Mode 0x01's ECU; asked
  // directly, everyone (0x7DF) when it says so, or wherever Mode 0x01 asks.
  uint32_t didRequestId() const { return profile_->ecu.requestId ? profile_->ecu.requestId : poller_.requestId(); }
  uint32_t didSendId() const {
    if (profile_->ecu.functional) return obd2::kFunctionalRequestId;
    return profile_->ecu.requestId ? profile_->ecu.requestId : poller_.sendId();
  }

  // The profile's 0x22 polling, once started: where it sends, and its log
  // lines.
  void manageDids() {
    if (!didPoller_.active()) return;
    didPoller_.setSendId(didSendId());
    // Each DID joining or leaving the rotation.
    for (size_t i = 0; i < profile_->dids.count; i++) {
      const DidChannel& c = didPoller_.channel(i);
      const bool wasIn = didLogged_[i] == ChannelState::Polling || didLogged_[i] == ChannelState::Silent;
      const bool logged = didLogged_[i] == c.state || (wasIn && c.asked());
      if (logged) continue;
      didLogged_[i] = c.state;
      const char* name = profile_->dids[i].name;
      if (c.asked()) {
        log("UDS: DID %04X %s answered - polling \xE2\x9C\x85", static_cast<unsigned>(c.did), name);
      } else if (c.state == ChannelState::Refused) {
        log("UDS: DID %04X %s refused by the ECU - not polled \xE2\x9D\x8C", static_cast<unsigned>(c.did), name);
      } else {
        log("UDS: DID %04X %s unanswered - asking for it alone every %lu s \xE2\x9D\x8C",
            static_cast<unsigned>(c.did), name, static_cast<unsigned long>(config::kSilentRetryMs / 1000));
      }
    }
    if (didPoller_.takeFellBack()) {
      log("UDS: requests for several DIDs failed %u times in a row - one DID per request until the car is found "
          "again",
          static_cast<unsigned>(config::kDidFallBackAfter));
    }
  }

  LinkPort& port_;
  ObdSummary& summary_;
  const ProfileBinding& binding_;
  // The session's profile (obd2 until a car is found) and its Mode 0x01
  // table. Before the pollers: they're built from it.
  const vehicle::Profile* profile_ = &vehicle::kObd2;
  link::PollTable table_ = {};
  uint32_t tickMs_ = vehicle::kObd2.tickMs;  // the poll tick: the bound profile's
  // Finding the ECU to poll: every reply to one request, then a choice
  // (core/ObdDiscovery.h).
  ObdDiscovery discovery_;
  // The OBD channels: the profile's Mode 0x01 polls, then helper PIDs.
  ObdPoller<config::kObdChannelCount> poller_;
  // The profile's 0x22 DIDs.
  DidPoller<config::kDidSlots> didPoller_;
  // The one schedule both follow, once support is known.
  PollTicks<config::kObdChannelCount, config::kDidSlots> ticks_;
  uint32_t rate_ = 0;  // the bit rate discovery asked at, for its log line
  Step step_ = Step::Idle;
  // The ECU discovery chose, while its VIN is read.
  uint32_t responseId_ = 0;
  uint32_t supportBitmap_ = 0;
  VinRx vinRx_;
  uint32_t vinSentMs_ = 0;
  bool vinDone_ = false;  // the reply is in, or failed
  uint8_t vinAttempts_ = 0;  // times asked this session
  char vin_[vin::kLength + 1] = {};
  ChannelState didLogged_[config::kDidSlots] = {};  // each DID's state, as last logged
  bool supportLogged_ = false;  // this session's supported channels have been logged
  bool bitmapsLogged_ = false;  // the answering ECUs' PID 0x00 bitmaps: logged once a boot
  bool laterBitmapsLogged_ = false;  // ... and the chosen ECU's later ones
  bool askEveryone_ = false;    // the ECU answers only requests to 0x7DF: found this boot
  RepeatLog noEcuLog_{config::kRepeatLogEvery};  // which rounds that found nothing are logged
};

}  // namespace gnimu
