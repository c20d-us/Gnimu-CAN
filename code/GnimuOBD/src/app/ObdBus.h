// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

// Everything the firmware does on the CAN bus (docs/architecture.md,
// Bring-up), through a CanRx and a CanTx (core/CanIo.h) so the host tests run
// it as the firmware does.
//
// The controller is active only at a rate confirmed by clean traffic or by a
// probe the car answered, or for a gateway probe's one single-shot frame.

#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>

#include "../core/BusSearch.h"
#include "../core/CanIo.h"
#include "../core/DeviceStatus.h"
#include "../core/Obd2.h"
#include "../core/ProbePolicy.h"
#include "../core/RepeatLog.h"
#include "SystemConfig.h"
#include "VehicleLink.h"

namespace gnimu {

// What an update came to, for App's run state.
enum class BusEvent : uint8_t {
  None,
  VehicleFound,  // an ECU answers: polling from now on
  VehicleLost,   // the polled ECU stopped answering, or the 12V supply went
};

class ObdBus {
 public:
  // `summary` and `binding` are App's; VehicleLink fills `summary`.
  ObdBus(CanRx& rx, CanTx& tx, LogPort& log, ObdSummary& summary, const ProfileBinding& binding)
      : rx_(rx),
        tx_(tx),
        log_(log),
        probe_({config::kProbeIntervalMs}),
        search_({config::kCanRateWindowMs, config::kBusSilentMs}),
        link_(tx, log, summary, binding) {}

  // Boot: starts the controller listen-only and stops it. False if it won't
  // start: a hardware fault.
  bool checkController(bool hasSupply) {
    summary_.noSupply = !hasSupply;
    if (!rx_.listen(500000)) {
      log("CAN: controller failed to start \xE2\x9D\x8C");
      return false;
    }
    rx_.stop();
    log("CAN: controller ok \xE2\x9C\x85");
    if (!hasSupply) log("CAN: no 12V supply (USB alone) - off until it arrives");
    return true;
  }

  void setTick(uint32_t tickMs) { link_.setTick(tickMs); }

  // Console C: the frame, probe and polling counts start again from zero.
  void clearStats(uint32_t nowMs) {
    summary_.framesSeen = summary_.probes = 0;
    link_.clearStats(nowMs);
  }

  // Every can job (1 ms).
  BusEvent update(uint32_t nowMs, bool hasSupply) {
    event_ = BusEvent::None;
    summary_.noSupply = !hasSupply;
    // No 12V: on USB alone, not in a car.
    if (!hasSupply) {
      if (canOn_) canOff();
      link_.refresh(nowMs);
      return event_;
    }
    if (!canOn_) canOn(nowMs);
    CanFrame f;
    while (rx_.receive(f)) {
      summary_.framesSeen++;
      search_.frame(nowMs);
      // Polling or discovery's, or else a reply to the gateway probe.
      if (link_.onFrame(f, nowMs) || step_ == Step::Idle) continue;
      obd2::Mode01Reply r;
      if (obd2::parseMode01Reply(f, 0x00, r) && r.len == 4) stepReplied_ = true;
    }

    // Polling, or collecting discovery's replies.
    const LinkEvent e = link_.update(nowMs);
    linkEvent(e, nowMs);
    if (link_.polling() || link_.discovering() || e != LinkEvent::None) return event_;
    if (step_ != Step::Idle) {
      continueProbe(nowMs);
      return event_;
    }
    // Bus errors matter only while still looking for traffic.
    const bool clean = search_.trafficRate() != 0 || rx_.status().busErrors == 0;
    switch (search_.next(nowMs, clean, probe_.due(search_.probeSilence(), nowMs))) {
      case BusAction::None:
        if (search_.trafficRate() != 0 && link_.due(nowMs)) discover(nowMs);
        break;
      case BusAction::Confirm:
        confirmTraffic(search_.rate(), nowMs);
        break;
      case BusAction::Probe:
        makeProbe(nowMs);
        break;
      case BusAction::NextWindow:
        listenAt(BusSearch::otherRate(search_.rate()), nowMs);
        break;
      case BusAction::Quiet:
        // Start over rather than keep asking a bus nobody is on.
        trafficStopped(nowMs);
        break;
    }
    return event_;
  }

  // Every poll tick.
  void tick(uint32_t nowMs) { link_.tick(nowMs); }

  VehicleLink& link() { return link_; }
  const VehicleLink& link() const { return link_; }
  const CanSummary& summary() const { return summary_; }

 private:
  // The gateway probe in progress, if any (discovery's is link_'s).
  enum class Step : uint8_t {
    Idle,
    ProbeSending,  // probe frame queued; waiting to hear it went out
    ProbeWaiting,  // probe acknowledged; waiting for an ECU's reply
  };

  void log(const char* fmt, ...) __attribute__((format(printf, 2, 3))) {
    char buf[160];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    log_.log(buf);
  }

  void canOn(uint32_t nowMs) {
    canOn_ = true;
    log("CAN: 12V supply - looking for the vehicle at 500 and 250 kbit/s");
    listenAt(500000, nowMs);
  }

  void canOff() {
    canOn_ = false;
    step_ = Step::Idle;
    link_.stop();
    rx_.stop();
    search_.restart();
    summary_.trafficBitrate = 0;
    log("CAN: no 12V supply - off until it returns");
    event_ = BusEvent::VehicleLost;
  }

  void listenAt(uint32_t bitrate, uint32_t nowMs) {
    rx_.listen(bitrate);
    search_.listen(bitrate, nowMs);
  }

  // Heard by listening, or answered a probe.
  void confirmTraffic(uint32_t bitrate, uint32_t nowMs) {
    search_.confirmed(bitrate);
    probeLog_.reset();  // traffic: the next probe's result is logged
    link_.restart(nowMs);
    summary_.trafficBitrate = bitrate;
    const CanStatus s = rx_.status();
    if (s.bitrate != bitrate || !s.listenOnly) rx_.listen(bitrate);
    log("CAN: traffic at %lu kbit/s \xE2\x9C\x85", static_cast<unsigned long>(bitrate / 1000));
  }

  // Active from here: the rate is confirmed, so transmitting at it is safe.
  void discover(uint32_t nowMs) {
    const uint32_t rate = search_.trafficRate();
    tx_.goActive(rate);
    linkEvent(link_.discover(nowMs, rate), nowMs);
  }

  void linkEvent(LinkEvent e, uint32_t nowMs) {
    switch (e) {
      case LinkEvent::None:
        return;
      case LinkEvent::NoEcu:
        // Silent again until the next discovery.
        rx_.listen(search_.trafficRate());
        return;
      case LinkEvent::EcuFound:
        // If the car is lost later, the first probe may go as soon as the
        // bus is silent.
        probe_.reset();
        probeLog_.reset();
        summary_.probes = 0;
        summary_.lastProbe = ProbeResult::None;
        event_ = BusEvent::VehicleFound;
        return;
      case LinkEvent::VehicleLost:
        summary_.trafficBitrate = 0;
        search_.vehicleLost();
        listenAt(search_.rate(), nowMs);
        event_ = BusEvent::VehicleLost;
        return;
    }
  }

  void trafficStopped(uint32_t nowMs) {
    log("CAN: no frames for %lu s - listening again", static_cast<unsigned long>(config::kBusSilentMs / 1000));
    summary_.trafficBitrate = 0;
    link_.stop();
    search_.quiet();
    listenAt(search_.rate(), nowMs);
  }

  // The one transmit at a rate not confirmed: a single-shot frame, so a
  // wrong rate puts at most one bad frame on the bus. Later updates take the
  // reply or time it out, so nothing waits inside a job.
  void makeProbe(uint32_t nowMs) {
    stepReplied_ = false;
    step_ = Step::ProbeSending;
    stepStartMs_ = nowMs;
    if (!tx_.goActive(config::kGatewayProbeBitrate) || !tx_.sendSingleShot(obd2::mode01Request(0x00)))
      finishProbe(ProbeResult::Error, nowMs);
  }

  void continueProbe(uint32_t nowMs) {
    switch (step_) {
      case Step::Idle:
        return;
      case Step::ProbeSending: {
        // A reply means the frame went out, whatever the alerts say.
        if (stepReplied_) {
          finishProbe(ProbeResult::Answered, nowMs);
          return;
        }
        const TxOutcome tx = tx_.txOutcome();
        if (tx == TxOutcome::Sent) {
          step_ = Step::ProbeWaiting;
          stepStartMs_ = nowMs;
        } else if (tx == TxOutcome::Failed || nowMs - stepStartMs_ >= config::kProbeTxConfirmMs) {
          finishProbe(ProbeResult::NoAck, nowMs);
        }
        return;
      }
      case Step::ProbeWaiting:
        if (stepReplied_) {
          finishProbe(ProbeResult::Answered, nowMs);
        } else if (nowMs - stepStartMs_ >= config::kProbeReplyMs) {
          finishProbe(ProbeResult::NoReply, nowMs);
        }
        return;
    }
  }

  void finishProbe(ProbeResult r, uint32_t nowMs) {
    step_ = Step::Idle;
    rx_.stop();
    const uint32_t rate = config::kGatewayProbeBitrate;
    probe_.record(r, stepStartMs_);  // the interval runs from when it was sent
    summary_.probes++;
    summary_.lastProbe = r;
    // The first, a change, then once a minute: the D report has the count.
    if (probeLog_.see(static_cast<uint8_t>(r))) {
      if (probeLog_.inRow() > 1) {
        log("CAN: gateway probe %lu at %lu kbit/s: still %s (%lu in a row)",
            static_cast<unsigned long>(probe_.attempts()), static_cast<unsigned long>(rate / 1000),
            probeResultText(r), static_cast<unsigned long>(probeLog_.inRow()));
      } else {
        log("CAN: gateway probe %lu at %lu kbit/s: %s%s", static_cast<unsigned long>(probe_.attempts()),
            static_cast<unsigned long>(rate / 1000), probeResultText(r),
            r == ProbeResult::Answered ? " \xE2\x9C\x85" : "");
      }
    }
    if (r == ProbeResult::Answered) {
      confirmTraffic(rate, nowMs);
      return;
    }
    listenAt(search_.rate(), nowMs);
  }

  CanRx& rx_;
  CanTx& tx_;
  LogPort& log_;
  CanSummary summary_ = {};
  ProbePolicy probe_;
  RepeatLog probeLog_{config::kRepeatLogEvery};  // which probe results are logged
  BusSearch search_;
  VehicleLink link_;
  bool canOn_ = false;  // CAN is running: there's a 12V supply
  Step step_ = Step::Idle;
  uint32_t stepStartMs_ = 0;
  bool stepReplied_ = false;  // a PID 0x00 reply arrived during a probe
  BusEvent event_ = BusEvent::None;  // what this update came to
};

}  // namespace gnimu
