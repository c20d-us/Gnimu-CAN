// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#include "App.h"

#include <Arduino.h>
#include <stdio.h>

#include "../core/BleJson.h"
#include "../core/ConsoleHelp.h"
#include "../core/DeviceId.h"
#include "../core/Obd2.h"
#include "../core/Report.h"
#include "../core/TextOut.h"
#include "../platform/Board.h"
#include "../platform/CanPort.h"
#include "../platform/HardwareId.h"
#include "../platform/ProfileStore.h"
#include "../platform/ResetInfo.h"
#include "../platform/StatusLedPort.h"
#include "../platform/SupplyAdc.h"
#include "../platform/Watchdog.h"
#include "../protocol/frame_v1.h"
#include "BuildInfo.h"

namespace gnimu {

// C++11 needs a definition for a static constexpr array that's indexed at runtime.
constexpr JobSpec<App> App::kJobSpecs[App::kJobs];

namespace {

namespace frame = gnimu_frame::v1;

uint32_t nowMs() { return static_cast<uint32_t>(PlatformClock::nowUs() / 1000); }

// Gnimu-CAN fills the vehicle and power blocks of the Gnimu Protocol Frame.
constexpr uint8_t kCapabilities = frame::kCapVehicle | frame::kCapPower;


void logSupply(Console& console, const SupplyStatus& s) {
  const CentiVolts v = centiVolts(s.volts);
  console.log("Supply: %lu.%02luV, %s", v.whole, v.hundredths, supplyLevelName(s.level));
}

}  // namespace

App::App()
    : jobs_(this, kJobSpecs),
      scheduler_(jobs_.table()),
      supply_({board::kSupplyDivider, config::kSupplyCalibration, config::kSupplyEmaAlpha,
               config::kEngineRunningV, config::kSupplyRunningHoldMs}),
      probe_({config::kProbeIntervalMs}),
      search_({config::kCanRateWindowMs, config::kBusSilentMs}),
      statusLed_({config::kLedBlinkHalfMs, config::kLedFaultHalfMs, config::kLedFlashOnMs,
                  config::kLedFlashPeriodMs}),
      diagnostics_(console_, scheduler_.jobs(), scheduler_.allStats(), kJobs, loops_, machine_, supply_,
                   canSummary_, obdSummary_, ble_, deviceId_, reset_, binding_) {
  // Here, not in the class: GCC only evaluates it once App is complete.
  static_assert(jobSpecsValid(kJobSpecs), "job specs out of id order, unnamed, or with a zero period");
}

bool App::CanLinkPort::send(const CanFrame& f) { return CanPort::send(f); }

void App::CanLinkPort::log(const char* line) { console_.log("%s", line); }

void App::begin() {
  // First, so boot is covered too: a hang anywhere from here on resets the
  // chip. Each boot step below feeds it.
  const bool watchdog = Watchdog::start();
  reset_ = makeResetRecord(ResetInfo::cause(), ResetInfo::takeRestartCode());
  PlatformClock::begin();
  StatusLedPort::begin();
  console_.begin();
  Watchdog::feed();
  decimalDeviceId(hardwareId(), deviceId_);
  diagnostics_.printVersion();
  console_.log("Gnimu-CAN starting");
  char reset[64];
  formatReset(reset, sizeof(reset), reset_);
  console_.log("Reset: %s", reset);
  if (watchdog) {
    console_.log("Watchdog: %lu ms \xE2\x9C\x85", static_cast<unsigned long>(config::kWatchdogMs));
  } else {
    console_.log("Watchdog: not started \xE2\x9D\x8C");
  }
  // The vehicle profile binding, before CAN starts looking for the car.
  binding_ = ProfileStore::load();
  if (binding_.bound() && !vehicle::find(binding_.profile)) {
    console_.log("Profile: %s, bound to VIN %s, isn't in this build - obd2", binding_.profile, binding_.vin);
  } else if (binding_.bound()) {
    console_.log("Profile: %s, bound to VIN %s; obd2 in any other car", binding_.profile, binding_.vin);
  } else {
    console_.log("Profile: obd2, none bound");
  }
  // Frames at the bound profile's rate, in any car: the schema and Device
  // info, read when an app connects, give it.
  // Requests on the bound profile's tick too, with every session's periods
  // in it.
  const vehicle::Profile& bound = vehicle::boundProfile(binding_);
  jobs_.setPeriod(kEmitJob, bound.frameMs * 1000);
  jobs_.setPeriod(kPollJob, bound.tickMs * 1000);
  link_.setTick(bound.tickMs);
  apply(machine_.boot());

  for (size_t i = 0; i < kJobs; i++) {
    if (scheduler_.enabled(i)) {
      console_.log("Job %s: every %lu us, budget %lu us", kJobSpecs[i].name,
                   static_cast<unsigned long>(scheduler_.jobs()[i].periodUs),
                   static_cast<unsigned long>(kJobSpecs[i].budgetUs));
    } else {
      console_.log("Job %s: disabled", kJobSpecs[i].name);
    }
  }
  scheduler_.start();
  console_.log("%s.", stateName(machine_.state()));
  // The command help, a log line per line, so the event log keeps it too.
  char help[512];
  const size_t helpLen = formatConsoleHelp(help, sizeof(help), config::kStatusMaxCount);
  for (size_t start = 0, i = 0; i < helpLen; i++) {
    if (help[i] != '\n') continue;
    console_.log("%.*s", static_cast<int>(i - start), help + start);
    start = i + 1;
  }
}

void App::apply(Transition t) {
  // Only Starting produces a follow-up, so this runs at most twice.
  while (t.kind == Transition::Kind::Enter) {
    Watchdog::feed();
    setJobs(jobsFor(t.to));
    t = enter(t.to);
  }
  if (t.kind == Transition::Kind::Restart) restart(t.why);
}

Transition App::enter(RunState s) {
  switch (s) {
    case RunState::Starting: {
      // The supply first: it decides nothing yet, but the boot log should
      // show it, and the first reading seeds the filter.
      SupplyAdc::begin();
      supply_.addSample(SupplyAdc::readPinMv(), nowMs());
      logSupply(console_, supply_.status());
      loggedLevel_ = supply_.status().level;
      Watchdog::feed();

      if (!startCan()) return machine_.started(FaultReason::CanFailed);
      Watchdog::feed();

      // BLE last: advertise only once there's something to stream.
      static char schema[kBleJsonMaxBytes];
      static char deviceInfo[kBleJsonMaxBytes];
      diagnostics_.formatSchema(schema, sizeof(schema));
      diagnostics_.formatDeviceInfo(deviceInfo, sizeof(deviceInfo));
      char name[32];
      snprintf(name, sizeof(name), "%s %s", config::kBleNamePrefix, deviceId_);
      const BleIdentity id = {name,          config::kBleNamePrefix,   config::kBleManufacturer,
                              deviceId_,     buildInfo().version,      board::kHardwareRevision,
                              schema,        deviceInfo};
      const bool advertising = ble_.begin(id, console_);
      return machine_.started(advertising ? FaultReason::None : FaultReason::BleFailed);
    }
    case RunState::WaitingForVehicle:
    case RunState::Polling:
      break;
    case RunState::Fault:
      // Fatal: log it and start nothing else. The console stays up so the
      // device still answers D and V.
      console_.log("%s", faultMessage(machine_.fault()));
      break;
  }
  return Transition::stay();
}

void App::setJobs(const JobSet& j) {
  scheduler_.setEnabled(kCanJob, j.can);
  scheduler_.setEnabled(kPollJob, j.can);  // the poll schedule's tick: with the CAN job
  scheduler_.setEnabled(kEmitJob, j.emit);
  scheduler_.setEnabled(kPowerJob, j.power);
  scheduler_.setEnabled(kBleJob, j.ble);
  scheduler_.setEnabled(kLedJob, j.led);
  scheduler_.setEnabled(kConsoleJob, j.console);
}

bool App::startCan() {
  canSummary_.noSupply = true;  // until canJob() sees 12V
  CanPort::init();
  // Only a check that the controller starts (a hardware fault otherwise). The
  // search for the bus begins in canJob() once there's a 12V supply.
  if (!CanPort::start(500000, true)) {
    console_.log("CAN: controller failed to start \xE2\x9D\x8C");
    return false;
  }
  CanPort::stop();
  console_.log("CAN: controller ok \xE2\x9C\x85");
  if (!hasSupply()) console_.log("CAN: no 12V supply (USB alone) - off until it arrives");
  return true;
}

bool App::hasSupply() const {
  const SupplyStatus& s = supply_.status();
  return s.valid && s.volts >= config::kNoSupplyV;
}

void App::canOn() {
  canOn_ = true;
  canSummary_.noSupply = false;
  console_.log("CAN: 12V supply - looking for the vehicle at 500 and 250 kbit/s");
  listenAt(500000);
}

void App::canOff() {
  canOn_ = false;
  canSummary_.noSupply = true;
  step_ = CanStep::Idle;
  link_.stop();
  CanPort::stop();
  search_.restart();
  canSummary_.trafficBitrate = 0;
  console_.log("CAN: no 12V supply - off until it returns");
  apply(machine_.vehicleLost());
}

void App::listenAt(uint32_t bitrate) {
  CanPort::start(bitrate, true);
  search_.listen(bitrate, nowMs());
}

void App::confirmTraffic(uint32_t bitrate) {
  // Discovery starts straight away (canJob() asks once link_ is due).
  search_.confirmed(bitrate);
  probeLog_.reset();  // traffic: the next probe's result is logged
  link_.restart(nowMs());
  canSummary_.trafficBitrate = bitrate;
  if (CanPort::status().bitrate != bitrate || !CanPort::status().listenOnly) CanPort::start(bitrate, true);
  console_.log("CAN: traffic at %lu kbit/s \xE2\x9C\x85", static_cast<unsigned long>(bitrate / 1000));
}

void App::discover() {
  // Active from here: the rate is confirmed, by listening or by a probe the
  // car answered, so transmitting at it is safe.
  const uint32_t rate = search_.trafficRate();
  CanPort::start(rate, false);
  linkEvent(link_.discover(nowMs(), rate));
}

void App::linkEvent(LinkEvent e) {
  switch (e) {
    case LinkEvent::None:
      return;
    case LinkEvent::NoEcu:
      // Silent again until the next discovery.
      CanPort::start(search_.trafficRate(), true);
      return;
    case LinkEvent::EcuFound:
      // The probe count starts over; if the car is lost later, the first
      // probe may go as soon as the bus is silent.
      probe_.reset();
      probeLog_.reset();
      canSummary_.probes = 0;
      canSummary_.lastProbe = ProbeResult::None;
      apply(machine_.vehicleFound());
      return;
    case LinkEvent::VehicleLost:
      canSummary_.trafficBitrate = 0;
      search_.vehicleLost();
      listenAt(search_.rate());
      apply(machine_.vehicleLost());
      return;
  }
}

// One run's worth of the request in progress: takes a reply the drain loop
// found, or moves on when the controller reports, or times out.
void App::continueStep(uint32_t now) {
  switch (step_) {
    case CanStep::Idle:
      return;
    case CanStep::ProbeSending: {
      // A reply means the frame went out, whatever the alerts say.
      if (stepReplied_) {
        finishProbe(ProbeResult::Answered);
        return;
      }
      const TxOutcome tx = CanPort::txOutcome();
      if (tx == TxOutcome::Sent) {
        step_ = CanStep::ProbeWaiting;
        stepStartMs_ = now;
      } else if (tx == TxOutcome::Failed || now - stepStartMs_ >= config::kProbeTxConfirmMs) {
        finishProbe(ProbeResult::NoAck);
      }
      return;
    }
    case CanStep::ProbeWaiting:
      if (stepReplied_) {
        finishProbe(ProbeResult::Answered);
      } else if (now - stepStartMs_ >= config::kProbeReplyMs) {
        finishProbe(ProbeResult::NoReply);
      }
      return;
  }
}

void App::trafficStopped() {
  console_.log("CAN: no frames for %lu s - listening again",
               static_cast<unsigned long>(config::kBusSilentMs / 1000));
  canSummary_.trafficBitrate = 0;
  link_.stop();
  search_.quiet();
  listenAt(search_.rate());
}

VehicleActivity App::activity() const {
  float rpm = 0.0f;
  const bool fresh = link_.rpmFresh(rpm);
  return vehicleActivity(fresh, rpm, config::kEngineRunningMinRpm, supply_.status().level);
}

void App::makeProbe() {
  // The rate check found nothing to listen to, so this is the one place the
  // firmware transmits at a rate it hasn't confirmed: one single-shot frame,
  // with the transceiver silent again as soon as the probe is over.
  stepReplied_ = false;
  step_ = CanStep::ProbeSending;
  stepStartMs_ = nowMs();
  if (!CanPort::start(config::kGatewayProbeBitrate, false) || !CanPort::sendSingleShot(obd2::mode01Request(0x00)))
    finishProbe(ProbeResult::Error);
}

void App::finishProbe(ProbeResult r) {
  step_ = CanStep::Idle;
  CanPort::stop();
  const uint32_t rate = config::kGatewayProbeBitrate;
  probe_.record(r, stepStartMs_);  // the interval runs from when it was sent
  canSummary_.probes = probe_.attempts();
  canSummary_.lastProbe = r;
  // The first, a change, then once a minute: the D report has the count.
  if (probeLog_.see(static_cast<uint8_t>(r))) {
    if (probeLog_.inRow() > 1) {
      console_.log("CAN: gateway probe %lu at %lu kbit/s: still %s (%lu in a row)",
                   static_cast<unsigned long>(probe_.attempts()), static_cast<unsigned long>(rate / 1000),
                   probeResultText(r), static_cast<unsigned long>(probeLog_.inRow()));
    } else {
      console_.log("CAN: gateway probe %lu at %lu kbit/s: %s%s", static_cast<unsigned long>(probe_.attempts()),
                   static_cast<unsigned long>(rate / 1000), probeResultText(r),
                   r == ProbeResult::Answered ? " \xE2\x9C\x85" : "");
    }
  }
  if (r == ProbeResult::Answered) {
    confirmTraffic(rate);
    return;
  }
  listenAt(search_.rate());
}

void App::restart(RestartReason why) {
  console_.log("%s - restarting", restartReasonText(why));
  ResetInfo::storeRestartCode(restartCode(why));
  console_.flush();
  ESP.restart();
  for (;;) {
  }
}

void App::tick() {
  // Every pass, in every state: a job that never returns stops the feeding.
  Watchdog::feed();
  loops_++;
  PlatformClock::sleepUntilUs(scheduler_.tick());
}

// Every 1 ms while the device is up. Polling: matches replies, times out the
// request in flight, sends the next, and notices the car going quiet.
// Waiting: until clean traffic has been heard, keeps checking the bit rate
// and makes gateway probes when the policy allows; then asks for an ECU.
void App::canJob() {
  const uint32_t now = nowMs();
  canWork(now);
  obdSummary_.activity = activity();
}

void App::canWork(uint32_t now) {
  // No 12V: on USB alone, on the bench or being flashed, not in a car. CAN
  // stays off until the supply arrives, and goes off again if it leaves.
  if (!hasSupply()) {
    if (canOn_) canOff();
    link_.refresh(now);
    return;
  }
  if (!canOn_) canOn();
  CanFrame f;
  while (CanPort::receive(f)) {
    canSummary_.framesSeen++;
    search_.frame(now);
    // Polling or discovery's, or else a reply to the gateway probe.
    if (link_.onFrame(f, now) || step_ == CanStep::Idle) continue;
    obd2::Mode01Reply r;
    if (obd2::parseMode01Reply(f, 0x00, r) && r.len == 4) stepReplied_ = true;
  }

  // Polling, or collecting discovery's replies.
  const LinkEvent e = link_.update(now);
  linkEvent(e);
  if (link_.polling() || link_.discovering() || e != LinkEvent::None) return;
  if (step_ != CanStep::Idle) {
    continueStep(now);
    return;
  }
  // Bus errors matter only while still looking for traffic.
  const bool clean = search_.trafficRate() != 0 || CanPort::status().busErrors == 0;
  switch (search_.next(now, clean, probe_.due(search_.probeSilence(), now))) {
    case BusAction::None:
      // Traffic confirmed: the OBD side asks for its ECUs when due.
      if (search_.trafficRate() != 0 && link_.due(now)) discover();
      break;
    case BusAction::Confirm:
      confirmTraffic(search_.rate());
      break;
    case BusAction::Probe:
      makeProbe();
      break;
    case BusAction::NextWindow:
      listenAt(BusSearch::otherRate(search_.rate()));
      break;
    case BusAction::Quiet:
      // The car has switched off: start over, rather than keep asking a bus
      // nobody is on (whose requests nobody would acknowledge).
      trafficStopped();
      break;
  }
}

// The poll schedule's tick, every tickMs of the bound profile
// (docs/architecture.md, The rates):
// the tick's Mode 0x01 and 0x22 requests planned, for the can job to send.
// Nothing while not polling.
void App::pollJob() { link_.tick(nowMs()); }

// The frames, on their own clock (the bound profile's frameMs): a Gnimu
// protocol frame while a client is connected, with every field's latest
// value, whether or not anything changed.
void App::emitJob() { sendFrame(); }

// The latest values, as one Gnimu protocol frame, if a client is connected.
void App::sendFrame() {
  if (!ble_.connected()) return;
  frame::Encoder enc;
  enc.begin(static_cast<int32_t>(nowMs() & 0x7FFFFFFF), sequence_++, kCapabilities,
            frameStateCode(machine_.state()));
  const SupplyStatus& s = supply_.status();
  if (s.valid) enc.set(frame::Field::SupplyVoltage, s.volts);
  link_.encode(enc);
  ble_.send(enc.finish(), frame::kFrameBytes);
}

// Every 100 ms, in every state: the supply is always watched.
void App::powerJob() {
  supply_.addSample(SupplyAdc::readPinMv(), nowMs());
  const SupplyStatus& s = supply_.status();
  if (s.level != loggedLevel_) {
    loggedLevel_ = s.level;
    logSupply(console_, s);
  }
  const VehicleActivity a = activity();
  if (a != loggedActivity_) {
    loggedActivity_ = a;
    console_.log("Vehicle: %s", vehicleActivityName(a));
  }
}

// Every 10 ms: BLE housekeeping, and one notification of a Console reply
// when one is going out. One per run keeps the frames, notified by the emit
// job, ahead of it.
void App::bleJob() {
  ble_.update();
  if (!ble_.connected()) {
    // The client left: whatever it asked for goes with it.
    bleReply_.cancel();
    bleGate_.cancel();
    diagnostics_.armBleStatus(0);
    return;
  }
  if (bleReply_.sending()) {
    const char* data = nullptr;
    const size_t n = bleReply_.chunk(ble_.mtu(), data);
    switch (ble_.sendConsole(data, n)) {
      case ConsoleSend::Sent:
        bleReply_.sent(n);
        break;
      case ConsoleSend::Busy:
        break;  // the stack is full: the same chunk next run
      case ConsoleSend::NotListening:
        bleReply_.cancel();
        break;
    }
  } else {
    // The last command refused while that reply went out.
    char echo[kConsoleEchoBytes + 1];
    if (bleGate_.takeBusy(echo)) bleText(echo, "busy");
  }
}

// A one-line Console reply to the BLE client, after the echo line of the
// command it answers.
void App::bleText(const char* echo, const char* text) {
  bleReply_.begin();
  bleReply_.append(echo, strlen(echo));
  bleReply_.append(text, strlen(text));
  bleReply_.append("\n", 1);
  bleReply_.finish();
}

// A Console command a BLE client has written: report-only commands answered,
// anything else refused (Gnimu protocol, docs/frame.md, Console).
void App::bleCommand() {
  char raw[kBleCommandMax + 1];
  if (!ble_.takeCommand(raw)) return;
  // Every reply starts by naming the command it answers.
  char echo[kConsoleEchoBytes + 1];
  switch (bleGate_.command(raw, nowMs(), bleReply_.sending(), echo)) {
    case ConsoleGate::Action::Ignore:     // only CR or LF
    case ConsoleGate::Action::BusyLater:  // answered when the reply going out has finished
      return;
    case ConsoleGate::Action::BusyNow:
      bleText(echo, "busy");
      return;
    case ConsoleGate::Action::Run:
      break;
  }
  bleEntry_.reset();
  EntryResult r;
  for (size_t i = 0; raw[i] != '\0' && r.kind == EntryKind::None; i++) r = bleEntry_.feed(raw[i]);
  if (r.kind == EntryKind::None) r = bleEntry_.feed('\n');  // a write needs no line ending
  switch (r.kind) {
    case EntryKind::None:
      break;
    case EntryKind::Command:
      if (!reportOnly(r.cmd)) {
        bleText(echo, "not available over BLE without bonding");
      } else {
        ConsoleCommand cmd;
        cmd.kind = r.cmd;
        cmd.hasArg = r.hasArg;
        cmd.arg = r.arg;
        bleReply_.begin();
        bleReply_.append(echo, strlen(echo));
        bleReply_.commit(diagnostics_.formatBleReply(cmd, bleReply_.space(), bleReply_.room()));
        bleReply_.finish();
      }
      break;
    case EntryKind::Count:
      diagnostics_.armBleStatus(r.count);
      bleText(echo, r.count ? "status line once a second" : "status line off");
      break;
    case EntryKind::TooLarge:
      bleText(echo, "number out of range");
      break;
    case EntryKind::Unrecognised:
      bleText(echo, "unrecognised command");
      break;
  }
}

void App::ledJob() {
  StatusLedPort::write(statusLed_.update(ledStateFor(machine_.state(), ble_.connected()), nowMs()));
}

void App::consoleJob() {
  const ConsoleCommand cmd = console_.poll();
  switch (cmd.kind) {
    case CommandKind::Clear:
      clearStats();
      break;
    case CommandKind::Restart:
      apply(machine_.restartRequested());
      break;
    case CommandKind::ProfileSet:
      setProfile(cmd.word);
      break;
    case CommandKind::None:
    case CommandKind::Report:
    case CommandKind::Version:
    case CommandKind::Protocol:
    case CommandKind::ToggleStatus:
    case CommandKind::Events:
    case CommandKind::ProfileShow:
      break;
  }
  diagnostics_.handle(cmd);
  bleCommand();
  char line[kStatusLineMaxBytes];
  const size_t n = diagnostics_.tick(PlatformClock::nowUs(), line, sizeof(line));
  // A status line for the BLE client, unless a reply is still going out.
  if (n > 0 && !bleReply_.sending()) {
    bleReply_.begin();
    bleReply_.append(kStatusLineEcho, strlen(kStatusLineEcho));
    bleReply_.append(line, n);
    bleReply_.append("\n", 1);
    bleReply_.finish();
  }
}

void App::setProfile(const char* name) {
  const vehicle::Profile* p = vehicle::find(name);
  if (!p) {
    char names[64] = "";
    for (size_t i = 0, at = 0; i < vehicle::kProfileCount && at < sizeof(names); i++)
      at += static_cast<size_t>(snprintf(names + at, sizeof(names) - at, "%s%s", i ? ", " : "", vehicle::kProfiles[i]->name));
    console_.log("PROFILE: no profile %s (profiles: %s)", name, names);
    return;
  }
  ProfileBinding b;
  if (p == &vehicle::kObd2) {
    if (!binding_.bound()) {
      console_.log("PROFILE: obd2 already, none bound");
      return;
    }
  } else {
    // Binding needs the car: found, with a VIN, of a maker the profile is for.
    const char* vin = link_.vin();
    if (!obdSummary_.ecuFound) {
      console_.log("PROFILE: no car found yet - plug into the car, wait until it's polling, and try again");
      return;
    }
    if (vin[0] == '\0') {
      console_.log("PROFILE: the car gave no VIN, so it can't be bound - obd2");
      return;
    }
    bool maker = false;
    for (const char* m : p->makers) maker = maker || vin::makerIs(vin, m);
    if (!maker) {
      char codes[32] = "";
      for (size_t i = 0, at = 0; i < p->makers.count && at < sizeof(codes); i++)
        at += static_cast<size_t>(snprintf(codes + at, sizeof(codes) - at, "%s%s", i ? ", " : "", p->makers[i]));
      console_.log("PROFILE: %s is for VINs starting %s; this car's is %s - not bound", p->name, codes, vin);
      return;
    }
    if (binding_.bound() && strcmp(binding_.profile, p->name) == 0 && strcmp(binding_.vin, vin) == 0) {
      console_.log("PROFILE: %s already bound to VIN %s", p->name, vin);
      return;
    }
    snprintf(b.profile, sizeof(b.profile), "%s", p->name);
    snprintf(b.vin, sizeof(b.vin), "%s", vin);
  }
  if (!ProfileStore::save(b)) {
    console_.log("PROFILE: couldn't save the binding \xE2\x9D\x8C");
    return;
  }
  if (b.bound()) {
    console_.log("PROFILE: %s bound to VIN %s \xE2\x9C\x85", b.profile, b.vin);
  } else {
    console_.log("PROFILE: binding cleared: obd2 \xE2\x9C\x85");
  }
  // Device info, the schema and polling all follow the binding from boot.
  apply(machine_.restartRequested());
}

void App::clearStats() {
  scheduler_.clearStats();
  loops_ = 0;
  ble_.clearMaxSend();
}

}  // namespace gnimu
