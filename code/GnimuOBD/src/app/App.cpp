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
#include "../core/vendor/gnimu_frame/frame_v1.h"
#include "../platform/Board.h"
#include "../platform/CanPort.h"
#include "../platform/HardwareId.h"
#include "../platform/ProfileStore.h"
#include "../platform/ResetInfo.h"
#include "../platform/StatusLedPort.h"
#include "../platform/SupplyAdc.h"
#include "../platform/Watchdog.h"
#include "BuildInfo.h"

namespace gnimu {

// C++11 needs a definition for a static constexpr array that's indexed at runtime.
constexpr JobSpec<App> App::kJobSpecs[App::kJobs];

namespace {

namespace frame = gnimu_frame::v1;

uint32_t nowMs() { return static_cast<uint32_t>(PlatformClock::nowUs() / 1000); }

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
      statusLed_({config::kLedBlinkHalfMs, config::kLedFaultHalfMs, config::kLedFlashOnMs,
                  config::kLedFlashPeriodMs}),
      diagnostics_(console_, scheduler_.jobs(), scheduler_.allStats(), kJobs, loops_, machine_, supply_,
                   bus_.summary(), obdSummary_, ble_, deviceId_, reset_, binding_) {
  // Here, not in the class: GCC only evaluates it once App is complete.
  static_assert(jobSpecsValid(kJobSpecs), "job specs out of id order, unnamed, or with a zero period");
}

bool App::TwaiCan::listen(uint32_t bitrate) { return CanPort::start(bitrate, true); }
void App::TwaiCan::stop() { CanPort::stop(); }
bool App::TwaiCan::receive(CanFrame& f) { return CanPort::receive(f); }
CanStatus App::TwaiCan::status() { return CanPort::status(); }
bool App::TwaiCan::goActive(uint32_t bitrate) { return CanPort::start(bitrate, false); }
bool App::TwaiCan::send(const TxFrame& f) { return CanPort::send(f); }
bool App::TwaiCan::sendSingleShot(const TxFrame& f) { return CanPort::sendSingleShot(f); }
TxOutcome App::TwaiCan::txOutcome() { return CanPort::txOutcome(); }

void App::ConsoleLog::log(const char* line) { console_.log("%s", line); }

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
  bus_.setTick(bound.tickMs);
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
  char help[640];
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

      CanPort::init();
      if (!bus_.checkController(hasSupply())) return machine_.started(FaultReason::CanFailed);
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

bool App::hasSupply() const {
  const SupplyStatus& s = supply_.status();
  return s.valid && s.volts >= config::kNoSupplyV;
}

VehicleActivity App::activity() const {
  float rpm = 0.0f;
  const bool fresh = bus_.link().rpmFresh(rpm);
  return vehicleActivity(fresh, rpm, config::kEngineRunningMinRpm, supply_.status().level);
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

void App::canJob() {
  switch (bus_.update(nowMs(), hasSupply())) {
    case BusEvent::VehicleFound:
      apply(machine_.vehicleFound());
      break;
    case BusEvent::VehicleLost:
      apply(machine_.vehicleLost());
      break;
    case BusEvent::None:
      break;
  }
  obdSummary_.activity = activity();
}

void App::pollJob() { bus_.tick(nowMs()); }

// The frames, on their own clock (the bound profile's frameMs): a Gnimu
// protocol frame while a client is connected, with every field's latest
// value, whether or not anything changed.
void App::emitJob() { sendFrame(); }

// The latest values, as one Gnimu protocol frame, if a client is connected.
void App::sendFrame() {
  if (!ble_.connected()) return;
  frame::Encoder enc;
  enc.begin(static_cast<int32_t>(nowMs() & 0x7FFFFFFF), sequence_++, frameStateCode(machine_.state()));
  const SupplyStatus& s = supply_.status();
  if (s.valid) enc.set(frame::Field::SupplyVoltage, s.volts);
  bus_.link().encode(enc);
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

void App::bleJob() {
  if (bleConsole_.update(nowMs()) && restartAfterReply_) apply(machine_.restartRequested());
}

void App::ledJob() {
  StatusLedPort::write(statusLed_.update(ledStateFor(machine_.state(), ble_.connected()), nowMs()));
}

void App::consoleJob() {
  const ConsoleCommand cmd = console_.poll();
  if ((cmd.kind != CommandKind::None || cmd.hasCount) && confirmedOnUsb(cmd) && controlCommand(cmd.kind)) change(cmd, false);
  diagnostics_.handle(cmd);
  // A Control command from a bonded client, through the same path.
  const ConsoleCommand control = bleConsole_.poll(nowMs());
  if (control.kind != CommandKind::None) {
    const char* error = change(control, true);
    diagnostics_.handle(control);  // C re-baselines the status line's rates
    bleConsole_.controlResult(error, restartAfterReply_);
  }
  char line[kStatusLineMaxBytes];
  bleConsole_.statusLine(line, diagnostics_.tick(PlatformClock::nowUs(), line, sizeof(line)));
}

bool App::confirmedOnUsb(const ConsoleCommand& cmd) {
  char line[kConsoleEchoBytes + 1];
  snprintf(line, sizeof(line), "%d %s", static_cast<int>(cmd.kind), cmd.word);
  if (usbConfirm_.check(line, needsConfirm(cmd.kind), nowMs())) return true;
  const unsigned long s = static_cast<unsigned long>(config::kConfirmWindowMs / 1000);
  if (cmd.kind == CommandKind::ForgetBonds) {
    console_.log("BLE: send U again within %lu s to forget every bond; each phone then has to pair again", s);
  } else {
    console_.log("PROFILE: send PROFILE %s again within %lu s to go ahead", cmd.word, s);
  }
  return false;
}

const char* App::change(const ConsoleCommand& cmd, bool fromControl) {
  switch (cmd.kind) {
    case CommandKind::Clear:
      clearStats();
      return nullptr;
    case CommandKind::BondWindow:
      return ble_.openBondWindow() ? nullptr : "no room for another bond";
    case CommandKind::ForgetBonds:
      // Over Control, the phone sending it keeps its bond (Gnimu protocol,
      // Control).
      ble_.forgetBonds(fromControl);
      return nullptr;
    case CommandKind::Restart:
      requestRestart(fromControl);
      return nullptr;
    case CommandKind::ProfileSet:
      return setProfile(cmd.word, fromControl);
    case CommandKind::None:
    case CommandKind::Report:
    case CommandKind::Version:
    case CommandKind::Protocol:
    case CommandKind::ToggleStatus:
    case CommandKind::Events:
    case CommandKind::ProfileShow:
    case CommandKind::BondStatus:
      break;
  }
  return "not available";
}

void App::requestRestart(bool fromControl) {
  if (fromControl) {
    restartAfterReply_ = true;
  } else {
    apply(machine_.restartRequested());
  }
}

const char* App::setProfile(const char* name, bool fromControl) {
  ProfileBinding next;
  const char* vin = bus_.link().vin();
  const vehicle::BindOutcome o = vehicle::decideBinding(name, binding_, obdSummary_.ecuFound, vin, next);
  switch (o) {
    case vehicle::BindOutcome::UnknownProfile: {
      char names[64] = "";
      for (size_t i = 0, at = 0; i < vehicle::kProfileCount && at < sizeof(names); i++)
        at += static_cast<size_t>(snprintf(names + at, sizeof(names) - at, "%s%s", i ? ", " : "", vehicle::kProfiles[i]->name));
      console_.log("PROFILE: no profile %s (profiles: %s)", name, names);
      return vehicle::bindError(o);
    }
    case vehicle::BindOutcome::NoCar:
      console_.log("PROFILE: no car found yet - plug into the car, wait until it's polling, and try again");
      return vehicle::bindError(o);
    case vehicle::BindOutcome::NoVin:
      console_.log("PROFILE: the car gave no VIN, so it can't be bound - obd2");
      return vehicle::bindError(o);
    case vehicle::BindOutcome::OtherMaker: {
      const vehicle::Profile* p = vehicle::find(name);
      char codes[32] = "";
      for (size_t i = 0, at = 0; i < p->makers.count && at < sizeof(codes); i++)
        at += static_cast<size_t>(snprintf(codes + at, sizeof(codes) - at, "%s%s", i ? ", " : "", p->makers[i]));
      console_.log("PROFILE: %s is for VINs starting %s; this car's is %s - not bound", p->name, codes, vin);
      return vehicle::bindError(o);
    }
    case vehicle::BindOutcome::AlreadyObd2:
      console_.log("PROFILE: obd2 already, none bound");
      return nullptr;
    case vehicle::BindOutcome::AlreadyBound:
      console_.log("PROFILE: %s already bound to VIN %s", binding_.profile, binding_.vin);
      return nullptr;
    case vehicle::BindOutcome::Bind:
    case vehicle::BindOutcome::Clear:
      break;
  }
  if (!ProfileStore::save(next)) {
    console_.log("PROFILE: couldn't save the binding \xE2\x9D\x8C");
    return "save failed";
  }
  if (next.bound()) {
    console_.log("PROFILE: %s bound to VIN %s \xE2\x9C\x85", next.profile, next.vin);
  } else {
    console_.log("PROFILE: binding cleared: obd2 \xE2\x9C\x85");
  }
  // Device info, the schema and polling all follow the binding from boot.
  requestRestart(fromControl);
  return nullptr;
}

void App::clearStats() {
  scheduler_.clearStats();
  loops_ = 0;
  ble_.clearStats();
  bus_.clearStats(nowMs());
  CanPort::clearStats();
  console_.clearDropped();
}

}  // namespace gnimu
