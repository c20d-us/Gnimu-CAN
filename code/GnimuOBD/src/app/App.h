// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

#include "../core/ConsoleReply.h"
#include "../core/DeviceStatus.h"
#include "../core/BusSearch.h"
#include "../core/ProbePolicy.h"
#include "../core/RepeatLog.h"
#include "../core/ResetReason.h"
#include "../core/RunStateMachine.h"
#include "../core/Scheduler.h"
#include "../core/StatusLed.h"
#include "../core/SupplyMonitor.h"
#include "../peripherals/ble/BlePeripheral.h"
#include "../platform/Clock.h"
#include "Console.h"
#include "Diagnostics.h"
#include "SystemConfig.h"
#include "VehicleLink.h"

namespace gnimu {

class App {
 public:
  App();
  void begin();
  void tick();

 private:
  // Job ids: indices into kJobSpecs and the scheduler, in priority order.
  enum : size_t { kCanJob, kPollJob, kEmitJob, kPowerJob, kBleJob, kLedJob, kConsoleJob, kJobs };

  void canJob();
  void pollJob();
  void emitJob();
  void sendFrame();
  void powerJob();
  void bleJob();
  void bleCommand();
  void bleText(const char* echo, const char* text);
  void ledJob();
  void consoleJob();
  // One line per job, each naming its id; the constructor checks the table at
  // compile time (id order, names, positive periods).
  static constexpr JobSpec<App> kJobSpecs[kJobs] = {
      {kCanJob, "can", config::kCanPeriodUs, config::kCanBudgetUs, &App::canJob},
      {kPollJob, "poll", config::kPollPeriodUs, config::kPollBudgetUs, &App::pollJob},
      {kEmitJob, "emit", config::kEmitPeriodUs, config::kEmitBudgetUs, &App::emitJob},
      {kPowerJob, "power", config::kPowerPeriodUs, config::kPowerBudgetUs, &App::powerJob},
      {kBleJob, "ble", config::kBlePeriodUs, config::kBleBudgetUs, &App::bleJob},
      {kLedJob, "led", config::kLedPeriodUs, config::kLedBudgetUs, &App::ledJob},
      {kConsoleJob, "console", config::kConsolePeriodUs, config::kConsoleBudgetUs, &App::consoleJob},
  };
  // Carries out a state-machine Transition: entering a state sets its jobs and
  // runs its entry effects, following Starting's bring-up result on into
  // WaitingForVehicle or Fault. Restart doesn't return.
  void apply(Transition t);
  // One state's fixed entry effects. Returns the follow-up transition
  // (Starting reports the bring-up result); Stay for the others.
  Transition enter(RunState s);
  void setJobs(const JobSet& j);
  // Boot: checks the controller starts. False if it won't.
  bool startCan();
  // A 12V supply is present (not USB alone): CAN may run.
  bool hasSupply() const;
  // The supply arrived: start looking for the bus. Or it left: stop CAN and
  // forget what was found, back to waiting.
  void canOn();
  void canOff();
  // Listens (silently) at `bitrate`, starting a new rate-check window.
  void listenAt(uint32_t bitrate);
  // Clean frames confirm a rate: heard by listening, or answered a probe.
  void confirmTraffic(uint32_t bitrate);
  // The can job's work; canJob() then works out the vehicle activity.
  void canWork(uint32_t nowMs);
  // The gateway probe sends its request and returns; later can-job runs take
  // the reply or time it out (continueStep), so nothing waits inside a job.
  void makeProbe();
  void continueStep(uint32_t nowMs);
  void finishProbe(ProbeResult r);
  // Asks the bus for its ECUs (link_, Mode 0x01 PID 0x00). When one that
  // supports a polled PID answers, polling starts.
  void discover();
  // What link_ found: an ECU to poll, none, or the polled one gone quiet
  // (back to waiting, and listening).
  void linkEvent(LinkEvent e);
  // Waiting, with traffic confirmed, and the bus has gone quiet: the car has
  // switched off or gone to sleep. Starts over: rate check, probes,
  // discovery from its first interval.
  void trafficStopped();
  VehicleActivity activity() const;
  [[noreturn]] void restart(RestartReason why);
  // PROFILE <name>: binds the profile to the car found now, or clears the
  // binding (obd2), saves it, and restarts so everything follows it.
  void setProfile(const char* name);
  // Console C: the counters App owns.
  void clearStats();

  MemberJobs<App, kJobs> jobs_;
  Scheduler<kJobs, PlatformClock> scheduler_;
  BlePeripheral ble_;
  Console console_;
  char deviceId_[11] = {};  // 10 digits; also the BLE name suffix and DIS serial
  SupplyMonitor supply_;
  SupplyLevel loggedLevel_ = SupplyLevel::Unknown;
  ProbePolicy probe_;
  RepeatLog probeLog_{config::kRepeatLogEvery};  // which probe results are logged
  CanSummary canSummary_ = {};
  // Finding the bus, the gateway probe's silence and ECU discovery
  // (core/BusSearch.h); this App does the CAN calls it asks for.
  BusSearch search_;
  // The BLE Console (Gnimu protocol, docs/frame.md, Console).
  ConsoleReply<config::kBleReplyBytes> bleReply_;
  ConsoleEntry<config::kStatusMaxCount> bleEntry_;
  ConsoleGate bleGate_{config::kBleCommandGapMs};
  ObdSummary obdSummary_ = {};
  // The vehicle profile binding, from flash at boot (platform/ProfileStore.h).
  ProfileBinding binding_;
  // VehicleLink's way out: frames to the controller, lines to the console.
  class CanLinkPort : public LinkPort {
   public:
    explicit CanLinkPort(Console& console) : console_(console) {}
    bool send(const CanFrame& f) override;
    void log(const char* line) override;

   private:
    Console& console_;
  };
  CanLinkPort linkPort_{console_};
  // Finding the ECU to poll, and polling it (VehicleLink.h).
  VehicleLink link_{linkPort_, obdSummary_, binding_};
  VehicleActivity loggedActivity_ = VehicleActivity::Unknown;
  // The gateway probe in progress, if any (discovery's is link_'s).
  enum class CanStep : uint8_t {
    Idle,
    ProbeSending,  // probe frame queued; waiting to hear it went out
    ProbeWaiting,  // probe acknowledged; waiting for an ECU's reply
  };
  CanStep step_ = CanStep::Idle;
  bool canOn_ = false;  // CAN is running: there's a 12V supply
  uint32_t stepStartMs_ = 0;
  bool stepReplied_ = false;  // a PID 0x00 reply arrived during a probe
  StatusLed statusLed_;
  RunStateMachine machine_;
  uint8_t sequence_ = 0;  // the frame header's sequence number
  uint32_t loops_ = 0;
  ResetRecord reset_ = {};  // set first thing in begin()
  // Last: it references most of the members above.
  Diagnostics diagnostics_;
};

}  // namespace gnimu
