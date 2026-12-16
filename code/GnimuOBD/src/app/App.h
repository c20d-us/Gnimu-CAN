// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

#include "../core/ConfirmWindow.h"
#include "../core/DeviceStatus.h"
#include "../core/ResetReason.h"
#include "../core/RunStateMachine.h"
#include "../core/Scheduler.h"
#include "../core/StatusLed.h"
#include "../core/SupplyMonitor.h"
#include "../peripherals/ble/BlePeripheral.h"
#include "../platform/Clock.h"
#include "BleConsole.h"
#include "Console.h"
#include "Diagnostics.h"
#include "ObdBus.h"
#include "SystemConfig.h"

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
  // A 12V supply is present (not USB alone): CAN may run.
  bool hasSupply() const;
  VehicleActivity activity() const;
  [[noreturn]] void restart(RestartReason why);
  // A command that changes the device (C, R, B, U, PROFILE <name>), from the
  // USB console or BLE Control (`fromControl`). nullptr once done, else why
  // not: Control's "error" reason; the USB console has it logged. A restart
  // from Control (R, PROFILE <name>) waits until its reply is out
  // (restartAfterReply_); from USB it happens at once.
  const char* change(const ConsoleCommand& cmd, bool fromControl);
  // The USB console's U and PROFILE <name> take a second press, as over
  // Control; every other command cancels a first one. True: go ahead.
  bool confirmedOnUsb(const ConsoleCommand& cmd);
  // Restarts now (USB), or once Control's reply is out.
  void requestRestart(bool fromControl);
  // PROFILE <name>: binds the profile to the car found now, or clears the
  // binding (obd2), saves it, and restarts so everything follows it.
  const char* setProfile(const char* name, bool fromControl);
  // Console C: the counters App owns.
  void clearStats();

  MemberJobs<App, kJobs> jobs_;
  Scheduler<kJobs, PlatformClock> scheduler_;
  BlePeripheral ble_;
  Console console_;
  char deviceId_[11] = {};  // 10 digits; also the BLE name suffix and DIS serial
  SupplyMonitor supply_;
  SupplyLevel loggedLevel_ = SupplyLevel::Unknown;
  ObdSummary obdSummary_ = {};
  // The vehicle profile binding, from flash at boot (platform/ProfileStore.h).
  ProfileBinding binding_;
  // The ESP32-C6's TWAI controller (platform/CanPort.h), both halves.
  class TwaiCan : public CanRx, public CanTx {
   public:
    bool listen(uint32_t bitrate) override;
    void stop() override;
    bool receive(CanFrame& f) override;
    CanStatus status() override;
    bool goActive(uint32_t bitrate) override;
    bool send(const TxFrame& f) override;
    bool sendSingleShot(const TxFrame& f) override;
    TxOutcome txOutcome() override;
  };
  TwaiCan can_;
  // ObdBus's lines, to the console.
  class ConsoleLog : public LogPort {
   public:
    explicit ConsoleLog(Console& console) : console_(console) {}
    void log(const char* line) override;

   private:
    Console& console_;
  };
  ConsoleLog canLog_{console_};
  ObdBus bus_{can_, can_, canLog_, obdSummary_, binding_};
  VehicleActivity loggedActivity_ = VehicleActivity::Unknown;
  StatusLed statusLed_;
  RunStateMachine machine_;
  uint8_t sequence_ = 0;  // the frame header's sequence number
  bool restartAfterReply_ = false;  // from Control: restart once its reply is out
  ConfirmWindow usbConfirm_{config::kConfirmWindowMs};
  uint32_t loops_ = 0;
  ResetRecord reset_ = {};  // set first thing in begin()
  // Near last: it references most of the members above.
  Diagnostics diagnostics_;
  // After diagnostics_, which it uses.
  BleConsole bleConsole_{ble_, diagnostics_};
};

}  // namespace gnimu
