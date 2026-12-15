// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "../core/RateTracker.h"
#include "../core/ResetReason.h"
#include "../core/RunStateMachine.h"
#include "../core/Scheduler.h"
#include "../core/SupplyMonitor.h"
#include "../core/TextOut.h"
#include "../peripherals/ble/BlePeripheral.h"
#include "../core/Vin.h"
#include "../vehicles/Profiles.h"
#include "Console.h"

namespace gnimu {

// The console's reporting side: the D report, the 1 s status line and the V
// text, plus the Schema and Device info documents a BLE client reads. It only
// reads the modules it reports on; App routes each command, clears its own
// state on Clear, and passes every command here too.
class Diagnostics {
 public:
  // Everything is referenced, not copied, and must outlive this object.
  Diagnostics(Console& console, const Job* jobs, const JobStats* stats, size_t jobCount,
              const uint32_t& loops, const RunStateMachine& machine, const SupplyMonitor& supply,
              const CanSummary& can, const ObdSummary& obd, const BlePeripheral& ble,
              const char* deviceId, const ResetRecord& reset, const ProfileBinding& binding)
      : console_(console),
        jobs_(jobs),
        stats_(stats),
        jobCount_(jobCount),
        loops_(loops),
        machine_(machine),
        supply_(supply),
        can_(can),
        obd_(obd),
        ble_(ble),
        deviceId_(deviceId),
        reset_(reset),
        binding_(binding) {}

  // One poll's result: the report commands and the status-line count act
  // here; Clear re-baselines the status line's rate tracker; App carries out
  // the commands that change the device.
  void handle(const ConsoleCommand& cmd);
  // When a status line is due: prints it if the console asked for it, and
  // copies it to `bleLine` if a BLE client did, returning that length (0 for
  // none).
  size_t tick(uint64_t nowUs, char* bleLine, size_t bleCap);
  // A BLE client's count: that many status lines, once a second.
  void armBleStatus(uint32_t count);
  // A report command's reply text for a BLE client (reportOnly() in
  // core/ConsoleEntry.h). Truncated, never overrun; returns the length.
  size_t formatBleReply(const ConsoleCommand& cmd, char* buf, size_t cap);

  // What this device is: the build, the device ID and the settings it was
  // built with. The V command, and the top of the boot log.
  void printVersion();
  // The P command: the BLE protocol setup a fixed-layout app needs, one item
  // per line: service, notify characteristic, packet length, then each field
  // the device fills, in packet order.
  void printProtocol();

  // The Schema and Device info characteristics' JSON (Gnimu protocol,
  // docs/frame.md). Truncated, never overrun; return the length.
  size_t formatSchema(char* buf, size_t cap) const;
  size_t formatDeviceInfo(char* buf, size_t cap) const;

  // The PROFILE command: the binding, the profile this session runs and why,
  // and every profile there is.
  size_t formatProfile(char* buf, size_t cap) const;
  void printProfile();
  // The profile bound (obd2 when none is, or the one saved isn't in this
  // build): what Device info, the schema and V describe.
  const vehicle::Profile& boundProfile() const;

 private:
  void armStatus(uint32_t count);
  size_t formatVersion(char* buf, size_t cap) const;
  size_t formatProtocol(char* buf, size_t cap) const;
  DeviceStatus snapshot(uint64_t nowUs) const;
  void printReport();
  size_t formatStatusLine(uint64_t nowUs, char* buf, size_t cap);
  void startStatusGrid();

  Console& console_;
  const Job* jobs_;
  const JobStats* stats_;
  size_t jobCount_;
  const uint32_t& loops_;
  const RunStateMachine& machine_;
  const SupplyMonitor& supply_;
  const CanSummary& can_;
  const ObdSummary& obd_;
  const BlePeripheral& ble_;
  const char* deviceId_;
  const ResetRecord& reset_;
  const ProfileBinding& binding_;

  RateTracker frameRate_;  // status line: frames sent/s
  RateTracker channelRate_[kMaxObdChannels];  // status line: replies/s per channel
  // Status lines still to print: 0 = off. Both L and a typed count arm it,
  // never beyond kStatusMaxCount.
  uint32_t statusRemaining_ = 0;
  uint32_t bleStatusRemaining_ = 0;  // the same, for a BLE client
  uint64_t nextStatusDueUs_ = 0;
};

}  // namespace gnimu
