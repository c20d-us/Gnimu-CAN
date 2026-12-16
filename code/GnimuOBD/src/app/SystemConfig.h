// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

// System constants: the values the firmware's timing, safety and hardware
// handling depend on, as opposed to the settings chosen for a build. Those
// are in Config.h next to GnimuOBD.ino, included here first so code includes
// only this file. The checks at the end cover both.

#include <stddef.h>
#include <stdint.h>

#include "../../Config.h"
#include "../core/DeviceStatus.h"
#include "../core/Obd2.h"
#include "../core/Obd2Pids.h"
#include "../core/PollSchedule.h"
#include "../vehicles/Profiles.h"

namespace gnimu {
namespace config {

// Scheduler jobs (docs/architecture.md, Scheduler jobs): how often each runs,
// and the time budget past which a run counts as an overrun in the D report.

// Every millisecond, so a reply's flow control and the next request go out
// within about a millisecond of it.
constexpr uint32_t kCanPeriodUs = 1000;
constexpr uint32_t kCanBudgetUs = 1000;
// The poll tick and the frames follow the bound vehicle profile's tickMs and
// frameMs, which App sets at boot; these are until then.
constexpr uint32_t kPollPeriodUs = vehicle::kObd2.tickMs * 1000;
constexpr uint32_t kPollBudgetUs = 1000;
constexpr uint32_t kEmitPeriodUs = vehicle::kObd2.frameMs * 1000;
constexpr uint32_t kEmitBudgetUs = 2000;
// 10 Hz: the supply filter (kSupplyEmaAlpha) is tuned for it.
constexpr uint32_t kPowerPeriodUs = 100000;
constexpr uint32_t kPowerBudgetUs = 1000;
constexpr uint32_t kBlePeriodUs = 10000;
constexpr uint32_t kBleBudgetUs = 1000;
constexpr uint32_t kLedPeriodUs = 25000;
constexpr uint32_t kLedBudgetUs = 500;
constexpr uint32_t kConsolePeriodUs = 10000;
constexpr uint32_t kConsoleBudgetUs = 2000;

// Hardware watchdog: fed every loop pass and between the boot steps.
constexpr uint32_t kWatchdogMs = 5000;

// Console

// How long boot waits for a USB host before carrying on without one.
constexpr uint32_t kConsoleHostWaitMs = 1000;
// Longest one console line waits for room in the output buffer before it's
// dropped, so a host that holds the port open without reading costs the loop
// little.
constexpr uint32_t kConsoleWaitUs = 500;
// Periodic status line cadence ('L' or a typed count).
constexpr uint64_t kStatusPeriodUs = 1000000;
// Largest status-line count accepted from the console (3600 = an hour of 1 s
// lines), and the length of an L run, so status reporting always ends by
// itself.
constexpr uint32_t kStatusMaxCount = 3600;

// CAN bring-up

// How long it listens at one bit rate before trying the other (sooner at a
// bus error). A live bus is confirmed by its first clean frame, so this
// only sets how long a silent bus takes to count as silent.
constexpr uint32_t kCanRateWindowMs = 2000;
// A gateway probe every this often while the bus is silent at both rates.
constexpr uint32_t kProbeIntervalMs = 5000;
// A probe's wait for a reply: well past the 50 ms ISO 15765-4 P2 limit, since
// a gateway passing the request on may answer later, and waiting costs
// nothing.
constexpr uint32_t kProbeReplyMs = 1000;
// How long the controller gets to report a probe frame sent or failed: a
// single 8-byte frame takes well under 1 ms at 250 kbit/s.
constexpr uint32_t kProbeTxConfirmMs = 20;
// A probe's or a discovery's result, the same every 5 s, is logged the first
// time and on a change, then every this many in a row (once a minute), so a
// long park doesn't push the drive out of the event log.
constexpr uint32_t kRepeatLogEvery = 12;

// OBD-II polling

// How long one request waits for its reply: the ISO 15765-4 P2 limit.
constexpr uint32_t kObdReplyTimeoutMs = 50;
// How long the VIN (Mode 0x09 PID 02, several frames) may take, once the
// ECU is chosen, and how many times it's asked for, before the session goes
// on without one (and runs obd2). A lost reply mustn't cost a bound car its
// profile for the whole drive.
constexpr uint32_t kVinReplyMs = 300;
constexpr uint8_t kVinAttempts = 3;
// No reply to any channel for this long: the car has gone quiet (switched
// off, most likely), and the device goes back to waiting for it.
constexpr uint32_t kVehicleLostMs = 2000;
// A channel's value goes into the frame only while it's at most this old:
// kStalePeriods of its poll period, and never less than kChannelStaleMs.
constexpr uint32_t kChannelStaleMs = 1000;
constexpr uint32_t kStalePeriods = 3;
// How often a helper PID is polled: one read only to be subtracted from
// another, such as barometric pressure for boost. In ticks, helperEvery().
constexpr uint32_t kHelperPeriodMs = 5000;
// A channel that times out this many times in a row is not answering: it's
// asked only every kSilentRetryMs until it answers again, so it doesn't take
// the other channels' share of the ECU's replies.
constexpr uint8_t kSilentAfterTimeouts = 3;
constexpr uint32_t kSilentRetryMs = 5000;
// After this many timeouts in a row with no reply at all, polling stops
// sending to the ECU's physical address and asks everyone (0x7DF): some
// gateways pass only functional requests from the OBD port. Remembered for
// the rest of the boot.
constexpr uint8_t kAskEveryoneAfterTimeouts = 3;
// Multi-PID requests that fail this many times in a row (no reply in time, a
// reply that doesn't parse, "not supported"): one PID per request for the
// rest of the session.
constexpr uint8_t kBundleFallBackAfter = 3;

// The vehicle profile's 0x22 polling (core/DidPoller.h).
// Missed answers in a row: a DID in a two-DID request counts as silent but
// keeps its turns; one asked for alone leaves the rotation, and is asked for
// alone every kSilentRetryMs until it answers.
constexpr uint8_t kDidSilentAfter = 3;
// Two-DID requests that fail this many times in a row: one DID per request
// for the rest of the session.
constexpr uint8_t kDidFallBackAfter = 3;
// The DID poller's room: the largest profile's (src/vehicles/Profiles.h),
// at least one, so a profile with no DIDs still has a (never used) poller.
constexpr size_t kDidSlots = vehicle::maxDids();
// With traffic on the bus but no ECU answering, how long before asking again
// (core/ObdDiscovery.h), for as long as the bus has traffic.
constexpr uint32_t kDiscoveryRetryMs = 5000;

// The console's event log (the E command, over USB or BLE): the first
// kBootLogBytes of lines after each boot, kept whole, then a rolling
// kEventLogBytes of the most recent.
constexpr size_t kBootLogBytes = 2048;
constexpr size_t kEventLogBytes = 16384;
// A Console reply on its way to a BLE client: room for the largest, the event
// log, with its headers.
constexpr size_t kBleReplyBytes = kBootLogBytes + kEventLogBytes + 512;
// BLE Console commands come no closer together than this; one sooner is
// answered "busy".
constexpr uint32_t kBleCommandGapMs = 500;
// BLE Control (Gnimu protocol, Control): a reply is one short line; a
// command that ends the connection acts kControlActDelayMs after its reply
// has gone out. The second write of a command that erases something, over
// Control or on the USB console, comes within kConfirmWindowMs.
constexpr size_t kControlReplyBytes = 96;
constexpr uint32_t kConfirmWindowMs = 10000;
constexpr uint32_t kControlActDelayMs = 250;
// How long the bonding window stays open (unless a new bond closes it
// sooner): at boot, and after B; and the most bonds kept, which must match
// the BLE stack's CONFIG_BT_NIMBLE_MAX_BONDS (BlePeripheral.cpp checks).
constexpr uint32_t kBondWindowMs = 120000;
constexpr uint8_t kBleMaxBonds = 3;
static_assert(kBleMaxBonds >= 3, "the Gnimu protocol asks for at least three bonds");

// The bus and the supply

// No CAN frame for this long: the bus has gone quiet (the car switched off or
// asleep), and the device starts looking for it again.
constexpr uint32_t kBusSilentMs = 10000;
// Below this the regulator can't run the XIAO, so the device must be on USB
// with no 12 V connected: CAN stays off.
constexpr float kNoSupplyV = 6.0f;

// Supply voltage

// EMA smoothing per reading at 10 Hz: about 1 s to settle, which hides ADC
// noise (about +/-0.1 V of supply on the bench) without hiding a real change.
constexpr float kSupplyEmaAlpha = 0.2f;
// How long the supply must stay above the engine-running threshold (or back
// below it) before the level changes: long enough to ignore cranking dips.
constexpr uint32_t kSupplyRunningHoldMs = 3000;

// Status LED patterns.
constexpr uint32_t kLedBlinkHalfMs = 1000;    // polling, no client: 1 s on, 1 s off
constexpr uint32_t kLedFaultHalfMs = 100;     // fault: 5 Hz
constexpr uint32_t kLedFlashOnMs = 100;       // waiting for the vehicle: a 100 ms flash ...
constexpr uint32_t kLedFlashPeriodMs = 2000;  // ... every 2 s

// Checks: the settings in Config.h first, then the system constants.

// kObdPolls (Config.h), checked when the firmware compiles.
constexpr size_t kObdPollCount = sizeof(kObdPolls) / sizeof(kObdPolls[0]);
// The poller's channels: room for any profile's Mode 0x01 polls (kObdPolls
// with its changes, src/vehicles/Profile.h), then one slot per helper PID.
constexpr size_t kObdChannelCount = vehicle::kMaxObdPolls + obd2::kHelperDecoderCount;
constexpr bool pollsHaveDecoders(size_t i = 0) {
  return i >= kObdPollCount || (obd2::hasDecoder(kObdPolls[i].field) && pollsHaveDecoders(i + 1));
}
constexpr bool fieldOnceAfter(size_t i, size_t j) {
  return j >= kObdPollCount || (kObdPolls[i].field != kObdPolls[j].field && fieldOnceAfter(i, j + 1));
}
constexpr bool pollFieldsUnique(size_t i = 0) {
  return i >= kObdPollCount || (fieldOnceAfter(i, i + 1) && pollFieldsUnique(i + 1));
}

// The most requests one tick of `tickMs` sends, Mode 0x01 and 0x22
// together: the request cap's share of it (2 at 100 a second and 25 ms).
constexpr uint32_t maxRequestsPerTick(uint32_t tickMs) { return kMaxObdRequestsPerSec * tickMs / 1000; }
// The helper PIDs' period in ticks of `tickMs`.
constexpr uint32_t helperEvery(uint32_t tickMs) {
  return kHelperPeriodMs / tickMs > 0 ? kHelperPeriodMs / tickMs : 1;
}

// A profile's channels on the poll schedule (core/PollSchedule.h), on a
// tick of `tickMs`: its Mode 0x01 channels, all taken as supported, its
// DIDs, then the helper PIDs they subtract, each with its period in ticks.
struct ScheduleChannels {
  uint32_t every[kMaxScheduleChannels] = {};
  RequestKind kind[kMaxScheduleChannels] = {};
  size_t n = 0;
};

constexpr ScheduleChannels scheduleChannels(const vehicle::Profile& p, uint32_t tickMs) {
  ScheduleChannels s;
  uint32_t* every = s.every;
  RequestKind* kind = s.kind;
  bool helper[obd2::kHelperDecoderCount] = {};
  config::ObdPoll polls[vehicle::kMaxObdPolls] = {};
  const size_t polled = vehicle::obdPolls(p, polls);
  size_t n = 0;
  const auto needs = [&helper](uint8_t pid) {
    for (size_t h = 0; h < obd2::kHelperDecoderCount; h++)
      if (pid != 0 && obd2::kHelperDecoders[h].pid == pid) helper[h] = true;
  };
  for (size_t i = 0; i < polled && n < kMaxScheduleChannels; i++, n++) {
    every[n] = polls[i].every;
    kind[n] = RequestKind::Mode01;
    if (polls[i].every > 0) needs(obd2::decoderFor(polls[i].field)->minusPid);
  }
  for (size_t i = 0; i < p.dids.count && n < kMaxScheduleChannels; i++, n++) {
    every[n] = p.dids[i].every;
    kind[n] = RequestKind::Did;
    needs(p.dids[i].minusPid);
  }
  for (size_t h = 0; h < obd2::kHelperDecoderCount && n < kMaxScheduleChannels; h++, n++) {
    every[n] = helper[h] ? helperEvery(tickMs) : 0;
    kind[n] = RequestKind::Mode01;
  }
  s.n = n;
  return s;
}

// The profile's busiest tick, in requests: its DIDs as many to a request as
// its ECU takes.
constexpr uint32_t busiestTick(const vehicle::Profile& p, uint32_t tickMs) {
  const ScheduleChannels s = scheduleChannels(p, tickMs);
  uint32_t offset[kMaxScheduleChannels] = {};
  return buildSchedule(s.every, s.kind, s.n, {static_cast<uint8_t>(kObdMaxPidsPerRequest), p.ecu.didsPerRequest},
                       offset);
}

// The profile's schedule repeats within the ticks the builder looks at, so
// busiestTick() sees all of it.
constexpr bool scheduleRepeats(const vehicle::Profile& p, uint32_t tickMs) {
  const ScheduleChannels s = scheduleChannels(p, tickMs);
  return repeatsWithinLimit(s.every, s.n);
}

static_assert(sizeof(kBleNamePrefix) >= 2 && sizeof(kBleNamePrefix) <= 20,
              "BLE name prefix must be 1-19 characters so the advertised name fits");
static_assert(sizeof(kBleManufacturer) >= 2, "BLE manufacturer string must not be empty");
static_assert(kSupplyCalibration > 0.9f && kSupplyCalibration < 1.1f,
              "supply calibration should be within 10% of 1.0");
static_assert(kEngineRunningV > 12.0f && kEngineRunningV < 15.0f, "the engine-running level must be 12-15 V");
static_assert(kGatewayProbeBitrate == 500000 || kGatewayProbeBitrate == 250000,
              "the gateway probe runs at 500 or 250 kbit/s");
static_assert(kProbeReplyMs > kProbeTxConfirmMs && kProbeReplyMs < kProbeIntervalMs,
              "a probe waits longer for a reply than for the frame to go, and ends before the next is due");
static_assert(pollsHaveDecoders(), "every channel in kObdPolls needs a decoder in core/Obd2Pids.h");
static_assert(kHelperPeriodMs >= 1000, "the helper PIDs: at least 1 s apart");
static_assert(kObdMaxPidsPerRequest >= 1 && kObdMaxPidsPerRequest <= obd2::kMaxPidsPerRequest,
              "kObdMaxPidsPerRequest must be 1-6 (SAE J1979)");
static_assert(vehicle::everyProfile([](const vehicle::Profile& p) { return maxRequestsPerTick(p.tickMs) >= 1; }),
              "a profile's tick is shorter than the request cap allows");
static_assert(pollFieldsUnique(), "a field appears more than once in kObdPolls");
static_assert(kObdChannelCount <= kMaxObdChannels,
              "more channels in kObdPolls than the reports hold");
static_assert(kMaxObdRequestsPerSec >= 10 && kMaxObdRequestsPerSec <= 500,
              "the OBD request cap must be 10-500 a second");
static_assert(kStalePeriods >= 2, "a value must stay fresh for at least two poll periods");
static_assert(kSilentAfterTimeouts >= 1 && kSilentRetryMs >= 1000, "silent channels: at least 1 timeout, retry >= 1 s");
static_assert(kAskEveryoneAfterTimeouts >= 1 && kAskEveryoneAfterTimeouts * kObdReplyTimeoutMs * 2 < kVehicleLostMs,
              "asking everyone must start well before the vehicle counts as lost");
static_assert(kVinAttempts >= 1 && kVinReplyMs * kVinAttempts < kVehicleLostMs,
              "the VIN: asked at least once, and all its tries well inside the vehicle-lost window");
static_assert(kDiscoveryRetryMs >= 1000, "discovery retries must be at least 1 s apart");
static_assert(kVehicleLostMs > kObdReplyTimeoutMs * 4, "vehicle-lost window too short to be meaningful");
static_assert(kBusSilentMs >= kVehicleLostMs, "the bus must be silent longer than the vehicle-lost window");
static_assert(kNoSupplyV > 1.0f && kNoSupplyV < 9.0f,
              "the no-supply level must sit well below a car battery and above ADC noise at 0 V");
static_assert(kSupplyEmaAlpha > 0.0f && kSupplyEmaAlpha <= 1.0f, "alpha must be in (0, 1]");
static_assert(kLedPeriodUs / 1000 <= kLedFaultHalfMs,
              "LED job must run at least once per fault half-period or the blink aliases");
static_assert(kLedPeriodUs / 1000 <= kLedFlashOnMs, "LED job must run at least once per flash");
static_assert(kLedFlashOnMs < kLedFlashPeriodMs, "the flash must be shorter than its period");
static_assert(kDidSlots <= kMaxDidChannels, "more DIDs in a vehicle profile than the reports hold");
static_assert(kObdChannelCount + kDidSlots <= kMaxScheduleChannels, "more channels than the schedule places");
// Each profile at its own tick, and obd2 at every profile's (it runs in any
// other car on the bound profile's tick).
static_assert(vehicle::everyProfile([](const vehicle::Profile& p) {
                return busiestTick(p, p.tickMs) <= maxRequestsPerTick(p.tickMs) &&
                       busiestTick(vehicle::kObd2, p.tickMs) <= maxRequestsPerTick(p.tickMs);
              }),
              "a profile's busiest tick has more requests than kMaxObdRequestsPerSec allows in one");
// The busiest tick above counts only the ticks the builder looks at, so it
// holds only if each schedule repeats within them. A tick that doesn't divide
// the helper period evenly (5000 ms on 33 ms: every 151 ticks), or an every
// like 3 or 7, can push the periods' least common multiple past
// kMaxScheduleTicks: pick periods that repeat sooner.
static_assert(vehicle::everyProfile([](const vehicle::Profile& p) {
                return scheduleRepeats(p, p.tickMs) && scheduleRepeats(vehicle::kObd2, p.tickMs);
              }),
              "a profile's poll schedule doesn't repeat within kMaxScheduleTicks, so its busiest tick can't be checked");
static_assert(kDidSilentAfter >= 1 && kDidFallBackAfter >= 1, "0x22 polling: at least 1 miss and failure");

}  // namespace config
}  // namespace gnimu
