// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#include "Diagnostics.h"

#include <stdio.h>

#include <initializer_list>

#include "../core/BleJson.h"
#include "../core/BondStatus.h"
#include "../core/vendor/gnimu_frame/frame_v1.h"
#include "../platform/Board.h"
#include "../platform/CanPort.h"
#include "../platform/Clock.h"
#include "BuildInfo.h"
#include "SystemConfig.h"

namespace gnimu {

namespace {

namespace frame = gnimu_frame::v1;

// The next whole multiple of the status period in uptime, so RT steps by
// exactly one per line.
uint64_t nextStatusGridUs(uint64_t nowUs) {
  return (nowUs / config::kStatusPeriodUs + 1) * config::kStatusPeriodUs;
}

// The first line after arming lands a full period away, so its rate is
// measured over at least one whole second.
uint64_t firstStatusGridUs(uint64_t nowUs) {
  return nextStatusGridUs(nowUs + config::kStatusPeriodUs - 1);
}

// The Mode 0x01 fields `p` polls, and its scheduled DIDs.
uint32_t profileFillMask(const vehicle::Profile& p) {
  uint32_t m = 0;
  config::ObdPoll polls[vehicle::kMaxObdPolls] = {};
  const size_t n = vehicle::obdPolls(p, polls);
  for (size_t i = 0; i < n; i++)
    if (polls[i].every > 0) m |= 1u << frame::info(polls[i].field).bit;
  for (const uds::DidDecoder& d : p.dids)
    if (d.every > 0) m |= 1u << frame::info(d.field).bit;
  return m;
}

// The fields GnimuOBD fills, for the schema's fill masks: what the bound
// profile fills on its car, and what obd2 fills on any other.
uint32_t vehicleFillMask(const vehicle::Profile& bound) {
  return profileFillMask(bound) | profileFillMask(vehicle::kObd2);
}
uint32_t powerFillMask() { return 1u << frame::info(frame::Field::SupplyVoltage).bit; }

const char* typeName(frame::Type t) {
  switch (t) {
    case frame::Type::U8:
      return "uint8";
    case frame::Type::I16:
      return "int16";
    case frame::Type::U16:
      return "uint16";
    case frame::Type::I32:
      return "int32";
    case frame::Type::F64:
      return "double";
  }
  return "?";
}

}  // namespace

void Diagnostics::handle(const ConsoleCommand& cmd) {
  switch (cmd.kind) {
    case CommandKind::None:
      break;
    case CommandKind::Report:
      printReport();
      break;
    case CommandKind::Clear:
      // The counters were just cleared, so the old baseline would read as a
      // backwards jump; measure the next line from now instead.
      if (statusRemaining_ != 0 || bleStatusRemaining_ != 0) {
        const uint64_t now = PlatformClock::nowUs();
        frameRate_.reset(ble_.stats().sent, now);
        for (size_t i = 0; i < obd_.channelCount; i++) channelRate_[i].reset(obd_.channels[i].replies, now);
      }
      break;
    case CommandKind::Version:
      printVersion();
      break;
    case CommandKind::Protocol:
      printProtocol();
      break;
    case CommandKind::Events:
      console_.printEvents(cmd.hasArg ? cmd.arg : 0);
      break;
    case CommandKind::ProfileShow:
      printProfile();
      break;
    case CommandKind::BondStatus: {
      char line[96];
      console_.print(line, formatBondStatus(line, sizeof(line), ble_.bondStatus(false)));
      break;
    }
    case CommandKind::Restart:
    case CommandKind::ProfileSet:
    case CommandKind::BondWindow:
    case CommandKind::ForgetBonds:
      break;  // App acts on it
    case CommandKind::ToggleStatus:
      armStatus(statusRemaining_ != 0 ? 0 : config::kStatusMaxCount);
      break;
  }
  if (cmd.hasCount) armStatus(cmd.count);
}

size_t Diagnostics::tick(uint64_t nowUs, char* bleLine, size_t bleCap) {
  if ((statusRemaining_ == 0 && bleStatusRemaining_ == 0) || nowUs < nextStatusDueUs_) return 0;
  // One line for both outputs, so the rates are measured once per second.
  char line[kStatusLineMaxBytes];
  const size_t n = formatStatusLine(nowUs, line, sizeof(line));
  size_t bleLen = 0;
  if (statusRemaining_ > 0) {
    console_.print(line, n);
    statusRemaining_--;
  }
  if (bleStatusRemaining_ > 0) {
    bleLen = n < bleCap ? n : bleCap;
    memcpy(bleLine, line, bleLen);
    bleStatusRemaining_--;
  }
  nextStatusDueUs_ += config::kStatusPeriodUs;
  if (nextStatusDueUs_ <= nowUs) nextStatusDueUs_ = nextStatusGridUs(nowUs);
  return bleLen;
}

void Diagnostics::armBleStatus(uint32_t count) {
  const bool wasOff = statusRemaining_ == 0 && bleStatusRemaining_ == 0;
  bleStatusRemaining_ = count;
  if (count != 0 && wasOff) startStatusGrid();
}

size_t Diagnostics::formatBleReply(const ConsoleCommand& cmd, char* buf, size_t cap) {
  switch (cmd.kind) {
    case CommandKind::Report: {
      const JobTable jobs = {jobs_, stats_, jobCount_, loops_};
      return formatReport(buf, cap, jobs, snapshot(PlatformClock::nowUs()));
    }
    case CommandKind::Version:
      return formatVersion(buf, cap);
    case CommandKind::Protocol:
      return formatProtocol(buf, cap);
    case CommandKind::Events:
      return console_.formatEvents(buf, cap, cmd.hasArg ? cmd.arg : 0);
    case CommandKind::ProfileShow:
      return formatProfile(buf, cap);
    case CommandKind::BondStatus:
      return formatBondStatus(buf, cap, ble_.bondStatus(true));
    case CommandKind::None:
    case CommandKind::ProfileSet:
    case CommandKind::Clear:
    case CommandKind::ToggleStatus:
    case CommandKind::Restart:
    case CommandKind::BondWindow:
    case CommandKind::ForgetBonds:
      break;
  }
  return 0;
}

void Diagnostics::startStatusGrid() {
  const uint64_t now = PlatformClock::nowUs();
  frameRate_.reset(ble_.stats().sent, now);
  for (size_t i = 0; i < obd_.channelCount; i++) channelRate_[i].reset(obd_.channels[i].replies, now);
  nextStatusDueUs_ = firstStatusGridUs(now);
}

void Diagnostics::armStatus(uint32_t count) {
  const bool wasOff = statusRemaining_ == 0 && bleStatusRemaining_ == 0;
  statusRemaining_ = count;
  if (count != 0 && wasOff) startStatusGrid();
}

DeviceStatus Diagnostics::snapshot(uint64_t nowUs) const {
  DeviceStatus s = {};
  s.uptimeUs = nowUs;
  s.reset = reset_;
  s.state = machine_.state();
  s.supply = supply_.status();
  s.can = CanPort::status();
  s.canSummary = can_;
  s.obd = obd_;
  s.ble.connected = ble_.connected();
  s.ble.stats = ble_.stats();
  s.consoleDropped = console_.dropped();
  return s;
}

void Diagnostics::printReport() {
  const JobTable jobs = {jobs_, stats_, jobCount_, loops_};
  console_.printReport(jobs, snapshot(PlatformClock::nowUs()));
}

size_t Diagnostics::formatStatusLine(uint64_t nowUs, char* buf, size_t cap) {
  StatusRates rates = {};
  rates.frameCentiHz = frameRate_.sampleCentiHz(ble_.stats().sent, nowUs);
  for (size_t i = 0; i < obd_.channelCount; i++)
    rates.channelCentiHz[i] = channelRate_[i].sampleCentiHz(obd_.channels[i].replies, nowUs);
  return formatStatus(buf, cap, snapshot(nowUs), rates);
}

void Diagnostics::printVersion() {
  static char text[1024];
  console_.print(text, formatVersion(text, sizeof(text)));
}

size_t Diagnostics::formatVersion(char* buf, size_t cap) const {
  detail::Out o{buf, cap, 0};
  char line[160];
  formatBuildLine(line, sizeof(line), buildInfo());
  o.put("%s\n", line);
  o.put("Device ID: %s\n", deviceId_);
  o.put("Config: hardware %s, CAN auto 500/250 kbit/s, gateway probe at %lu kbit/s\n", board::kHardwareName,
        static_cast<unsigned long>(config::kGatewayProbeBitrate / 1000));
  const vehicle::Profile& bound = boundProfile();
  if (&bound != &vehicle::kObd2) {
    o.put("Config: profile %s, bound to VIN %s; obd2 in any other car\n", bound.name, binding_.vin);
  } else {
    o.put("Config: profile obd2, none bound\n");
  }
  o.put("Config: BLE \"%s %s\", Gnimu protocol frame v%u, %u bytes\n", config::kBleNamePrefix, deviceId_,
        static_cast<unsigned>(frame::kSpecVersion), static_cast<unsigned>(frame::kFrameBytes));
  o.put("Config: a frame every %lu ms (%lu Hz); a poll tick every %lu ms,\n     at most %lu requests, busiest %lu\n",
        static_cast<unsigned long>(bound.frameMs), static_cast<unsigned long>(vehicle::frameHz(bound)),
        static_cast<unsigned long>(bound.tickMs), static_cast<unsigned long>(config::maxRequestsPerTick(bound.tickMs)),
        static_cast<unsigned long>(config::busiestTick(bound, bound.tickMs)));
  // The bound profile's DIDs by period, fastest first: "Config: bmw-f87's
  // 0x22 DIDs every 40 ms: 4807, 480B, ...".
  uint32_t shown = 0;
  for (;;) {
    uint32_t every = 0;
    for (const uds::DidDecoder& d : bound.dids)
      if (d.every > shown && (every == 0 || d.every < every)) every = d.every;
    if (every == 0) break;
    o.put("Config: %s's 0x22 DIDs every %lu ms:", bound.name, static_cast<unsigned long>(every * bound.tickMs));
    size_t n = 0;
    for (const uds::DidDecoder& d : bound.dids)
      if (d.every == every) o.put("%s%04X", n++ ? ", " : " ", static_cast<unsigned>(d.did));
    o.put("\n");
    shown = every;
  }
  const unsigned cal = static_cast<unsigned>(config::kSupplyCalibration * 1000.0f + 0.5f);
  const CentiVolts run = centiVolts(config::kEngineRunningV);
  o.put("Config: supply calibration %u.%03u, engine running %lu.%02luV\n", cal / 1000, cal % 1000, run.whole,
        run.hundredths);
  return o.len;
}

void Diagnostics::printProtocol() {
  static char text[1024];
  console_.print(text, formatProtocol(text, sizeof(text)));
}

size_t Diagnostics::formatProtocol(char* buf, size_t cap) const {
  // The fields GnimuOBD fills, in packet order (by offset).
  struct Channel {
    char name[32];
    const char* type;
    unsigned offset;
    unsigned scale;
  };
  // Device time, then each polled channel and the supply, in packet order.
  Channel channels[obd2::kPidDecoderCount + config::kDidSlots + 2] = {};
  size_t n = 0;
  auto add = [&](const char* name, const char* unit, frame::Field f) {
    Channel& c = channels[n++];
    snprintf(c.name, sizeof(c.name), unit ? "%s (%s)" : "%s", name, unit);
    c.type = typeName(frame::info(f).type);
    c.offset = frame::info(f).offset;
    c.scale = frame::info(f).scale;
  };
  snprintf(channels[n].name, sizeof(channels[n].name), "Device time (ms)");
  channels[n].type = "int32";
  channels[n].offset = static_cast<unsigned>(frame::kDeviceTimeMsOffset);
  channels[n++].scale = 1;
  // The fields the bound profile fills on its car, and obd2 on any other.
  const vehicle::Profile& bound = boundProfile();
  uint32_t added = 0;
  for (const vehicle::Profile* p : {&bound, &vehicle::kObd2}) {
    config::ObdPoll polls[vehicle::kMaxObdPolls] = {};
    const size_t count = vehicle::obdPolls(*p, polls);
    for (size_t i = 0; i < count; i++) {
      const uint32_t bit = 1u << frame::info(polls[i].field).bit;
      if (polls[i].every == 0 || (added & bit)) continue;
      added |= bit;
      const obd2::PidDecoder* d = obd2::decoderFor(polls[i].field);
      add(d->name, d->field == frame::Field::EngineSpeed ? nullptr : d->unit, d->field);
    }
  }
  const uint32_t vehicleFields = profileFillMask(bound);
  for (const uds::DidDecoder& d : bound.dids) {
    const uint32_t bit = 1u << frame::info(d.field).bit;
    if ((vehicleFields & bit) && !(added & bit)) {
      added |= bit;
      add(d.name, d.unit[0] ? d.unit : nullptr, d.field);
    }
  }
  add("Supply voltage", "V", frame::Field::SupplyVoltage);
  // By offset, as the packet lays them out.
  for (size_t i = 1; i < n; i++)
    for (size_t j = i; j > 0 && channels[j].offset < channels[j - 1].offset; j--) {
      const Channel t = channels[j];
      channels[j] = channels[j - 1];
      channels[j - 1] = t;
    }
  // Laid out like AutoXDL's custom sensor form: the device settings, then one
  // row per channel with the form's columns in its order.
  size_t wName = 4;  // "Name"
  for (size_t i = 0; i < n; i++)
    if (detail::displayWidth(channels[i].name) > wName) wName = detail::displayWidth(channels[i].name);
  detail::Out o{buf, cap, 0};
  o.put("%s Protocol\n", config::kBleNamePrefix);
  o.put("  Service         %s\n", frame::kServiceUuid);
  o.put("  Notify          %s\n", frame::kFrameUuid);
  o.put("  Packet length   %u\n\n", static_cast<unsigned>(frame::kFrameBytes));
  o.put("  ");
  o.left("Name", wName + 2);
  o.put("Type    Offset  Scale\n");
  for (size_t i = 0; i < n; i++) {
    const Channel& c = channels[i];
    o.put("  ");
    o.left(c.name, wName + 2);
    o.left(c.type, 6);
    o.right(static_cast<unsigned long>(c.offset), 8);
    o.right(static_cast<unsigned long>(c.scale), 7);
    o.put("\n");
  }
  return o.len;
}

size_t Diagnostics::formatSchema(char* buf, size_t cap) const {
  const FillMask fills[] = {
      {"vehicle", vehicleFillMask(boundProfile())},
      {"power", powerFillMask()},
  };
  return formatSchemaJson(buf, cap, frame::kSpecVersion, config::kBleNamePrefix, vehicle::frameHz(boundProfile()), fills,
                          sizeof(fills) / sizeof(fills[0]));
}

size_t Diagnostics::formatDeviceInfo(char* buf, size_t cap) const {
  char emit[12], run[12], cal[12], probe[12];
  snprintf(probe, sizeof(probe), "%lu", static_cast<unsigned long>(config::kGatewayProbeBitrate / 1000));
  snprintf(emit, sizeof(emit), "%lu", static_cast<unsigned long>(vehicle::frameHz(boundProfile())));
  const CentiVolts r = centiVolts(config::kEngineRunningV);
  snprintf(run, sizeof(run), "%lu.%02lu", r.whole, r.hundredths);
  const unsigned k = static_cast<unsigned>(config::kSupplyCalibration * 1000.0f + 0.5f);
  snprintf(cal, sizeof(cal), "%u.%03u", k / 1000, k % 1000);
  // The bound profile's Mode 0x01 PIDs: "0C,11,...".
  const vehicle::Profile& bound = boundProfile();
  config::ObdPoll polls[vehicle::kMaxObdPolls] = {};
  const size_t count = vehicle::obdPolls(bound, polls);
  char pids[3 * config::kObdChannelCount + 1] = "";
  size_t at = 0;
  for (size_t i = 0; i < count; i++) {
    if (polls[i].every == 0) continue;
    const obd2::PidDecoder* d = obd2::decoderFor(polls[i].field);
    at += static_cast<size_t>(snprintf(pids + at, sizeof(pids) - at, "%s%02X", at ? "," : "", d->pid));
  }
  // Its DIDs: "5881,586F", empty for none.
  char dids[5 * kMaxDidChannels + 1] = "";
  at = 0;
  for (const uds::DidDecoder& d : bound.dids)
    at += static_cast<size_t>(
        snprintf(dids + at, sizeof(dids) - at, "%s%04X", at ? "," : "", static_cast<unsigned>(d.did)));
  const CfgItem cfg[] = {
      {"hw", board::kHardwareName, true},
      {"vehicle", bound.name, true},
      {"can", "auto 500/250", true},
      {"probe_kbps", probe, false},
      {"emit_hz", emit, false},
      {"run_v", run, false},
      {"supply_cal", cal, false},
      {"pids", pids, true},
      {"dids", dids, true},
  };
  // The commands Control accepts: the protocol's, less O (no System OFF),
  // and PROFILE with each profile's name.
  char control[64 + 24 * vehicle::kProfileCount];
  at = static_cast<size_t>(snprintf(control, sizeof(control), "[\"R\",\"C\",\"B\",\"U\""));
  for (const vehicle::Profile* p : vehicle::kProfiles)
    at += static_cast<size_t>(snprintf(control + at, sizeof(control) - at, ",\"PROFILE %s\"", p->name));
  snprintf(control + at, sizeof(control) - at, "]");
  // The commands the BLE Console accepts: the report-only ones, and a number
  // for status lines ("20", as the protocol lists one).
  return formatDeviceInfoJson(buf, cap, buildInfo(), cfg, sizeof(cfg) / sizeof(cfg[0]),
                              "[\"D\",\"E\",\"E 10\",\"V\",\"P\",\"PROFILE\",\"S\",\"20\"]", control);
}

const vehicle::Profile& Diagnostics::boundProfile() const {
  return vehicle::boundProfile(binding_);
}

size_t Diagnostics::formatProfile(char* buf, size_t cap) const {
  detail::Out o{buf, cap, 0};
  const vehicle::Profile& bound = boundProfile();
  if (&bound != &vehicle::kObd2) {
    o.put("Profile: %s, bound to VIN %s\n", bound.name, binding_.vin);
  } else {
    o.put("Profile: obd2, none bound\n");
  }
  if (obd_.ecuFound) {
    o.put("This car: VIN %s, running %s (%s)\n", obd_.vin[0] ? obd_.vin : "none", obd_.profile ? obd_.profile : "obd2",
          sessionReasonText(obd_.profileReason));
  } else {
    o.put("This car: not found yet\n");
  }
  o.put("Profiles:");
  for (const vehicle::Profile* p : vehicle::kProfiles) o.put(" %s", p->name);
  o.put("\nPROFILE <name> binds one to this car; PROFILE obd2 clears it\n");
  return o.len;
}

void Diagnostics::printProfile() {
  char text[256];
  console_.print(text, formatProfile(text, sizeof(text)));
}

}  // namespace gnimu
