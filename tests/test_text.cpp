// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

// The console's and BLE's text: the build line, the report and status line
// fit their buffers in the worst case, and the JSON documents come out as the
// Gnimu protocol specifies.

#include <assert.h>
#include <stdio.h>
#include <string.h>

#include <initializer_list>

#include "../code/GnimuOBD/src/core/BleJson.h"
#include "../code/GnimuOBD/src/core/BondStatus.h"
#include "../code/GnimuOBD/src/core/BuildInfo.h"
#include "../code/GnimuOBD/src/core/ConsoleHelp.h"
#include "../code/GnimuOBD/src/core/Report.h"
#include "../code/GnimuOBD/src/core/StatusLine.h"

using namespace gnimu;

static void testBuildLine() {
  const BuildInfo b = {"v0.1.0", "7f7efe5f4d6a", "2026-11-04T17:27:43Z", "esp32c6"};
  char buf[128];
  formatBuildLine(buf, sizeof(buf), b);
  assert(strcmp(buf, "BUILD,version=v0.1.0,revision=7f7efe5f4d6a,utc=2026-11-04T17:27:43Z,target=esp32c6") == 0);
}

// Every counter at its widest, so the formatted text is as long as it gets.
static DeviceStatus worstCase() {
  DeviceStatus d = {};
  d.uptimeUs = UINT64_MAX / 2;
  d.reset = makeResetRecord(ResetCause::Software, restartCode(RestartReason::Requested));
  d.state = RunState::WaitingForVehicle;
  d.supply = {true, 36.0f, SupplyLevel::EngineRunning};
  d.ble.connected = true;
  d.ble.stats.sent = d.ble.stats.failed = d.ble.stats.refused = d.ble.stats.maxSendUs = UINT32_MAX;
  d.ble.stats.mtu = UINT16_MAX;
  d.consoleDropped = UINT32_MAX;
  d.obd.ecuFound = true;
  d.obd.responseId = 0x7EF;
  d.obd.requestId = 0x7E7;
  d.obd.answeredEcus = 0xFF;
  // The longest VIN, profile name and reason, with a binding shown.
  d.obd.profile = "abcdefghijklmno";
  d.obd.profileReason = SessionReason::NoVin;
  snprintf(d.obd.vin, sizeof(d.obd.vin), "WBS2U7C00TEST0001");
  snprintf(d.obd.bound, sizeof(d.obd.bound), "abcdefghijklmno");
  d.obd.channelCount = kMaxObdChannels;
  for (size_t i = 0; i < kMaxObdChannels; i++) {
    ObdChannelView& c = d.obd.channels[i];
    c = {"Intake air", "\xC2\xB0" "C", 0xFF, ChannelState::Silent, UINT32_MAX, UINT32_MAX, UINT32_MAX,
         UINT32_MAX, UINT32_MAX, UINT32_MAX, UINT32_MAX, true, UINT32_MAX, -16383.75f};
  }
  d.obd.ticking = true;
  d.obd.tickMs = UINT32_MAX;
  d.obd.ticks = {UINT32_MAX, UINT32_MAX, UINT32_MAX, UINT32_MAX};
  d.obd.activity = VehicleActivity::EngineRunning;
  return d;
}

static void testReportFits() {
  Job jobs[7];
  JobStats stats[7];
  const char* names[] = {"can", "poll", "emit", "power", "ble", "led", "console"};
  for (size_t i = 0; i < 7; i++) {
    jobs[i] = {names[i], 1000, 1000, nullptr, nullptr};
    stats[i].runs = stats[i].overruns = stats[i].skipped = stats[i].maxUs = stats[i].maxLateUs = UINT32_MAX;
    stats[i].totalUs = UINT64_MAX / 2;
  }
  const JobTable t = {jobs, stats, 7, UINT32_MAX};
  static char buf[kReportMaxBytes];
  const size_t n = formatReport(buf, sizeof(buf), t, worstCase());
  assert(n + 1 < sizeof(buf));  // room to spare: nothing was cut off
  assert(strstr(buf, "Console: dropped") != nullptr);
  assert(strstr(buf, "OBD: VIN WBS2U7C00TEST0001, profile abcdefghijklmno\n"
                     "     (no VIN from the car, bound to abcdefghijklmno)\n") != nullptr);
}

// The widest a device's counters get in practice (a week of uptime and more):
// 8 or 9 digits for the counts, TEC and REC at their hardware maximum, the
// longest names and values. Every line below the job table stays within
// kReportLineColumns, so it reads unwrapped on a phone.
static DeviceStatus widestInPractice() {
  DeviceStatus d = worstCase();
  d.can = {true, true, true, 500000, 255, 255, 99999999, 99999999};
  d.canSummary.trafficBitrate = 500000;
  d.canSummary.framesSeen = 999999999;
  d.canSummary.probes = 99999999;
  d.canSummary.lastProbe = ProbeResult::NoReply;
  d.obd.requestId = obd2::kFunctionalRequestId;  // ", everyone" too
  for (size_t i = 0; i < kMaxObdChannels; i++) {
    ObdChannelView& c = d.obd.channels[i];
    c = {"Intake air", "km/h", 0xFF, i % 2 ? ChannelState::Silent : ChannelState::Polling, 99999, 99999999,
         99999999, 99999999, 99999999, 9999, 9999, true, 99999999, -16383.75f};
  }
  d.ble.stats.sent = 999999999;
  d.ble.stats.failed = d.ble.stats.refused = 99999999;
  d.ble.stats.maxSendUs = 99999;
  d.ble.stats.mtu = 517;
  d.obd.bundling = true;
  d.obd.bundles = {true, false, BundleFault::None, 999999999, 999999999, 999999999, 99999999};
  d.obd.tickMs = 1000;
  d.obd.ticks = {999999999, 99999999, 999999999, 99};
  // A vehicle profile with the most DIDs the reports hold.
  d.obd.didCount = kMaxDidChannels;
  d.obd.didActive = true;
  d.obd.didsPerRequest = 3;
  d.obd.didStats = {true, 999999999, 999999999, 99999999, 99999999, 99999999};
  for (size_t i = 0; i < kMaxDidChannels; i++) {
    d.obd.dids[i] = {"Intake air", "km/h", 0xFFFF, i % 2 ? ChannelState::Silent : ChannelState::Polling, 99999,
                     99999999, 99999999, 99999999, 99999999, 9999, 9999, true, 99999999, -16383.75f};
  }
  return d;
}

// Display columns: UTF-8 continuation bytes take none.
static size_t columns(const char* s, size_t n) {
  size_t c = 0;
  for (size_t i = 0; i < n; i++)
    if ((static_cast<unsigned char>(s[i]) & 0xC0) != 0x80) c++;
  return c;
}

static void testReportLinesFitAPhone() {
  Job jobs[1] = {{"can", 5000, 2000, nullptr, nullptr}};
  JobStats stats[1] = {};
  const JobTable t = {jobs, stats, 1, 0};
  // As it is, with nothing to poll, and after multi-PID polling fell back.
  for (int variant = 0; variant < 3; variant++) {
    DeviceStatus d = widestInPractice();
    if (variant == 1) {
      d.obd.ecuFound = false;
      d.obd.nothingToPoll = true;
    }
    if (variant == 2) {
      d.obd.bundles.active = false;
      d.obd.bundles.fellBack = true;
      d.obd.bundles.fault = BundleFault::NoRest;
    }
    static char buf[kReportMaxBytes];
    const size_t n = formatReport(buf, sizeof(buf), t, d);
    size_t start = 0, lines = 0;
    for (size_t i = 0; i < n; i++) {
      if (buf[i] != '\n') continue;
      const char first = buf[start];
      // The job table (rows, rules and the RT row) widens with its counters.
      if (first != '|' && first != '=' && first != '-') {
        if (columns(buf + start, i - start) > kReportLineColumns) {
          printf("too wide (%zu): %.*s\n", columns(buf + start, i - start), static_cast<int>(i - start), buf + start);
          assert(false);
        }
        lines++;
      }
      start = i + 1;
    }
    assert(lines > 20);
  }
  // The channel lines wrap onto an indented second line.
  static char buf[kReportMaxBytes];
  formatReport(buf, sizeof(buf), t, widestInPractice());
  assert(strstr(buf, "requests 99999999\n     replies 99999999") != nullptr);
  assert(strstr(buf, "NOT ANSWERING, every 99999 ms") != nullptr);
  assert(strstr(buf, "OBD: multi-PID 999999999 requests, 1.0 PIDs each\n") != nullptr);
  assert(strstr(buf, "Polling: a tick every 1000 ms, busiest 99 requests\n"
                     "     ticks 999999999, late 99999999, dropped requests 999999999\n") != nullptr);
  assert(strstr(buf, "UDS: 0x22 one DID per request (several failed), requests 999999999\n") != nullptr);
  assert(strstr(buf, "\n     skipped turns 99999999\n") != nullptr);
  assert(strstr(buf, "UDS: FFFF Intake air: -16383.8 km/h, every 99999 ms, requests 99999999\n") != nullptr);
  // The whole report fits its buffer: the last line is there.
  assert(strstr(buf, "Console: dropped") != nullptr);
}

// The boot log's command help: every command, the number explained, the
// commands BLE refuses marked USB only, and every line within 73 columns.
static void testConsoleHelp() {
  char buf[640];
  const size_t n = formatConsoleHelp(buf, sizeof(buf), 3600);
  assert(n > 0 && n + 1 < sizeof(buf) && buf[n - 1] == '\n');
  for (const char* want : {"D report", "E event log", "E n", "V version", "P protocol", "A number 0-3600",
                           "0 stops", "USB or BLE Control: C clear", "R restart", "B bonding window",
                           "U forget bonds", "S BLE bonding", "USB only: L status on/off (up to 3600 lines)",
                           "PROFILE: the vehicle profile", "PROFILE <name> bind", "sent twice within 10 s"})
    assert(strstr(buf, want) != nullptr);
  assert(strstr(buf, "N =") == nullptr);  // not an N command
  assert(strstr(buf, "W ") == nullptr);   // stay awake went with sleep
  size_t start = 0;
  for (size_t i = 0; i < n; i++) {
    if (buf[i] != '\n') continue;
    assert(columns(buf + start, i - start) <= kReportLineColumns);
    start = i + 1;
  }
}

// A support bitmap's log lines: the PIDs it lists, wrapped within the
// report's width, "none" for none.
static void testSupportLines() {
  char buf[obd2::kSupportLinesMax];
  size_t n = obd2::formatSupportLines(buf, sizeof(buf), 0x7E9, 0x00, 0x98180001, kReportLineColumns);
  assert(strcmp(buf, "OBD: 0x7E9 PIDs 01-20 (98180001): 01 04 05 0C 0D 20\n") == 0 && n == strlen(buf));
  // Every PID: wrapped, each line within the width, all 32 listed.
  n = obd2::formatSupportLines(buf, sizeof(buf), 0x7E8, 0x60, 0xFFFFFFFF, kReportLineColumns);
  assert(n + 1 < sizeof(buf));
  assert(strncmp(buf, "OBD: 0x7E8 PIDs 61-80 (FFFFFFFF): 61 62", 39) == 0);
  assert(strstr(buf, "\n     ") != nullptr && strstr(buf, " 80\n") != nullptr);
  size_t start = 0;
  for (size_t i = 0; i < n; i++) {
    if (buf[i] != '\n') continue;
    assert(i - start <= kReportLineColumns);
    start = i + 1;
  }
  for (unsigned pid = 0x61; pid <= 0x80; pid++) {
    char want[5];
    snprintf(want, sizeof(want), " %02X", pid);
    assert(strstr(buf + 33, want) != nullptr);  // after the "(...):"
  }
  obd2::formatSupportLines(buf, sizeof(buf), 0x7E8, 0x20, 0, kReportLineColumns);
  assert(strcmp(buf, "OBD: 0x7E8 PIDs 21-40 (00000000): none\n") == 0);
  // Too little room: cut short, never overrun.
  char tiny[20];
  n = obd2::formatSupportLines(tiny, sizeof(tiny), 0x7E8, 0x00, 0xFFFFFFFF, kReportLineColumns);
  assert(n == strlen(tiny) && n < sizeof(tiny));
}

static void testStatusLineFits() {
  char buf[kStatusLineMaxBytes];
  StatusRates r = {};
  r.frameCentiHz = UINT32_MAX;
  for (size_t i = 0; i < kMaxObdChannels; i++) r.channelCentiHz[i] = UINT32_MAX;
  const size_t n = formatStatus(buf, sizeof(buf), worstCase(), r);
  assert(n + 1 < sizeof(buf));
  assert(buf[n - 1] == '\n');
}

static void testSchemaJson() {
  const FillMask fills[] = {{"vehicle", 3}, {"power", 1}};
  char buf[kBleJsonMaxBytes];
  formatSchemaJson(buf, sizeof(buf), 1, "Gnimu-OBD", 20, fills, 2);
  assert(strcmp(buf, "{\"v\":1,\"d\":\"Gnimu-OBD\",\"r\":20,\"fill\":{\"vehicle\":3,\"power\":1}}") == 0);
}

// S: each case an app tells apart, and the USB form without a client.
static void testBondStatus() {
  char buf[96];
  BondStatus s;
  s.maxBonds = 3;
  s.client = BondStatus::Client::NotBonded;
  s.windowLeftS = 87;
  s.bonds = 1;
  formatBondStatus(buf, sizeof(buf), s);
  assert(strcmp(buf, "not bonded - bonding window open for 87 s, 1 of 3 bonds kept\n") == 0);
  s.client = BondStatus::Client::Bonded;
  s.windowLeftS = 0;
  s.bonds = 2;
  formatBondStatus(buf, sizeof(buf), s);
  assert(strcmp(buf, "bonded - bonding window closed, 2 of 3 bonds kept\n") == 0);
  s.client = BondStatus::Client::None;
  s.bonds = 3;
  const size_t n = formatBondStatus(buf, sizeof(buf), s);
  assert(strcmp(buf, "bonding window closed, 3 of 3 bonds kept\n") == 0 && n == strlen(buf));
  // Cut short, never overrun.
  char small[12];
  assert(formatBondStatus(small, sizeof(small), s) < sizeof(small) && strlen(small) < sizeof(small));
}

static void testDeviceInfoJson() {
  const BuildInfo b = {"v0.1.0", "7f7efe5f4d6a", "2026-11-04T17:27:43Z", "esp32c6"};
  const CfgItem cfg[] = {{"hw", "12v", true}, {"emit_hz", "20", false}};
  char buf[kBleJsonMaxBytes];
  formatDeviceInfoJson(buf, sizeof(buf), b, cfg, 2);
  assert(strcmp(buf, "{\"v\":1,\"build\":{\"rev\":\"7f7efe5f4d6a\",\"utc\":\"2026-11-04T17:27:43Z\","
                     "\"target\":\"esp32c6\"},\"cfg\":{\"hw\":\"12v\",\"emit_hz\":20}}") == 0);
  // With the Console's commands.
  formatDeviceInfoJson(buf, sizeof(buf), b, cfg, 2, "[\"D\",\"E\"]");
  assert(strcmp(buf, "{\"v\":1,\"build\":{\"rev\":\"7f7efe5f4d6a\",\"utc\":\"2026-11-04T17:27:43Z\","
                     "\"target\":\"esp32c6\"},\"cfg\":{\"hw\":\"12v\",\"emit_hz\":20},"
                     "\"console\":[\"D\",\"E\"]}") == 0);
  // And Control's.
  formatDeviceInfoJson(buf, sizeof(buf), b, cfg, 2, "[\"D\"]", "[\"R\",\"U\"]");
  assert(strcmp(buf, "{\"v\":1,\"build\":{\"rev\":\"7f7efe5f4d6a\",\"utc\":\"2026-11-04T17:27:43Z\","
                     "\"target\":\"esp32c6\"},\"cfg\":{\"hw\":\"12v\",\"emit_hz\":20},"
                     "\"console\":[\"D\"],\"control\":[\"R\",\"U\"]}") == 0);
}

int main() {
  testBuildLine();
  testBondStatus();
  testReportFits();
  testStatusLineFits();
  testReportLinesFitAPhone();
  testConsoleHelp();
  testSupportLines();
  testSchemaJson();
  testDeviceInfoJson();
  printf("test_text: ok\n");
  return 0;
}
