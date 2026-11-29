// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

// Gnimu-CAN settings: the values chosen for a build. Each one is checked when
// the firmware compiles (src/app/SystemConfig.h), so a value out of range
// fails the build with a message saying why. The constants the firmware's
// timing and safety depend on are in src/app/SystemConfig.h, not here.

#include <stdint.h>

#include "src/protocol/layout_v1.h"

namespace gnimu {
namespace config {

// BLE

// Gnimu protocol frames sent per second while a client is subscribed. The target is
// 30-50, above the GNSS rate of the app's own position source
// (docs/architecture.md, Emit rate).
constexpr uint32_t kEmitRateHz = 30;
// Advertised name is "<prefix> <10-digit device ID>"; the prefix is also the
// Device Information model string and the schema's product name.
constexpr char kBleNamePrefix[] = "Gnimu-CAN";
// Device Information manufacturer string.
constexpr char kBleManufacturer[] = "Gnimu Labs";

// Supply voltage

// The ADC and the divider read slightly off; this corrects it. Measure the
// supply with a meter at the board's 12V input, read the Supply value from
// the D report, and multiply this by meter / reported. 1.0 = no correction.
// The breadboard read about 1% low; the first 12V carrier v1.0 board about
// 2.8% low before correction (a best fit to 12.1, 12.7 and 14.3V metered,
// within 0.04V at each).
constexpr float kSupplyCalibration = 1.028f;
// At or above: the alternator is charging, so the engine is running. Only
// for the vehicle activity in the log and reports: RPM, when fresh, decides.
constexpr float kEngineRunningV = 13.2f;

// CAN

// The gateway probe (docs/architecture.md, Bring-up): with the bus silent,
// the car may be on behind a gateway, so the device sends one single-shot
// OBD-II request to see, at this bit rate, which nearly every gatewayed car
// uses.
constexpr uint32_t kGatewayProbeBitrate = 500000;

// OBD-II polling

// Multi-PID polling (docs/architecture.md, Polling): one request every
// kObdCycleMs, asking for each channel whose turn it is, up to
// kObdMaxPidsPerRequest at once. 1 asks for one PID per request, always.
// A car that can't take several PIDs per request falls back to one by itself.
constexpr uint32_t kObdCycleMs = 20;
constexpr uint32_t kObdMaxPidsPerRequest = 6;

// The Mode 01 channels: which to poll and how often. A period of 0 turns a
// channel off; any other is a whole number of cycles (kObdCycleMs). With
// several PIDs per request, a channel is in every period / cycle'th request,
// so its rate is exact while the car answers within a cycle. One PID per
// request, the periods are targets: the car's reply rate is shared between
// the channels. The D report and status line show the rate each one actually
// gets. Order matters: ECU discovery prefers the ECU supporting the first
// channels, and the status line shows the first four polled. How each PID
// decodes is fixed by the standard (src/core/Obd2Pids.h).
struct ObdPoll {
  gnimu_frame::v1::Field field;
  uint32_t periodMs;
};
using F = gnimu_frame::v1::Field;
constexpr ObdPoll kObdPolls[] = {
    {F::EngineSpeed, 20},            // PID 0C, 50 Hz
    {F::ThrottlePosition, 20},       // PID 11, 50 Hz
    {F::AcceleratorPedal, 100},      // PID 49, 10 Hz
    {F::VehicleSpeed, 100},          // PID 0D, 10 Hz
    {F::Boost, 100},                 // PID 0B minus 33 (read every 5 s), 10 Hz
    {F::CoolantTemp, 1000},          // PID 05, 1 Hz
    {F::IntakeAirTemp, 1000},        // PID 0F, 1 Hz
    {F::OilTemp, 1000},              // PID 5C, 1 Hz
    {F::ChargeAirCoolerTemp, 1000},  // PID 77, 1 Hz
    {F::AmbientTemp, 5000},          // PID 46, every 5 s
    {F::FuelLevel, 5000},            // PID 2F, every 5 s
};
// Several PIDs per request: 50 requests a second, the busiest carrying 3
// PIDs. One PID per request, these ask for about 135 a second, more than the
// M2 answers (69 a second, docs/car-test.md): each channel then gets a share
// in proportion to its period.
// At most this many requests a second across all channels, whatever the
// periods add up to, so the car's diagnostic bus never sees more.
constexpr uint32_t kMaxObdRequestsPerSec = 100;
// At or above this, with fresh RPM, the engine is running whatever the supply
// voltage says.
constexpr float kEngineRunningMinRpm = 400.0f;

}  // namespace config
}  // namespace gnimu
