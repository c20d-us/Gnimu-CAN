// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

// GnimuOBD settings: the values chosen for a build. Each one is checked when
// the firmware compiles (src/app/SystemConfig.h), so a value out of range
// fails the build with a message saying why. The constants the firmware's
// timing and safety depend on are in src/app/SystemConfig.h, not here.

#include <stdint.h>

#include "src/core/vendor/gnimu_frame/layout_v1.h"

namespace gnimu {
namespace config {

// BLE

// Advertised name is "<prefix> <10-digit device ID>"; the prefix is also the
// Device Information model string and the schema's product name. Some apps
// pick devices out of a scan by the name they expect, so set the name they
// look for if yours does. Up to 19 characters.
constexpr char kBleNamePrefix[] = "Gnimu-CAN";
// Device Information manufacturer string.
constexpr char kBleManufacturer[] = "Gnimu Labs";

// Supply voltage

// The ADC and the divider read slightly off; this corrects it. Measure the
// supply with a meter at the board's 12V input, read the Supply value from
// the D report, and multiply this by meter / reported. 1.0 = no correction.
constexpr float kSupplyCalibration = 1.028f;
// At or above: the alternator is charging, so the engine is running. Only
// for the vehicle activity in the log and reports: RPM, when fresh, decides.
constexpr float kEngineRunningV = 13.2f;

// CAN

// The gateway probe's bit rate (docs/architecture.md, Bring-up): nearly
// every gatewayed car uses 500 kbit/s.
constexpr uint32_t kGatewayProbeBitrate = 500000;

// OBD-II polling

// The most Mode 0x01 PIDs in one request (docs/architecture.md, Polling):
// 1 to 6 (SAE J1979). A car that can't take several falls back to one by
// itself, so 6 costs nothing on such a car.
constexpr uint32_t kObdMaxPidsPerRequest = 6;

// The Mode 0x01 channels: which to poll and how often, in ticks of the poll
// schedule (the bound profile's tickMs, docs/architecture.md, Polling); 0
// turns a channel off. Order matters: ECU discovery prefers the ECU that
// supports the first channels, and the status line shows the first four
// polled. How each PID decodes is fixed by the standard (src/core/Obd2Pids.h).
struct ObdPoll {
  gnimu_frame::v1::Field field;
  uint32_t every;  // ticks
};
using F = gnimu_frame::v1::Field;
// The periods in ms are on obd2's 50 ms tick; another profile's tick scales
// them (bmw-f87's 40 ms: 1 s becomes 800 ms).
constexpr ObdPoll kObdPolls[] = {
    {F::EngineSpeed, 1},           // PID 0x0C, every tick: 50 ms
    {F::ThrottlePosition, 1},      // PID 0x11, every tick
    {F::AcceleratorPedal, 1},      // PID 0x49, every tick
    {F::VehicleSpeed, 2},          // PID 0x0D, 100 ms
    {F::Boost, 2},                 // PID 0x0B minus 0x33 (read every 5 s), 100 ms
    {F::CoolantTemp, 20},          // PID 0x05, 1 s
    {F::IntakeAirTemp, 20},        // PID 0x0F, 1 s
    {F::OilTemp, 20},              // PID 0x5C, 1 s
    {F::ChargeAirCoolerTemp, 20},  // PID 0x77, 1 s
    {F::AmbientTemp, 100},         // PID 0x46, 5 s
    {F::FuelLevel, 100},           // PID 0x2F, 5 s
};
// At most this many requests a second across all channels, whatever the
// periods add up to, so the car's diagnostic bus never sees more.
constexpr uint32_t kMaxObdRequestsPerSec = 100;
// At or above this, with fresh RPM, the engine is running whatever the supply
// voltage says.
constexpr float kEngineRunningMinRpm = 400.0f;

}  // namespace config
}  // namespace gnimu
