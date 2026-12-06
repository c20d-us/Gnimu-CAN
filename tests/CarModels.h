// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

// The cars the fake car plays (FakeCar.h), from what the real ones did
// (docs/car-test.md, docs/refresh-test.md, docs/uds-probe-test.md), and some
// awkward ones no car has shown yet but some car will.

#include "FakeCar.h"

namespace gnimu {
namespace fake {

// Engine values that move, so a value from the wrong moment or the wrong
// PID shows. Temperatures are raw (°C + 40).
inline Pid rpm(uint32_t stopAtMs = kNever) {
  return {0x0C, 2, raw(2, [stopAtMs](uint32_t t) {
            if (t >= stopAtMs) return 0u;
            const uint32_t p = t % 4000, up = p < 2000 ? p : 4000 - p;
            return (800 + up * 26 / 10) * 4;  // 800-6000 rpm and back every 4 s
          })};
}
inline Pid throttle() { return {0x11, 1, triangle(1, 30, 220, 3000)}; }
inline Pid pedal() { return {0x49, 1, triangle(1, 37, 230, 2600)}; }
inline Pid speed() { return {0x0D, 1, triangle(1, 0, 120, 20000)}; }
inline Pid manifold() { return {0x0B, 1, triangle(1, 30, 200, 3400)}; }
inline Pid baro() { return {0x33, 1, fixed(1, 101)}; }
inline Pid coolant() { return {0x05, 1, triangle(1, 100, 130, 60000)}; }
inline Pid intakeAir() { return {0x0F, 1, fixed(1, 58)}; }
inline Pid ambient() { return {0x46, 1, fixed(1, 52)}; }
inline Pid oilTemp() { return {0x5C, 1, triangle(1, 90, 140, 90000)}; }
inline Pid fuel() { return {0x2F, 1, fixed(1, 254)}; }
// Charge air cooler temperature: a byte saying which sensors, then four.
inline Pid chargeAir() {
  return {0x77, 5, [](uint32_t t, uint8_t* out) {
            const uint8_t v[] = {0x01, static_cast<uint8_t>(70 + t / 1000 % 20), 0, 0, 0};
            memcpy(out, v, 5);
          }};
}
// Coolant as PID 0x67, two sensors (Hyundai's Smartstream has no 0x05).
inline Pid coolant67() {
  return {0x67, 3, [](uint32_t t, uint8_t* out) {
            const uint8_t v[] = {0x01, static_cast<uint8_t>(81 + t / 2000 % 12), 0};
            memcpy(out, v, 3);
          }};
}

// Made-up VINs, each with its maker's code (VIN positions 1-3).
constexpr const char* kPlainVin = "1G1TEST0000000001";
constexpr const char* kM2Vin = "WBS2U7C00TEST0001";
constexpr const char* kSantaCruzVin = "5NTJCDAE0TEST0001";

// An engine ECU with every PID in the table, answering on 0x7E8 to both
// addresses: the car nothing goes wrong on, before each awkward change.
inline EcuModel plainEngine() {
  EcuModel e;
  e.vin = kPlainVin;
  e.pids = {coolant(), manifold(), rpm(),     speed(),     intakeAir(), throttle(), fuel(),
            baro(),    ambient(),  pedal(),   oilTemp(),   chargeAir()};
  return e;
}

// BMW M2 (F87, N55 DME), 2026-11-26 to 2026-12-05:
// - one ECU, the DME on 0x7E8; the gateway passes only requests to 0x7DF,
//   but flow control to 0x7E0;
// - every table PID but 0x77, and 0x68;
// - replies about 10 ms, Mode 0x01 up to 22;
// - Mode 0x01 values refresh every 200 ms, 0x22 every 10-20 ms;
// - 0x22 at most two DIDs a request; gear 0 neutral, 1-6, 7 reverse; oil
//   pressure absolute hPa (1071 cold with the engine off).
inline EcuModel m2Dme(uint32_t engineStopMs = kNever, uint32_t multiOffMs = kNever) {
  EcuModel e;
  e.vin = kM2Vin;
  e.physical = false;
  e.pids = {coolant(), manifold(), rpm(engineStopMs), speed(), intakeAir(), throttle(), fuel(), baro(), ambient(),
            pedal(), oilTemp(), {0x68, 3, fixed(3, 0x01403C)}};
  e.multiOffAtMs = multiOffMs;
  // Calibrated against the 2026-12-05 drive: with a fifth of Mode 0x01
  // replies late, bmw-f87 as it was then (RPM, throttle and pedal on Mode
  // 0x01) deferred about 18% of its 0x22 lines (16% on the drive).
  e.replyMinMs = 8;
  e.replyMaxMs = 12;
  e.latePercent = 20;
  e.lateMaxMs = 22;
  e.refreshMs = 200;
  e.didRefreshMs = 10;
  e.maxDids = 2;
  e.dids = {
      {0x4807, 2, raw(2, [engineStopMs](uint32_t t) {  // RPM, 0.25 rpm: 800-6000 and back every 4 s
         if (t >= engineStopMs) return 0u;
         const uint32_t p = t % 4000, up = p < 2000 ? p : 4000 - p;
         return (800 + up * 26 / 10) * 4;
       })},
      {0x480B, 2, triangle(2, 0, 65535, 2600)},           // pedal
      {0x4600, 2, triangle(2, 0, 4000, 3000)},            // throttle
      {0x5881, 1, raw(1, [](uint32_t t) {
         const uint8_t gears[] = {0, 1, 2, 3, 7};  // 7: reverse
         return static_cast<uint32_t>(gears[t / 2000 % 5]);
       })},
      {0x586F, 2, triangle(2, 1000, 5000, 1500)},  // oil pressure, absolute hPa
      {0x4205, 2, triangle(2, 12800, 28000, 3400)},  // boost, absolute, 0.078125 hPa: 100-219 kPa
  };
  return e;
}
inline std::vector<EcuModel> m2(uint32_t engineStopMs = kNever, uint32_t multiOffMs = kNever) {
  return {m2Dme(engineStopMs, multiOffMs)};
}

// Hyundai Santa Cruz, 2026-11-25 to 2026-11-29:
// - the engine on 0x7E8 and the transmission on 0x7E9 answer the functional
//   request; the engine also answers its own address;
// - the engine lists 0x67 but not 0x05, and nothing lists 0x5C (or 0x77);
//   the transmission lists only 0x01;
// - replies of one frame about 10 ms; flow control takes about 9 ms to bring
//   the rest, so replies of several frames take 19-26 ms;
// - 0x22: anything it doesn't know is refused (0x31);
// - both give the VIN (assumed: not yet read from the car).
// Each value refreshes at any time: its Mode 0x01 refresh is still to be
// measured (docs/refresh-test.md, session 4).
inline std::vector<EcuModel> santaCruz(uint32_t engineStopMs = kNever, uint32_t multiOffMs = kNever,
                                       uint32_t offMs = kNever) {
  EcuModel engine;
  engine.vin = kSantaCruzVin;
  engine.pids = {manifold(), rpm(engineStopMs), speed(), intakeAir(), throttle(), fuel(), baro(),
                 ambient(),  pedal(),           coolant67()};
  engine.replyMinMs = 9;
  engine.replyMaxMs = 11;
  engine.restAfterFcMs = 9;
  engine.multiOffAtMs = multiOffMs;
  engine.offAtMs = offMs;
  EcuModel transmission;
  transmission.index = 1;
  transmission.vin = kSantaCruzVin;
  transmission.pids = {{0x01, 4, fixed(4, 0x00076100)}};
  transmission.replyMinMs = 4;
  transmission.replyMaxMs = 7;
  transmission.discoveryReplyMs = 5;
  transmission.offAtMs = offMs;
  return {engine, transmission};
}

// Awkward cars: the plain engine with one thing wrong.
inline std::vector<EcuModel> slowEcu() {
  EcuModel e = plainEngine();
  e.replyMinMs = 35;  // under the 50 ms timeout, over a 25 ms tick
  e.replyMaxMs = 45;
  return {e};
}
inline std::vector<EcuModel> dropsFlowControl() {
  EcuModel e = plainEngine();
  e.flowControl = false;
  return {e};
}
inline std::vector<EcuModel> onePidOnly() {
  EcuModel e = plainEngine();
  e.maxPids = 1;  // requests for several go unanswered
  return {e};
}
// Answers within 2-4 ms, one PID at a time: only the request cap holds the
// link back.
inline std::vector<EcuModel> quickOnePidOnly() {
  EcuModel e = plainEngine();
  e.maxPids = 1;
  e.replyMinMs = 2;
  e.replyMaxMs = 4;
  return {e};
}
inline std::vector<EcuModel> transmissionFirst() {
  EcuModel engine = plainEngine();
  engine.discoveryReplyMs = 20;
  EcuModel transmission;
  transmission.index = 1;
  transmission.pids = {speed(), {0x01, 4, fixed(4, 0x00076100)}};  // speed too: a polled PID
  transmission.discoveryReplyMs = 2;
  transmission.replyMinMs = 2;
  transmission.replyMaxMs = 4;
  return {engine, transmission};
}
inline std::vector<EcuModel> busyAnswers() {
  EcuModel e = plainEngine();
  e.busyNrc = true;
  return {e};
}

}  // namespace fake
}  // namespace gnimu
