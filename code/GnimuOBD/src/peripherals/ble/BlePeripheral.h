// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "../../app/Console.h"
#include "../../app/SystemConfig.h"
#include "../../core/BleStats.h"
#include "../../core/BondStatus.h"
#include "../../core/BondWindow.h"
#include "BleLink.h"

namespace gnimu {

// The longest Console or Control command a client may write.
constexpr size_t kBleCommandMax = 32;

// How a Console or Control notification went.
enum class ConsoleSend : uint8_t {
  Sent,
  Busy,          // the stack had no room: try again shortly
  NotListening,  // no client, or it hasn't turned notifications on
};

// What the peripheral shows a client: its name, the Device Information
// Service strings, and the two JSON documents. The stack copies every value,
// so none needs to outlive begin().
struct BleIdentity {
  const char* name;  // advertised
  const char* model;
  const char* manufacturer;
  const char* serial;
  const char* firmwareRevision;
  const char* hardwareRevision;
  const char* schemaJson;
  const char* deviceInfoJson;
};

// The Gnimu service on the C6's NimBLE stack: the frame (notify, read), the
// schema and Device info (read), the Console (write, notify), Control
// (write, notify; encrypted only), and the Device Information Service. One
// client at a time: advertising stops while one is connected and resumes
// when it leaves. Pairing is Just Works; a client bonds only while the
// bonding window is open, and the bonds are kept in flash. Stack callbacks
// run on the BLE host's task, so they only update atomics or hand a written
// command over; everything else, including logging, happens on the loop.
class BlePeripheral {
 public:
  // Builds the GATT table and starts advertising, opening the bonding window
  // unless every bond slot is taken. True once advertising.
  bool begin(const BleIdentity& id, Console& log);
  // Loop housekeeping: logs connection and security edges, and closes the
  // bonding window when it runs out.
  void update();
  bool connected() const;
  // Notifies one frame. False (not sent) when there's no connection, the
  // peer's MTU can't carry the whole frame, or the stack didn't take it
  // (notifications not enabled, for one).
  bool send(const uint8_t* data, size_t len);
  BleStats stats() const;
  // Console C: every send counter in stats() starts again from zero.
  void clearStats() { link_.clear(); }

  // A Console command a client has written, if one is waiting: copied into
  // `out` (NUL-terminated). Loop only.
  bool takeCommand(char (&out)[kBleCommandMax + 1]);
  // The same for Control; `bonded`: the client that wrote it is bonded.
  bool takeControl(char (&out)[kBleCommandMax + 1], bool& bonded);
  // Notifies one chunk of a Console or Control reply.
  ConsoleSend sendConsole(const char* data, size_t len);
  ConsoleSend sendControl(const char* data, size_t len);

  // Opens the bonding window for kBondWindowMs, until a new bond is made
  // (Gnimu protocol, Bonding). False, logged, when every bond slot is taken.
  bool openBondWindow();
  // Forgets every bond; `keepClient`: except the connected client's.
  void forgetBonds(bool keepClient);
  // The S command's facts. `forClient`: also whether the connected client is
  // one a bond is kept for, by the identity address its private address
  // resolved to; no encryption needed (Gnimu protocol, Console).
  BondStatus bondStatus(bool forClient) const;
  // The connected peer's ATT MTU; 23 until it negotiates more.
  uint16_t mtu() const;

 private:
  // Logs the connected client's addresses, and whether it is bonded.
  void logPeer();

  BleLink link_;  // MTU refusal, send counters, connection-edge logging
  Console* log_ = nullptr;
  bool started_ = false;
  BondWindow window_{config::kBondWindowMs, config::kBleMaxBonds};
  int bondsAtOpen_ = 0;  // a bond count above it is a new bond
};

}  // namespace gnimu
