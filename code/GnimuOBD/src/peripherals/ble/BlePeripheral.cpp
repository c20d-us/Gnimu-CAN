// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#if defined(ARDUINO_ARCH_ESP32)

#include "BlePeripheral.h"

#include <Arduino.h>
#include <BLEDevice.h>
#include <BLESecurity.h>
#include <BLEServer.h>
#include <host/ble_hs.h>
#include <host/ble_store.h>

#include <atomic>

#include "../../app/SystemConfig.h"
#include "../../platform/Clock.h"

#if !defined(CONFIG_NIMBLE_ENABLED)
#error "BlePeripheral expects the NimBLE stack, as the ESP32-C6 core builds by default"
#endif

namespace gnimu {

namespace {

constexpr char kDeviceInfoServiceUuid[] = "0000180a-0000-1000-8000-00805f9b34fb";
// The largest ATT MTU we accept. The frame needs the peer to negotiate one
// a few bytes over its length; iOS offers 185.
constexpr uint16_t kLocalMtu = 247;

BLEServer* server = nullptr;
BLECharacteristic* frameChar = nullptr;
BLECharacteristic* consoleChar = nullptr;
BLECharacteristic* controlChar = nullptr;
std::atomic<bool> linkUp{false};
std::atomic<uint16_t> peerMtu{23};  // ATT default until the exchange raises it

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer*) override {
    // Reset the MTU before publishing the link, so send() never pairs a new
    // connection with the previous peer's MTU.
    peerMtu.store(23, std::memory_order_release);
    linkUp.store(true, std::memory_order_release);
  }
  void onDisconnect(BLEServer*) override { linkUp.store(false, std::memory_order_release); }
  void onMtuChanged(BLEServer*, ble_gap_conn_desc*, uint16_t mtu) override {
    peerMtu.store(mtu, std::memory_order_release);
  }
};

// notify() returns nothing; it reports what it did through onStatus(), called
// synchronously from inside notify() on the caller's (loop) task.
using NotifyStatus = BLECharacteristicCallbacks::Status;
NotifyStatus lastNotifyStatus = NotifyStatus::ERROR_NO_CLIENT;

class FrameCallbacks : public BLECharacteristicCallbacks {
  void onStatus(BLECharacteristic*, Status s, uint32_t) override { lastNotifyStatus = s; }
};

// A written Console or Control command, handed from the BLE host's task to
// the loop: the host writes it only while `ready` is clear, and the loop
// clears it once it has copied the command out. A command written before the
// last was taken is dropped.
struct CommandSlot {
  char text[kBleCommandMax + 1] = {};
  bool bonded = false;  // the client that wrote it
  std::atomic<bool> ready{false};
  NotifyStatus lastStatus = NotifyStatus::ERROR_NO_CLIENT;  // of the last reply chunk
};
CommandSlot consoleSlot;
CommandSlot controlSlot;

class CommandCallbacks : public BLECharacteristicCallbacks {
 public:
  explicit CommandCallbacks(CommandSlot& slot) : slot_(slot) {}
  void onWrite(BLECharacteristic* c, ble_gap_conn_desc* desc) override {
    if (slot_.ready.load(std::memory_order_acquire)) return;
    const String v = c->getValue();
    const size_t n = v.length() < kBleCommandMax ? v.length() : kBleCommandMax;
    memcpy(slot_.text, v.c_str(), n);
    slot_.text[n] = '\0';
    slot_.bonded = desc->sec_state.bonded;
    slot_.ready.store(true, std::memory_order_release);
  }
  void onStatus(BLECharacteristic*, Status s, uint32_t) override { slot_.lastStatus = s; }

 private:
  CommandSlot& slot_;
};

bool take(CommandSlot& slot, char (&out)[kBleCommandMax + 1], bool& bonded) {
  if (!slot.ready.load(std::memory_order_acquire)) return false;
  memcpy(out, slot.text, sizeof(out));
  bonded = slot.bonded;
  slot.ready.store(false, std::memory_order_release);
  return true;
}

// The last pairing or re-encryption, for the loop to log, with the stack's
// status when it failed (0x206, say: the HCI "key missing", where one side
// has no key for the other).
enum class Security : uint8_t { None, Bonded, NotBonded, Failed };
std::atomic<Security> security{Security::None};
std::atomic<int> securityStatus{0};

class SecurityCallbacks : public BLESecurityCallbacks {
  void onAuthenticationComplete(ble_gap_conn_desc* desc, int status) override {
    securityStatus.store(status, std::memory_order_relaxed);
    security.store(status != 0              ? Security::Failed
                   : desc->sec_state.bonded ? Security::Bonded
                                            : Security::NotBonded,
                   std::memory_order_release);
  }
};

// Whether a pairing client may bond. Read by the host when it pairs.
void setBonding(bool on) { ble_hs_cfg.sm_bonding = on ? 1 : 0; }

// The most bonds the stack keeps: the ESP32 core is built with 3.
constexpr int kMaxBonds = CONFIG_BT_NIMBLE_MAX_BONDS;

// The phones bonded now, by identity address.
int bondedPeers(ble_addr_t (&out)[kMaxBonds]) {
  int n = 0;
  return ble_store_util_bonded_peers(out, &n, kMaxBonds) == 0 ? n : 0;
}

uint32_t nowMs() { return static_cast<uint32_t>(PlatformClock::nowUs() / 1000); }

// What the stack's bond storage did when it was full, for the loop to log:
// another bond's saved subscriptions cleared, or a write refused (its
// BLE_STORE_OBJ_TYPE_), 0 for neither.
std::atomic<bool> storeCleared{false};
std::atomic<int> storeRefused{0};

// When its bond storage is full, the stack asks what to do. The library's
// default makes room by unpairing the oldest client, without a word. The
// core keeps only 8 subscriptions (CCCDs) across all bonded clients, and each
// client subscribes to the frame, Console and Control (an Apple device to
// Service Changed too), so the third phone to pair cost the first its bond.
// A subscription can't simply be refused either: the client's write to turn
// notifications on then fails. So room is made from the other bonds' saved
// subscriptions, which cost nothing to lose: a client turns its
// notifications on again at every connection. A bond is never removed to
// make room (Gnimu protocol, Bonding); B already refuses at kMaxBonds.
class DeviceCallbacks : public BLEDeviceCallbacks {
  int onStoreStatus(struct ble_store_status_event* event, void*) override {
    if (event->event_code != BLE_STORE_EVENT_OVERFLOW) return 0;  // FULL: go ahead and see
    if (event->overflow.obj_type == BLE_STORE_OBJ_TYPE_CCCD) {
      const ble_addr_t& writer = event->overflow.value->cccd.peer_addr;
      ble_addr_t peers[kMaxBonds];
      const int n = bondedPeers(peers);
      int before = 0;
      ble_store_util_count(BLE_STORE_OBJ_TYPE_CCCD, &before);
      for (int i = 0; i < n; i++) {
        if (ble_addr_cmp(&peers[i], &writer) == 0) continue;
        union ble_store_key key = {};
        key.cccd.peer_addr = peers[i];  // every characteristic of this peer
        ble_store_util_delete_all(BLE_STORE_OBJ_TYPE_CCCD, &key);
        int after = before;
        ble_store_util_count(BLE_STORE_OBJ_TYPE_CCCD, &after);
        if (after < before) {
          storeCleared.store(true, std::memory_order_relaxed);
          return 0;  // the stack writes again
        }
      }
    }
    storeRefused.store(event->overflow.obj_type, std::memory_order_relaxed);
    return BLE_HS_ESTORE_CAP;
  }
};

// A peer address as the event log shows it: its kind, and only its last two
// bytes, which tell addresses apart without putting a phone's identity in a
// log any client can read. A phone's private address is "resolvable"; the
// identity it resolves to is "public" or "static".
void formatAddr(const ble_addr_t& a, char (&out)[40]) {
  const char* kind = "public";
  if (a.type & 1) {
    switch (a.val[5] >> 6) {
      case 3: kind = "static"; break;
      case 1: kind = "resolvable"; break;
      case 0: kind = "non-resolvable"; break;
      default: kind = "random"; break;
    }
  }
  snprintf(out, sizeof(out), "%s ..:%02x:%02x%s", kind, a.val[1], a.val[0], a.type >= 2 ? " (id)" : "");
}

// Whether `addr` is one a bond is kept for.
bool isBonded(const ble_addr_t& addr) {
  ble_addr_t peers[kMaxBonds];
  const int n = bondedPeers(peers);
  for (int i = 0; i < n; i++)
    if (ble_addr_cmp(&peers[i], &addr) == 0) return true;
  return false;
}

// Set once the current connection's addresses are logged.
bool peerLogged = false;

ConsoleSend notifyText(BLECharacteristic* c, CommandSlot& slot, const char* data, size_t len) {
  slot.lastStatus = NotifyStatus::ERROR_NO_CLIENT;
  c->setValue(reinterpret_cast<uint8_t*>(const_cast<char*>(data)), len);
  c->notify();
  switch (slot.lastStatus) {
    case NotifyStatus::SUCCESS_NOTIFY:
      return ConsoleSend::Sent;
    case NotifyStatus::ERROR_NO_SUBSCRIBER:
    case NotifyStatus::ERROR_NO_CLIENT:
      return ConsoleSend::NotListening;
    default:
      return ConsoleSend::Busy;
  }
}

void addReadOnly(BLEService* service, const char* uuid, const char* value) {
  service->createCharacteristic(uuid, BLECharacteristic::PROPERTY_READ)
      ->setValue(reinterpret_cast<uint8_t*>(const_cast<char*>(value)), strlen(value));
}

}  // namespace

bool BlePeripheral::begin(const BleIdentity& id, Console& log) {
  link_.setLog(log);
  log_ = &log;
  if (started_) return true;
  if (!BLEDevice::init(id.name)) {
    log.log("BLE: stack failed to start \xE2\x9D\x8C");
    return false;
  }
  BLEDevice::setMTU(kLocalMtu);
  // Just Works with Secure Connections (the device has no display or
  // buttons), exchanging identity keys so a phone's changing private address
  // is recognised when it comes back. Bonding is on only while the window is
  // open: outside it a client can still pair, but nothing is kept, and
  // Control tells it it isn't bonded.
  ble_hs_cfg.sm_io_cap = BLE_HS_IO_NO_INPUT_OUTPUT;
  ble_hs_cfg.sm_mitm = 0;
  ble_hs_cfg.sm_sc = 1;
  ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
  ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
  BLEDevice::setSecurityCallbacks(new SecurityCallbacks());
  BLEDevice::setDeviceCallbacks(new DeviceCallbacks());

  server = BLEDevice::createServer();
  server->setCallbacks(new ServerCallbacks());

  BLEService* gnimu = server->createService(kGnimuServiceUuid);
  frameChar = gnimu->createCharacteristic(kGnimuFrameV1Uuid,
                                          BLECharacteristic::PROPERTY_NOTIFY | BLECharacteristic::PROPERTY_READ);
  frameChar->setCallbacks(new FrameCallbacks());
  addReadOnly(gnimu, kGnimuSchemaUuid, id.schemaJson);
  addReadOnly(gnimu, kGnimuDeviceInfoUuid, id.deviceInfoJson);
  consoleChar = gnimu->createCharacteristic(kGnimuConsoleUuid, BLECharacteristic::PROPERTY_WRITE |
                                                                   BLECharacteristic::PROPERTY_WRITE_NR |
                                                                   BLECharacteristic::PROPERTY_NOTIFY);
  consoleChar->setCallbacks(new CommandCallbacks(consoleSlot));
  // Writing, and turning on notifications, need an encrypted link: an
  // unpaired client is refused, and its phone offers to pair.
  controlChar = gnimu->createCharacteristic(kGnimuControlUuid,
                                            BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_ENC |
                                                BLECharacteristic::PROPERTY_NOTIFY | BLE_GATT_CHR_F_NOTIFY_INDICATE_ENC);
  controlChar->setCallbacks(new CommandCallbacks(controlSlot));
  gnimu->start();

  BLEService* info = server->createService(kDeviceInfoServiceUuid);
  addReadOnly(info, "00002a29-0000-1000-8000-00805f9b34fb", id.manufacturer);
  addReadOnly(info, "00002a24-0000-1000-8000-00805f9b34fb", id.model);
  addReadOnly(info, "00002a25-0000-1000-8000-00805f9b34fb", id.serial);
  addReadOnly(info, "00002a26-0000-1000-8000-00805f9b34fb", id.firmwareRevision);
  addReadOnly(info, "00002a27-0000-1000-8000-00805f9b34fb", id.hardwareRevision);
  info->start();

  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(kGnimuServiceUuid);
  adv->setScanResponse(true);
  // The library restarts advertising from its own disconnect event, so a
  // connect and disconnect between two update() passes can't strand it.
  server->advertiseOnDisconnect(true);
  started_ = adv->start();
  log.log("BLE: advertising as \"%s\" %s", id.name, started_ ? "\xE2\x9C\x85" : "\xE2\x9D\x8C");
  // The window opens by itself only for the first phone; after that, B
  // opens it (Gnimu protocol, Bonding).
  if (started_) {
    ble_addr_t peers[kMaxBonds];
    const int n = bondedPeers(peers);
    if (n == 0) {
      openBondWindow();
    } else {
      log.log("BLE: %d of %d bonds kept - bonding window closed (B opens it)", n, kMaxBonds);
    }
    for (int i = 0; i < n; i++) {
      char addr[40];
      formatAddr(peers[i], addr);
      log.log("BLE: bond %d: %s", i + 1, addr);
    }
  }
  return started_;
}

void BlePeripheral::update() {
  if (!started_) return;
  const bool up = linkUp.load(std::memory_order_acquire);
  link_.edges(up);
  if (!up) {
    peerLogged = false;
  } else if (!peerLogged) {
    peerLogged = true;
    logPeer();
  }
  switch (security.exchange(Security::None, std::memory_order_acq_rel)) {
    case Security::None:
      break;
    case Security::Bonded: {
      // A new bond, or a bonded phone back: only a new one closes the window.
      ble_addr_t peers[kMaxBonds];
      const int n = bondedPeers(peers);
      if (windowOpen_ && n > bondsAtOpen_) {
        windowOpen_ = false;
        setBonding(false);
        log_->log("BLE: new bond, %d of %d - bonding window closed \xE2\x9C\x85", n, kMaxBonds);
      } else {
        log_->log("BLE: encrypted, client bonded \xE2\x9C\x85");
      }
      break;
    }
    case Security::NotBonded:
      log_->log("BLE: encrypted, but the bonding window is closed - client not bonded");
      break;
    case Security::Failed:
      log_->log("BLE: pairing or encryption failed (status 0x%x) \xE2\x9D\x8C",
                securityStatus.load(std::memory_order_relaxed));
      break;
  }
  if (storeCleared.exchange(false, std::memory_order_relaxed)) {
    log_->log("BLE: subscription storage full - another bond's saved subscriptions cleared");
  }
  if (const int refused = storeRefused.exchange(0, std::memory_order_relaxed)) {
    log_->log("BLE: bond storage full - %s not saved, no bond removed \xE2\x9D\x8C",
              refused == BLE_STORE_OBJ_TYPE_CCCD ? "a subscription" : "a key");
  }
  if (windowOpen_ && static_cast<int32_t>(nowMs() - windowEndsMs_) >= 0) {
    windowOpen_ = false;
    setBonding(false);
    log_->log("BLE: bonding window closed");
  }
}

bool BlePeripheral::openBondWindow() {
  if (!started_) return false;
  ble_addr_t peers[kMaxBonds];
  const int n = bondedPeers(peers);
  if (n >= kMaxBonds) {
    log_->log("BLE: no room for another bond (%d of %d) - U forgets the others \xE2\x9D\x8C", n, kMaxBonds);
    return false;
  }
  windowOpen_ = true;
  windowEndsMs_ = nowMs() + config::kBondWindowMs;
  bondsAtOpen_ = n;
  setBonding(true);
  log_->log("BLE: bonding window open for %lu s", static_cast<unsigned long>(config::kBondWindowMs / 1000));
  return true;
}

BondStatus BlePeripheral::bondStatus(bool forClient) const {
  BondStatus s;
  if (!started_) return s;
  ble_addr_t peers[kMaxBonds];
  s.bonds = bondedPeers(peers);
  s.maxBonds = kMaxBonds;
  // Until update() closes it, a window past its end reads as closed.
  const int32_t leftMs = static_cast<int32_t>(windowEndsMs_ - nowMs());
  if (windowOpen_ && leftMs > 0) s.windowLeftS = (static_cast<uint32_t>(leftMs) + 999) / 1000;
  ble_gap_conn_desc desc = {};
  if (forClient && connected() && ble_gap_conn_find(server->getConnId(), &desc) == 0) {
    s.client = BondStatus::Client::NotBonded;
    for (int i = 0; i < s.bonds; i++)
      if (ble_addr_cmp(&peers[i], &desc.peer_id_addr) == 0) s.client = BondStatus::Client::Bonded;
  }
  return s;
}

void BlePeripheral::forgetBonds(bool keepClient) {
  if (!started_) return;
  // The connected client's identity, to keep.
  ble_gap_conn_desc desc = {};
  const bool keep = keepClient && connected() && ble_gap_conn_find(server->getConnId(), &desc) == 0;
  // The controller won't change its address-resolving list while
  // advertising, and ble_gap_unpair gives up (BLE_HS_EBUSY) before deleting
  // the keys if it can't. So advertising stops for the while; with no client
  // connected (the USB console's U), it is on.
  BLEAdvertising* adv = BLEDevice::getAdvertising();
  const bool wasAdvertising = ble_gap_adv_active();
  if (wasAdvertising) adv->stop();
  ble_addr_t peers[kMaxBonds];
  const int n = bondedPeers(peers);
  int forgotten = 0;
  for (int i = 0; i < n; i++) {
    if (keep && ble_addr_cmp(&peers[i], &desc.peer_id_addr) == 0) continue;
    // Its keys, and its place in the address-resolving list; a connected
    // peer is also disconnected.
    const int rc = ble_gap_unpair(&peers[i]);
    if (rc == 0) {
      forgotten++;
    } else {
      char addr[40];
      formatAddr(peers[i], addr);
      log_->log("BLE: couldn't forget bond %s (rc %d) \xE2\x9D\x8C", addr, rc);
    }
  }
  // A client unpaired just now is still leaving: the library advertises again
  // when it has gone.
  if (wasAdvertising && !connected() && !ble_gap_adv_active()) adv->start();
  log_->log("BLE: %d bond%s forgotten%s, %d of %d kept", forgotten, forgotten == 1 ? "" : "s",
            keep ? " (this client's kept)" : "", bondedPeers(peers), kMaxBonds);
}

// The connected client's address as it came over the air, the identity the
// stack resolved it to, and whether a bond is kept for that identity. After
// a phone changes its private address (every 15 minutes or so), a bonded
// phone should still show "bond kept"; "no bond" for it says the stack
// couldn't tie the new address to the phone's bond.
void BlePeripheral::logPeer() {
  ble_gap_conn_desc desc = {};
  if (server == nullptr || ble_gap_conn_find(server->getConnId(), &desc) != 0) return;
  char ota[40], id[40];
  formatAddr(desc.peer_ota_addr, ota);
  formatAddr(desc.peer_id_addr, id);
  // A new client has no bond either: "no bond" means a bonded one's address
  // wasn't tied back to it only when it was bonded before.
  log_->log("BLE: client %s, identity %s - %s", ota, id, isBonded(desc.peer_id_addr) ? "bond kept" : "no bond");
}

bool BlePeripheral::connected() const { return started_ && linkUp.load(std::memory_order_acquire); }

bool BlePeripheral::send(const uint8_t* data, size_t len) {
  if (!connected()) return false;
  // A notification carries MTU - 3 bytes; the stack would cut anything longer
  // short, so it's refused here instead.
  if (!link_.admit(len, peerMtu.load(std::memory_order_acquire))) return false;
  const uint64_t start = PlatformClock::nowUs();
  lastNotifyStatus = NotifyStatus::ERROR_NO_CLIENT;
  frameChar->setValue(const_cast<uint8_t*>(data), len);
  frameChar->notify();
  // Connected but not (yet) subscribed, like a scanner app before notify is
  // switched on: nothing to send to, and not a failure.
  if (lastNotifyStatus == NotifyStatus::ERROR_NO_SUBSCRIBER) return false;
  return link_.sent(lastNotifyStatus == NotifyStatus::SUCCESS_NOTIFY, start);
}

bool BlePeripheral::takeCommand(char (&out)[kBleCommandMax + 1]) {
  bool bonded = false;
  return take(consoleSlot, out, bonded);
}

bool BlePeripheral::takeControl(char (&out)[kBleCommandMax + 1], bool& bonded) {
  return take(controlSlot, out, bonded);
}

ConsoleSend BlePeripheral::sendConsole(const char* data, size_t len) {
  if (!connected() || consoleChar == nullptr) return ConsoleSend::NotListening;
  return notifyText(consoleChar, consoleSlot, data, len);
}

ConsoleSend BlePeripheral::sendControl(const char* data, size_t len) {
  if (!connected() || controlChar == nullptr) return ConsoleSend::NotListening;
  return notifyText(controlChar, controlSlot, data, len);
}

uint16_t BlePeripheral::mtu() const { return connected() ? peerMtu.load(std::memory_order_acquire) : 23; }

BleStats BlePeripheral::stats() const {
  BleStats s = link_.stats();
  s.mtu = connected() ? peerMtu.load(std::memory_order_acquire) : 0;
  return s;
}

}  // namespace gnimu

#endif  // ARDUINO_ARCH_ESP32
