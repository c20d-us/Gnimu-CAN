// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

// ============================================================================
// TOOL: UDS probe
//
// Finds out how a car answers manufacturer identifiers (UDS 0x22
// ReadDataByIdentifier), before the firmware has a profile for it. A complete
// Gnimu-CAN unit plugged into the OBD-II port, with a laptop on its USB-C: no
// BLE, no beat, no discovery. Each command makes its requests one after
// another and prints what came back.
//
// What it answers, for the M2's DME (BMW N55, address 0x12):
//   - Does the DME answer 0x22 on 0x6F1 -> 0x612 with BMW extended addressing
//     (first data byte = the target's address), in the default session?
//   - Which of the candidate identifiers (the table below) does it support,
//     how many bytes does each return, and does the page's scaling give
//     believable values (SCAN)?
//   - Does it take several identifiers in one request, and how many (MULTI)?
//   - How long does a reply take, single and multi (RATE)?
//   - Does 0x2C DynamicallyDefineDataIdentifier work, and is reading the
//     defined identifier faster (DDID)?
//   - How does all that compare with Mode 0x01 on the same car (REPORT ends
//     with it)?
//   - Can Mode 0x01 and 0x22 be used in turn (MIX)? The RaceCapture BMW
//     script says the gateway (ZGM) won't handle both at once. That was the
//     device's own OBD-II polling running alongside the script's 0x22, so
//     possibly requests overlapping. MIX never overlaps them: one request,
//     its reply, then the next.
//   - Does the ECU care about padding (PADS)? The page's sample frames are
//     padded with 0xCC; the RaceCapture script sends 5-byte frames, unpadded.
//
// Framing, from https://thesecretingredient.neocities.org/bmw/ and the
// RaceCapture script (github.com/jcevanco/rcp_bmw_service_0x22, tested on a
// G29, DME only): request 0x6F1 with the ECU's address first (0x12, the DME),
// reply 0x600 + the ECU's address (0x612) with 0xF1 first, big-endian values,
// raw x mul / div + add. Single-frame replies took 14-17 ms there,
// multi-frame 20-23 ms.
//
// On the M2 (2026-12-03), 0x6F1 got no reply through the OBD port. The DME
// answers 0x22 on the OBD functional address instead: type OBD first. Results
// in docs/uds-probe-test.md.
//
// Only reads, and settings the ECU forgets by itself. The services it sends
// are 0x01 and 0x09 (OBD-II), 0x22 (read), 0x3E (tester present), 0x10 with
// sub-function 01 or 03 (default or extended session, which drops back to
// default a few seconds after the last tester present), and 0x2C (a dynamic
// identifier in the ECU's RAM, which DDID clears again when it's done). RAW
// refuses anything else.
//
// Candidate identifiers: from https://thesecretingredient.neocities.org/bmw/dme/n55/
// (unattributed, unverified). Width from the page's type: char 1 byte,
// integer 2, long 4. Value = raw x factor + offset, big-endian. All of that is
// what SCAN is for.
//
// Console commands (end with Enter; hex numbers without 0x):
//   REPORT              the whole car check: S, PADS, SCAN, MULTI, RATE,
//                       DDID, Mode 0x01 for comparison, and MIX. Copy the
//                       output.
//   SCAN                read each candidate identifier on its own
//   R dddd [dddd ...]   read one or more identifiers in a single request
//   MULTI               2, 3, ... supported identifiers per request, until
//                       the ECU refuses
//   RATE n xx xx ...    send the request bytes xx n times back to back:
//                       reply times and requests per second
//   DDID [dddd ...]     define F300 from these identifiers (default: up to 8
//                       supported ones), read it, time it, clear it
//   MIX rounds [block]  alternate block x 01 0C (0x7DF) and block x 22 4807
//                       (the current ECU), for this many rounds (block 1 by
//                       default): which fail, and whether it's the first
//                       after a switch
//   PADS                read RPM with 0xCC, 0x55 and no padding
//   SNIFF [ms]          print every frame on the bus, any ID (default 1 s)
//   WATCH xx xx ...     send one single-frame request, then print every
//                       frame, any ID, for 1 s: for replies that don't come
//                       where expected
//   RAW xx xx ...       send one request (allowed services only), print reply
//   SESSION 01|03       default or extended diagnostic session
//   TP                  one tester present (3E 00)
//   KEEP ON|OFF         tester present (3E 80) every 2 s, for SESSION 03
//   ECU xx              BMW extended addressing to ECU xx: 0x6F1 -> 0x600+xx
//                       (default ECU 12, the DME)
//   OBD                 OBD-II functional addressing: 0x7DF -> 0x7E8
//   ID ttt rrr          normal addressing, request ID ttt, reply ID rrr
//   TIMEOUT ms          reply wait (default 250; 0x78 "pending" extends it)
//   PAD xx|NONE         padding for unused frame bytes (CC for an ECU, 55 for
//                       OBD and ID), or none: frames only as long as needed
//   TRACE ON|OFF        print every frame sent and received, with times
//   LISTEN              count bus traffic for half a second
//   TX ON|OFF           allow or stop transmitting
//   S                   status
//
// Transmitting: at boot it listens for half a second, silent. If it hears
// traffic and no bus errors at 500 kbit/s, it arms: the controller goes to
// normal mode and the transceiver on, so it acknowledges frames like any
// node, but it starts a frame only for a command (or KEEP ON's keep-alive).
// Otherwise it stays listen-only until TX ON. TX OFF, or a bus-off, puts it
// back to listen-only and silent.
//
// On the M2 nothing else on the OBD segment acknowledges frames, so while
// the probe listens silently the gateway resends one unacknowledged frame
// back to back (the boot check hears about 2,300 frames from 1 ID). Once the
// probe arms and acknowledges, that should stop.
//
// Target: Seeed XIAO ESP32C6 on the Gnimu-CAN carrier (D9 TX, D10 RX, D8 to
// the CAN Pal's S), serial console at 115200. The CAN Pal's termination switch
// must be OFF in a car.
// Build and flash: scripts/tool.sh uds_probe --flash --monitor
// ============================================================================

#include <Arduino.h>
#include <driver/twai.h>
#include <string.h>

#if !defined(CONFIG_IDF_TARGET_ESP32C6)
#error "uds_probe supports the ESP32-C6 only"
#endif

namespace {

constexpr gpio_num_t kTxPin = GPIO_NUM_20;  // D9
constexpr gpio_num_t kRxPin = GPIO_NUM_18;  // D10
constexpr uint8_t kSilentPin = 19;          // D8: CAN Pal S; high (pull-up) = listen-only
constexpr uint8_t kLedPin = LED_BUILTIN;    // GPIO15, active low
constexpr uint32_t kBitrate = 500000;

constexpr size_t kMaxMsg = 512;             // longest reply kept
constexpr uint32_t kPendingWaitMs = 5000;   // after 0x78 "response pending"
constexpr uint32_t kFlowControlWaitMs = 1000;
constexpr uint32_t kKeepAliveMs = 2000;
constexpr uint16_t kDynamicDid = 0xF300;
constexpr uint8_t kMaxMulti = 16;
constexpr uint8_t kMaxDdidSources = 8;
constexpr uint32_t kReportRateCount = 200;

// ---------------------------------------------------------------------------
// Candidate identifiers, fast channels first (MULTI and DDID take them in
// this order).

struct Did {
  uint16_t id;
  const char* name;
  uint8_t width;  // bytes, from the page's type
  bool isSigned;
  float factor;
  float offset;
  const char* unit;
};

const Did kDids[] = {
    {0x4807, "Engine speed", 2, false, 0.25f, 0, "rpm"},
    {0x480B, "Accelerator pedal", 2, false, 100.0f / 65535.0f, 0, "%"},
    {0x4600, "Throttle angle", 2, true, 0.0244140625f, 0, "%"},
    {0x4205, "Boost pressure (actual)", 2, false, 0.078125f, 0, "hPa"},
    {0x4AB1, "Vehicle speed", 2, false, 0.0078125f, 0, "km/h"},
    {0x580B, "Manifold abs. pressure", 2, false, 0.0390625f, 0, "hPa"},
    {0x5881, "Actual gear", 1, false, 1, 0, ""},
    {0x4AB0, "Boost pressure setpoint", 2, false, 0.0390625f, 0, "hPa"},
    {0x4201, "Ambient pressure", 2, false, 0.0390625f, 0, "hPa"},
    {0x580F, "Intake air temp", 1, false, 0.75f, -48, "C"},
    {0x4300, "Coolant temp", 1, false, 0.75f, -48, "C"},
    {0x4402, "Oil temp after filter", 2, false, 0.75f, -48, "C"},
    {0x4408, "Oil temp unfiltered", 2, true, 0.1f, 0, "C"},
    {0x586F, "Oil pressure", 2, true, 1, 0, "hPa"},
    {0x5889, "Lambda actual", 2, false, 0.000244140625f, 0, ""},
    {0x59FA, "Ignition angle", 1, true, 0.75f, 0, "deg"},
    {0x58EF, "Rail pressure (filtered)", 2, false, 0.0005f, 0, "MPa"},
    {0x586A, "Battery voltage", 2, false, 0.00025f, 6, "V"},
    {0x58B7, "Brake pressure", 1, false, 1, 0, "hPa"},
    {0x4650, "Transmission temp", 1, false, 0.75f, -48, "C"},
    {0x592A, "Engine speed hi-res", 2, true, 0.5f, 0, "rpm"},
};
constexpr size_t kDidCount = sizeof(kDids) / sizeof(kDids[0]);

enum class Support : uint8_t { Unknown, Yes, No };
Support support[kDidCount] = {};
uint8_t seenLen[kDidCount] = {};  // data bytes SCAN got, 0 if none
bool scanned = false;

int didIndex(uint16_t id) {
  for (size_t i = 0; i < kDidCount; i++) {
    if (kDids[i].id == id) return static_cast<int>(i);
  }
  return -1;
}

// ---------------------------------------------------------------------------
// Settings

struct Addressing {
  uint32_t txId;
  uint32_t rxId;
  bool ext;        // BMW extended addressing: first data byte is an address
  uint8_t target;  // ext: the ECU's address, first byte of what we send
  uint8_t source;  // ext: ours, first byte of what the ECU sends
  int16_t pad;     // fills frames to 8 bytes; -1: no padding, DLC = bytes used
};

// BMW: the 0xCC padding of the page's sample frames. OBD-II: 0x55, ISO
// 15765-4's recommendation, as the firmware sends.
Addressing addr = {0x6F1, 0x612, true, 0x12, 0xF1, 0xCC};
const Addressing kObd = {0x7DF, 0x7E8, false, 0, 0, 0x55};
uint32_t timeoutMs = 250;
bool trace = false;
bool keepAlive = false;
uint32_t lastKeepAliveMs = 0;

bool canRunning = false;
bool listenOnly = true;
String line;

// ---------------------------------------------------------------------------
// CAN

bool startCan(bool listen) {
  if (canRunning) {
    twai_stop();
    twai_driver_uninstall();
    canRunning = false;
  }
  pinMode(kSilentPin, INPUT);  // silent until the driver is up
  const twai_timing_config_t timing = TWAI_TIMING_CONFIG_500KBITS();
  twai_general_config_t general =
      TWAI_GENERAL_CONFIG_DEFAULT(kTxPin, kRxPin, listen ? TWAI_MODE_LISTEN_ONLY : TWAI_MODE_NORMAL);
  general.rx_queue_len = 128;
  general.tx_queue_len = 4;
  const twai_filter_config_t filter = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&general, &timing, &filter) != ESP_OK) return false;
  if (twai_start() != ESP_OK) {
    twai_driver_uninstall();
    return false;
  }
  // Armed, the transceiver is on: the controller acknowledges frames like any
  // node. It can't be armed but silent: a normal-mode controller behind a
  // silent transceiver sees its own acknowledgements missing and counts a bit
  // error on every frame, and on the M2's OBD segment nothing else
  // acknowledges (2026-12-03: thousands of errors a second, REC 129).
  if (!listen) {
    pinMode(kSilentPin, OUTPUT);
    digitalWrite(kSilentPin, LOW);
  }
  canRunning = true;
  listenOnly = listen;
  return true;
}

// Waits up to 5 ms for the controller to finish sending what it has, then
// drops anything still queued, so a frame nothing acknowledged doesn't keep
// retrying after its request has ended.
void finishSending() {
  const uint32_t start = micros();
  twai_status_info_t s = {};
  while (micros() - start < 5000 && twai_get_status_info(&s) == ESP_OK && s.msgs_to_tx > 0) {
  }
  twai_clear_transmit_queue();
}

twai_status_info_t canStatus() {
  twai_status_info_t s = {};
  if (canRunning) twai_get_status_info(&s);
  return s;
}

// Half a second of listening: frames heard, distinct IDs, new bus errors.
void listen(uint32_t& frames, uint32_t& ids, uint32_t& errors) {
  static uint32_t seen[64];
  frames = ids = 0;
  const uint32_t errorsBefore = canStatus().bus_error_count;
  const uint32_t start = millis();
  twai_message_t m;
  while (millis() - start < 500) {
    if (twai_receive(&m, pdMS_TO_TICKS(5)) != ESP_OK) continue;
    frames++;
    bool known = false;
    for (uint32_t i = 0; i < ids; i++) known = known || seen[i] == m.identifier;
    if (!known && ids < 64) seen[ids++] = m.identifier;
  }
  errors = canStatus().bus_error_count - errorsBefore;
}

// Listens, and turns transmitting on if the bus sounds right.
void checkBusAndArm() {
  if (!startCan(true)) {
    Serial.println("CAN: FAILED to start");
    return;
  }
  uint32_t frames, ids, errors;
  listen(frames, ids, errors);
  Serial.printf("CAN: listening at %lu kbit/s: %lu frames, %lu IDs, %lu bus errors in 500 ms\n",
                static_cast<unsigned long>(kBitrate / 1000), static_cast<unsigned long>(frames),
                static_cast<unsigned long>(ids), static_cast<unsigned long>(errors));
  if (frames > 0 && errors == 0) {
    Serial.printf("CAN: %s\n", startCan(false) ? "armed: transceiver on, acknowledging frames; sends only for commands"
                                               : "FAILED to start in normal mode");
  } else {
    Serial.println("CAN: staying listen-only (no traffic, or bus errors). TX ON to transmit anyway.");
  }
}

void printFrame(const char* dir, uint32_t id, const uint8_t* d, uint8_t n) {
  static uint32_t t0 = 0;
  const uint32_t now = micros();
  if (t0 == 0) t0 = now;
  Serial.printf("  %10.3f ms %s %03lX:", (now - t0) / 1000.0, dir, static_cast<unsigned long>(id));
  for (uint8_t i = 0; i < n; i++) Serial.printf(" %02X", d[i]);
  Serial.println();
}

bool sendFrameTo(uint32_t id, const uint8_t* d, uint8_t n) {
  if (!canRunning || listenOnly) return false;
  twai_message_t m = {};
  m.identifier = id;
  m.data_length_code = addr.pad < 0 ? n : 8;
  for (uint8_t i = 0; i < 8; i++) m.data[i] = i < n ? d[i] : static_cast<uint8_t>(addr.pad);
  if (trace) printFrame("TX", m.identifier, m.data, m.data_length_code);
  return twai_transmit(&m, pdMS_TO_TICKS(20)) == ESP_OK;
}

bool sendFrame(const uint8_t* d, uint8_t n) { return sendFrameTo(addr.txId, d, n); }

// Where our flow control goes: the request ID, except after a functional
// request (0x7DF), when ISO 15765-4 sends it to the replying ECU's physical
// ID (its reply ID minus 8). The firmware does the same, and the M2 answers
// multi-frame Mode 0x01 replies that way.
uint32_t flowControlId() {
  return !addr.ext && addr.txId == 0x7DF ? addr.rxId - 8 : addr.txId;
}

bool before(uint32_t deadlineUs) { return static_cast<int32_t>(deadlineUs - micros()) > 0; }

// The next frame from the ECU before the deadline: its ISO-TP bytes (after
// the address byte, with extended addressing) in d, n of them.
bool nextEcuFrame(uint8_t* d, uint8_t& n, uint32_t deadlineUs) {
  const uint8_t o = addr.ext ? 1 : 0;
  twai_message_t m;
  while (before(deadlineUs)) {
    if (twai_receive(&m, pdMS_TO_TICKS(1)) != ESP_OK) continue;
    if (m.extd || m.identifier != addr.rxId || m.data_length_code <= o) continue;
    if (addr.ext && m.data[0] != addr.source) continue;
    if (trace) printFrame("RX", m.identifier, m.data, m.data_length_code);
    n = static_cast<uint8_t>(m.data_length_code - o);
    memcpy(d, m.data + o, n);
    return true;
  }
  return false;
}

// ---------------------------------------------------------------------------
// ISO-TP (ISO 15765-2), normal or extended addressing

enum class Result : uint8_t { Ok, Negative, Timeout, TxBlocked, Malformed, Overflow, Refused };

const char* resultName(Result r) {
  switch (r) {
    case Result::Ok: return "OK";
    case Result::Negative: return "NRC";
    case Result::Timeout: return "no reply";
    case Result::TxBlocked: return "can't transmit";
    case Result::Malformed: return "malformed reply";
    case Result::Overflow: return "too long";
    case Result::Refused: return "not an allowed request";
  }
  return "?";
}

const char* nrcName(uint8_t nrc) {
  switch (nrc) {
    case 0x10: return "generalReject";
    case 0x11: return "serviceNotSupported";
    case 0x12: return "subFunctionNotSupported";
    case 0x13: return "incorrectMessageLength";
    case 0x14: return "responseTooLong";
    case 0x22: return "conditionsNotCorrect";
    case 0x24: return "requestSequenceError";
    case 0x31: return "requestOutOfRange";
    case 0x33: return "securityAccessDenied";
    case 0x7E: return "subFunctionNotSupportedInActiveSession";
    case 0x7F: return "serviceNotSupportedInActiveSession";
  }
  return "";
}

void minSeparation(uint8_t stmin) {
  if (stmin <= 0x7F) {
    delay(stmin);
  } else if (stmin >= 0xF1 && stmin <= 0xF9) {
    delayMicroseconds((stmin - 0xF0) * 100u);
  } else {
    delay(0x7F);  // reserved values: the longest
  }
}

// A refusal the ECU sent instead of flow control (some refuse a request
// that's too long as soon as its first frame arrives): the reason, for
// transact(). 0 if none.
uint8_t earlyNrc = 0;

Result waitFlowControl(uint8_t& bs, uint8_t& stmin) {
  uint8_t d[8];
  uint8_t n;
  uint32_t deadline = micros() + kFlowControlWaitMs * 1000;
  while (nextEcuFrame(d, n, deadline)) {
    if ((d[0] >> 4) == 0 && (d[0] & 0x0F) >= 3 && n >= 4 && d[1] == 0x7F && d[3] != 0x78) {
      earlyNrc = d[3];
      return Result::Negative;
    }
    if ((d[0] >> 4) != 3 || n < 3) continue;
    const uint8_t fs = d[0] & 0x0F;
    if (fs == 0) {
      bs = d[1];
      stmin = d[2];
      return Result::Ok;
    }
    if (fs == 1) {
      deadline = micros() + kFlowControlWaitMs * 1000;  // wait: keep waiting
      continue;
    }
    return Result::Overflow;
  }
  return Result::Timeout;
}

uint32_t framesSent = 0;

Result isoSend(const uint8_t* p, size_t n) {
  const uint8_t o = addr.ext ? 1 : 0;
  uint8_t f[8];
  if (o) f[0] = addr.target;
  framesSent = 0;
  if (n <= 7u - o) {
    f[o] = static_cast<uint8_t>(n);
    memcpy(f + o + 1, p, n);
    framesSent = 1;
    return sendFrame(f, static_cast<uint8_t>(o + 1 + n)) ? Result::Ok : Result::TxBlocked;
  }
  if (n > 4095) return Result::Overflow;
  f[o] = static_cast<uint8_t>(0x10 | (n >> 8));
  f[o + 1] = static_cast<uint8_t>(n & 0xFF);
  size_t sent = 6u - o;
  memcpy(f + o + 2, p, sent);
  if (!sendFrame(f, 8)) return Result::TxBlocked;
  framesSent = 1;
  uint8_t seq = 1;
  while (sent < n) {
    uint8_t bs = 0, stmin = 0;
    const Result r = waitFlowControl(bs, stmin);
    if (r != Result::Ok) return r;
    uint8_t inBlock = 0;
    while (sent < n && (bs == 0 || inBlock < bs)) {
      if (inBlock > 0) minSeparation(stmin);
      size_t take = 7u - o;
      if (take > n - sent) take = n - sent;
      f[o] = static_cast<uint8_t>(0x20 | seq);
      memcpy(f + o + 1, p + sent, take);
      if (!sendFrame(f, static_cast<uint8_t>(o + 1 + take))) return Result::TxBlocked;
      sent += take;
      seq = static_cast<uint8_t>((seq + 1) & 0x0F);
      inBlock++;
      framesSent++;
    }
  }
  return Result::Ok;
}

Result isoReceive(uint8_t* buf, size_t& len, uint8_t& frames, uint32_t deadlineUs) {
  const uint8_t o = addr.ext ? 1 : 0;
  uint8_t d[8];
  uint8_t n;
  size_t total = 0, got = 0;
  uint8_t next = 1;
  bool collecting = false;
  frames = 0;
  while (nextEcuFrame(d, n, deadlineUs)) {
    const uint8_t type = d[0] >> 4;
    if (!collecting && type == 0) {
      const size_t l = d[0] & 0x0F;
      if (l < 1 || l + 1 > n) return Result::Malformed;
      memcpy(buf, d + 1, l);
      len = l;
      frames = 1;
      return Result::Ok;
    }
    if (!collecting && type == 1) {
      if (n < 3) return Result::Malformed;
      total = (static_cast<size_t>(d[0] & 0x0F) << 8) | d[1];
      if (total > kMaxMsg) return Result::Overflow;
      got = n - 2u;
      if (got > total) got = total;
      memcpy(buf, d + 2, got);
      collecting = true;
      frames = 1;
      uint8_t fc[4];
      if (o) fc[0] = addr.target;
      fc[o] = 0x30;      // clear to send
      fc[o + 1] = 0x00;  // block size 0: everything, no more flow control
      fc[o + 2] = 0x00;  // no minimum separation
      if (!sendFrameTo(flowControlId(), fc, static_cast<uint8_t>(o + 3))) return Result::TxBlocked;
      deadlineUs = micros() + timeoutMs * 1000;
      continue;
    }
    if (collecting && type == 2) {
      if ((d[0] & 0x0F) != next) return Result::Malformed;
      size_t take = n - 1u;
      if (take > total - got) take = total - got;
      memcpy(buf + got, d + 1, take);
      got += take;
      next = static_cast<uint8_t>((next + 1) & 0x0F);
      frames++;
      if (got >= total) {
        len = total;
        return Result::Ok;
      }
      deadlineUs = micros() + timeoutMs * 1000;
    }
  }
  return Result::Timeout;
}

// ---------------------------------------------------------------------------
// Requests

struct Reply {
  Result result;
  uint8_t nrc;
  size_t len;
  uint8_t framesIn;
  uint8_t framesOut;
  uint32_t us;  // request start to reply complete
  bool pending; // the ECU said 0x78 at least once
  uint8_t data[kMaxMsg];
};
Reply reply;

bool allowed(const uint8_t* req, size_t n) {
  if (n < 1) return false;
  switch (req[0]) {
    case 0x01:
    case 0x09:
    case 0x22:
    case 0x3E:
      return true;
    case 0x10:
      return n == 2 && ((req[1] & 0x7F) == 0x01 || (req[1] & 0x7F) == 0x03);
    case 0x2C:
      return n >= 2 && (req[1] & 0x7F) >= 0x01 && (req[1] & 0x7F) <= 0x03;
    default:
      return false;
  }
}

// Whether the positive reply in `reply` answers this request: the service,
// and the identifier, PID or sub-function it echoes. A late reply to an
// earlier request (one that timed out) mustn't count for this one.
bool answers(const uint8_t* req, size_t n) {
  if (reply.len < 1 || reply.data[0] != static_cast<uint8_t>(req[0] + 0x40)) return false;
  switch (req[0]) {
    case 0x22:
      return n >= 3 && reply.len >= 3 && reply.data[1] == req[1] && reply.data[2] == req[2];
    case 0x01:
    case 0x09:
      return n < 2 || (reply.len >= 2 && reply.data[1] == req[1]);
    case 0x10:
    case 0x2C:
    case 0x3E:
      return n < 2 || (reply.len >= 2 && reply.data[1] == (req[1] & 0x7F));
    default:
      return true;
  }
}

Result transact(const uint8_t* req, size_t n) {
  reply = Reply{};
  earlyNrc = 0;
  if (!allowed(req, n)) return reply.result = Result::Refused;
  twai_message_t stale;
  while (twai_receive(&stale, 0) == ESP_OK) {
  }
  digitalWrite(kLedPin, LOW);
  const uint32_t t0 = micros();
  Result r = isoSend(req, n);
  reply.framesOut = static_cast<uint8_t>(framesSent);
  if (r == Result::Negative) reply.nrc = earlyNrc;
  uint32_t deadline = micros() + timeoutMs * 1000;
  while (r == Result::Ok) {
    r = isoReceive(reply.data, reply.len, reply.framesIn, deadline);
    if (r != Result::Ok) break;
    if (reply.len >= 3 && reply.data[0] == 0x7F && reply.data[1] == req[0]) {
      if (reply.data[2] == 0x78) {
        reply.pending = true;
        deadline = micros() + kPendingWaitMs * 1000;
        r = Result::Ok;
        continue;
      }
      reply.nrc = reply.data[2];
      r = Result::Negative;
      break;
    }
    if (answers(req, n)) break;
    // Something else from the ECU (a late reply to an earlier request): wait on.
  }
  reply.us = micros() - t0;
  reply.result = r;
  if (!listenOnly) finishSending();
  digitalWrite(kLedPin, HIGH);
  lastKeepAliveMs = millis();
  return r;
}

void printHex(const uint8_t* d, size_t n) {
  for (size_t i = 0; i < n; i++) Serial.printf(" %02X", d[i]);
}

void printOutcome() {
  Serial.printf("%s", resultName(reply.result));
  if (reply.result == Result::Negative) Serial.printf(" %02X %s", reply.nrc, nrcName(reply.nrc));
}

uint32_t rawValue(const uint8_t* d, uint8_t n) {
  uint32_t v = 0;
  for (uint8_t i = 0; i < n && i < 4; i++) v = (v << 8) | d[i];
  return v;
}

float decode(const Did& did, const uint8_t* d, uint8_t n) {
  const uint32_t raw = rawValue(d, n);
  float v;
  if (did.isSigned && n >= 1 && n <= 4) {
    const uint8_t shift = static_cast<uint8_t>(32 - 8 * n);
    v = static_cast<float>(static_cast<int32_t>(raw << shift) >> shift);
  } else {
    v = static_cast<float>(raw);
  }
  return v * did.factor + did.offset;
}

void printValue(const Did& did, const uint8_t* d, uint8_t n) {
  Serial.printf(" -> %.3f %s", decode(did, d, n), did.unit);
  if (n != did.width) Serial.printf(" (page says %u bytes)", did.width);
}

// The data bytes of each identifier in a 62 reply to a request for `ids`.
// Widths: what SCAN saw, else the page's; the last takes what's left. False
// if the reply doesn't line up with the request.
bool splitReply(const uint16_t* ids, uint8_t count, uint8_t* starts, uint8_t* lens) {
  size_t at = 1;
  for (uint8_t k = 0; k < count; k++) {
    if (at + 2 > reply.len) return false;
    const uint16_t id = static_cast<uint16_t>((reply.data[at] << 8) | reply.data[at + 1]);
    if (id != ids[k]) return false;
    at += 2;
    size_t w;
    const int i = didIndex(id);
    if (k + 1 == count) {
      w = reply.len - at;
    } else if (i >= 0) {
      w = seenLen[i] ? seenLen[i] : kDids[i].width;
    } else {
      return false;
    }
    if (at + w > reply.len || w > 255) return false;
    starts[k] = static_cast<uint8_t>(at);
    lens[k] = static_cast<uint8_t>(w);
    at += w;
  }
  return at == reply.len;
}

Result readDids(const uint16_t* ids, uint8_t count) {
  uint8_t req[1 + 2 * kMaxMulti];
  req[0] = 0x22;
  for (uint8_t k = 0; k < count; k++) {
    req[1 + 2 * k] = static_cast<uint8_t>(ids[k] >> 8);
    req[2 + 2 * k] = static_cast<uint8_t>(ids[k] & 0xFF);
  }
  return transact(req, 1u + 2u * count);
}

void printTiming() {
  Serial.printf(" (%.1f ms, %u out / %u in frames%s)", reply.us / 1000.0, reply.framesOut, reply.framesIn,
                reply.pending ? ", after 0x78 pending" : "");
}

// ---------------------------------------------------------------------------
// Commands

void cmdScan() {
  Serial.printf("SCAN: %u identifiers, one per request, ECU %02X\n", static_cast<unsigned>(kDidCount), addr.target);
  uint32_t ok = 0, sumUs = 0;
  for (size_t i = 0; i < kDidCount; i++) {
    const Did& did = kDids[i];
    readDids(&did.id, 1);
    Serial.printf("  %04X %-26s ", did.id, did.name);
    if (reply.result == Result::Ok && reply.len >= 3 && reply.data[1] == (did.id >> 8) &&
        reply.data[2] == (did.id & 0xFF)) {
      const uint8_t n = static_cast<uint8_t>(reply.len - 3 > 255 ? 255 : reply.len - 3);
      support[i] = Support::Yes;
      seenLen[i] = n;
      ok++;
      sumUs += reply.us;
      Serial.printf("OK %u B:", n);
      printHex(reply.data + 3, n);
      printValue(did, reply.data + 3, n);
    } else {
      support[i] = reply.result == Result::Negative ? Support::No : Support::Unknown;
      seenLen[i] = 0;
      printOutcome();
      if (reply.result == Result::Ok) {
        Serial.print(" (reply for another identifier:");
        printHex(reply.data, reply.len);
        Serial.print(")");
      }
    }
    printTiming();
    Serial.println();
  }
  scanned = true;
  Serial.printf("SCAN: %lu of %u supported", static_cast<unsigned long>(ok), static_cast<unsigned>(kDidCount));
  if (ok) Serial.printf(", %.1f ms average reply", sumUs / 1000.0 / ok);
  Serial.println();
}

// The supported identifiers, table order, up to max.
uint8_t supportedIds(uint16_t* out, uint8_t max) {
  if (!scanned) cmdScan();
  uint8_t n = 0;
  for (size_t i = 0; i < kDidCount && n < max; i++) {
    if (support[i] == Support::Yes) out[n++] = kDids[i].id;
  }
  return n;
}

// Most identifiers one request took, 0 if not even two.
uint8_t cmdMulti() {
  uint16_t ids[kMaxMulti];
  const uint8_t n = supportedIds(ids, kMaxMulti);
  if (n < 2) {
    Serial.println("MULTI: needs at least two supported identifiers (SCAN)");
    return 0;
  }
  Serial.printf("MULTI: up to %u identifiers per request\n", n);
  uint8_t best = 0;
  for (uint8_t k = 2; k <= n; k++) {
    readDids(ids, k);
    Serial.printf("  %2u ids, %2u B request: ", k, 1 + 2 * k);
    printOutcome();
    if (reply.result == Result::Ok) {
      uint8_t starts[kMaxMulti], lens[kMaxMulti];
      const bool lined = splitReply(ids, k, starts, lens);
      Serial.printf(", %u B reply%s", static_cast<unsigned>(reply.len), lined ? "" : " - DOESN'T MATCH THE REQUEST:");
      if (!lined) printHex(reply.data, reply.len);
      printTiming();
      Serial.println();
      if (!lined) break;
      best = k;
    } else {
      printTiming();
      Serial.println();
      break;
    }
  }
  Serial.printf("MULTI: %u identifiers in one request at most\n", best);
  return best;
}

void rate(const uint8_t* req, size_t n, uint32_t count) {
  Serial.printf("RATE: %lu x", static_cast<unsigned long>(count));
  printHex(req, n);
  Serial.printf(" (%s)\n", addr.ext ? "extended addressing" : "normal addressing");
  uint32_t ok = 0, minUs = UINT32_MAX, maxUs = 0, fails[7] = {};
  uint64_t sumUs = 0;
  uint8_t framesIn = 0;
  const uint32_t t0 = micros();
  for (uint32_t i = 0; i < count; i++) {
    const Result r = transact(req, n);
    if (r == Result::Refused || r == Result::TxBlocked) {
      Serial.printf("RATE: stopped, %s\n", resultName(r));
      return;
    }
    if (r == Result::Ok) {
      ok++;
      sumUs += reply.us;
      framesIn = reply.framesIn;
      if (reply.us < minUs) minUs = reply.us;
      if (reply.us > maxUs) maxUs = reply.us;
    } else {
      fails[static_cast<uint8_t>(r)]++;
    }
  }
  const float seconds = (micros() - t0) / 1e6f;
  Serial.printf("RATE: %lu of %lu OK", static_cast<unsigned long>(ok), static_cast<unsigned long>(count));
  if (ok) {
    Serial.printf(", reply %.1f / %.1f / %.1f ms (min / mean / max), %u frames each", minUs / 1000.0,
                  static_cast<double>(sumUs) / ok / 1000.0, maxUs / 1000.0, framesIn);
  }
  Serial.printf(", %.1f requests/s\n", count / seconds);
  for (uint8_t r = 1; r < 7; r++) {
    if (fails[r]) Serial.printf("  %s: %lu\n", resultName(static_cast<Result>(r)), static_cast<unsigned long>(fails[r]));
  }
}

void cmdDdid(const uint16_t* given, uint8_t givenCount) {
  uint16_t ids[kMaxDdidSources];
  uint8_t n = givenCount;
  if (n == 0) {
    n = supportedIds(ids, kMaxDdidSources);
  } else {
    if (n > kMaxDdidSources) n = kMaxDdidSources;
    memcpy(ids, given, n * sizeof(uint16_t));
  }
  if (n == 0) {
    Serial.println("DDID: no identifiers to define it from (SCAN)");
    return;
  }
  uint8_t req[4 + 4 * kMaxDdidSources];
  req[0] = 0x2C;
  req[1] = 0x01;  // defineByIdentifier
  req[2] = kDynamicDid >> 8;
  req[3] = kDynamicDid & 0xFF;
  size_t len = 4;
  uint8_t widths[kMaxDdidSources];
  for (uint8_t k = 0; k < n; k++) {
    const int i = didIndex(ids[k]);
    widths[k] = i < 0 ? 2 : (seenLen[i] ? seenLen[i] : kDids[i].width);
    req[len++] = static_cast<uint8_t>(ids[k] >> 8);
    req[len++] = static_cast<uint8_t>(ids[k] & 0xFF);
    req[len++] = 1;          // from the first byte
    req[len++] = widths[k];  // this many bytes
  }
  Serial.printf("DDID: define %04X from %u identifiers: ", kDynamicDid, n);
  transact(req, len);
  printOutcome();
  printTiming();
  Serial.println();
  if (reply.result == Result::Negative && (reply.nrc == 0x7F || reply.nrc == 0x22 || reply.nrc == 0x33)) {
    Serial.println("DDID: try SESSION 03 (and KEEP ON) first");
  }
  if (reply.result == Result::Ok) {
    const uint8_t read[3] = {0x22, kDynamicDid >> 8, kDynamicDid & 0xFF};
    transact(read, 3);
    Serial.printf("DDID: read %04X: ", kDynamicDid);
    printOutcome();
    printTiming();
    Serial.println();
    if (reply.result == Result::Ok && reply.len >= 3) {
      size_t at = 3;
      for (uint8_t k = 0; k < n && at + widths[k] <= reply.len; k++) {
        const int i = didIndex(ids[k]);
        Serial.printf("  %04X:", ids[k]);
        printHex(reply.data + at, widths[k]);
        if (i >= 0) printValue(kDids[i], reply.data + at, widths[k]);
        Serial.println();
        at += widths[k];
      }
      rate(read, 3, kReportRateCount);
    }
  }
  const uint8_t clear[4] = {0x2C, 0x03, kDynamicDid >> 8, kDynamicDid & 0xFF};
  transact(clear, 4);
  Serial.printf("DDID: clear %04X: ", kDynamicDid);
  printOutcome();
  Serial.println();
}

void setBmw(uint8_t ecu) { addr = {0x6F1, 0x600u + ecu, true, ecu, 0xF1, 0xCC}; }

// Mode 0x01 and 0x22 in turn, `block` of each per round: does one break the
// other, and does the first request after a switch pay for it? The 0x22 side
// uses the current addressing: an ECU, or OBD (0x7DF) like the Mode 0x01 side.
void cmdMix(uint32_t rounds, uint32_t block) {
  const Addressing uds = addr;
  const uint8_t obdReq[2] = {0x01, 0x0C};
  const uint8_t udsReq[3] = {0x22, 0x48, 0x07};
  Serial.printf("MIX: %lu rounds of %lu x 01 0C (7DF) then %lu x 22 4807 (%03lX)\n",
                static_cast<unsigned long>(rounds), static_cast<unsigned long>(block),
                static_cast<unsigned long>(block), static_cast<unsigned long>(uds.txId));
  // [side: 0 Mode 0x01, 1 Mode 0x22][0 first after a switch, 1 the rest]
  uint32_t tries[2][2] = {}, ok[2][2] = {}, fails[2][7] = {};
  uint64_t sumUs[2] = {};
  bool stopped = false;
  for (uint32_t r = 0; r < rounds && !stopped; r++) {
    for (uint8_t side = 0; side < 2 && !stopped; side++) {
      addr = side ? uds : kObd;
      for (uint32_t i = 0; i < block; i++) {
        const Result res = side ? transact(udsReq, 3) : transact(obdReq, 2);
        if (res == Result::TxBlocked || res == Result::Refused) {
          Serial.printf("MIX: stopped, %s\n", resultName(res));
          stopped = true;
          break;
        }
        const uint8_t pos = i == 0 ? 0 : 1;
        tries[side][pos]++;
        if (res == Result::Ok) {
          ok[side][pos]++;
          sumUs[side] += reply.us;
        } else {
          fails[side][static_cast<uint8_t>(res)]++;
        }
      }
    }
  }
  addr = uds;
  for (uint8_t side = 0; side < 2; side++) {
    const uint32_t okAll = ok[side][0] + ok[side][1];
    Serial.printf("  %s: first after a switch %lu/%lu OK", side ? "Mode 0x22" : "Mode 0x01",
                  static_cast<unsigned long>(ok[side][0]), static_cast<unsigned long>(tries[side][0]));
    if (block > 1) {
      Serial.printf(", the rest %lu/%lu OK", static_cast<unsigned long>(ok[side][1]),
                    static_cast<unsigned long>(tries[side][1]));
    }
    if (okAll) Serial.printf(", %.1f ms mean reply", static_cast<double>(sumUs[side]) / okAll / 1000.0);
    for (uint8_t f = 1; f < 7; f++) {
      if (fails[side][f]) {
        Serial.printf(", %s %lu", resultName(static_cast<Result>(f)), static_cast<unsigned long>(fails[side][f]));
      }
    }
    Serial.println();
  }
}

void printStatus() {
  const twai_status_info_t s = canStatus();
  Serial.printf("up %lus | CAN %s, %s%s | ", millis() / 1000, canRunning ? "running" : "STOPPED",
                listenOnly ? "listen-only" : "armed (transceiver on)", s.state == TWAI_STATE_BUS_OFF ? ", BUS OFF" : "");
  if (addr.ext) {
    Serial.printf("ECU %02X: %03lX -> %03lX, extended addressing", addr.target, static_cast<unsigned long>(addr.txId),
                  static_cast<unsigned long>(addr.rxId));
  } else {
    Serial.printf("%03lX -> %03lX, normal addressing", static_cast<unsigned long>(addr.txId),
                  static_cast<unsigned long>(addr.rxId));
  }
  char pad[8];
  if (addr.pad < 0) snprintf(pad, sizeof(pad), "none");
  else snprintf(pad, sizeof(pad), "%02X", addr.pad);
  Serial.printf(" | timeout %lu ms, pad %s%s%s | TEC %lu REC %lu, bus errors %lu, rx missed %lu\n",
                static_cast<unsigned long>(timeoutMs), pad, trace ? ", trace" : "", keepAlive ? ", keep-alive" : "",
                static_cast<unsigned long>(s.tx_error_counter), static_cast<unsigned long>(s.rx_error_counter),
                static_cast<unsigned long>(s.bus_error_count), static_cast<unsigned long>(s.rx_missed_count));
}

// One RPM read with each padding: does the ECU care? Leaves the current
// padding as it was.
void cmdPads() {
  const int16_t saved = addr.pad;
  const int16_t pads[3] = {0xCC, 0x55, -1};
  const uint16_t rpm = 0x4807;
  for (int16_t p : pads) {
    addr.pad = p;
    readDids(&rpm, 1);
    if (p < 0) Serial.print("PADS: none (DLC = bytes used): ");
    else Serial.printf("PADS: %02X: ", p);
    printOutcome();
    printTiming();
    Serial.println();
  }
  addr.pad = saved;
}

// Every frame on the bus, any ID, for `ms`: up to 300 printed, the rest
// counted. Times from the start.
void sniff(uint32_t ms) {
  const uint32_t t0 = micros();
  uint32_t printed = 0, more = 0;
  twai_message_t m;
  while (micros() - t0 < ms * 1000) {
    if (twai_receive(&m, pdMS_TO_TICKS(1)) != ESP_OK) continue;
    if (printed >= 300) {
      more++;
      continue;
    }
    const uint8_t len = m.data_length_code > 8 ? 8 : m.data_length_code;
    Serial.printf(m.extd ? "  %9.3f ms %08lX [%u]:" : "  %9.3f ms %03lX [%u]:", (micros() - t0) / 1000.0,
                  static_cast<unsigned long>(m.identifier), m.data_length_code);
    printHex(m.data, len);
    Serial.println();
    printed++;
  }
  if (more) Serial.printf("  ... and %lu more\n", static_cast<unsigned long>(more));
  Serial.printf("SNIFF: %lu frames in %lu ms\n", static_cast<unsigned long>(printed + more),
                static_cast<unsigned long>(ms));
}

// Sends one single-frame request with the current addressing, then prints
// every frame for a second, whatever its ID: for replies that don't come
// where the probe expects them.
void cmdWatch(const uint8_t* req, size_t n) {
  const uint8_t o = addr.ext ? 1 : 0;
  if (!allowed(req, n)) {
    Serial.println("WATCH: not an allowed request");
    return;
  }
  if (n > 7u - o) {
    Serial.println("WATCH: single-frame requests only");
    return;
  }
  twai_message_t stale;
  while (twai_receive(&stale, 0) == ESP_OK) {
  }
  uint8_t f[8];
  if (o) f[0] = addr.target;
  f[o] = static_cast<uint8_t>(n);
  memcpy(f + o + 1, req, n);
  if (!sendFrame(f, static_cast<uint8_t>(o + 1 + n))) {
    Serial.println("WATCH: can't transmit");
    return;
  }
  Serial.printf("WATCH: sent on %03lX:", static_cast<unsigned long>(addr.txId));
  printHex(f, o + 1 + n);
  Serial.println(", every frame for 1 s:");
  sniff(1000);
  finishSending();
}

void cmdReport() {
  Serial.println("==== REPORT ====");
  printStatus();
  cmdPads();
  cmdScan();
  const uint8_t best = cmdMulti();
  const uint8_t rpm[3] = {0x22, 0x48, 0x07};
  rate(rpm, 3, kReportRateCount);
  uint16_t ids[kMaxMulti];
  for (uint8_t k : {uint8_t{2}, uint8_t{3}, uint8_t{4}, best}) {
    if (k < 2 || k > best) continue;
    const uint8_t n = supportedIds(ids, k);
    uint8_t req[1 + 2 * kMaxMulti];
    req[0] = 0x22;
    for (uint8_t j = 0; j < n; j++) {
      req[1 + 2 * j] = static_cast<uint8_t>(ids[j] >> 8);
      req[2 + 2 * j] = static_cast<uint8_t>(ids[j] & 0xFF);
    }
    rate(req, 1u + 2u * n, kReportRateCount);
    if (k == best) break;
  }
  cmdDdid(nullptr, 0);
  const Addressing saved = addr;
  addr = kObd;
  const uint8_t obd1[2] = {0x01, 0x0C};
  const uint8_t obd3[4] = {0x01, 0x0C, 0x11, 0x49};
  rate(obd1, 2, kReportRateCount);
  rate(obd3, 4, kReportRateCount);
  addr = saved;
  cmdMix(100, 1);
  cmdMix(10, 10);
  printStatus();
  Serial.println("==== END ====");
}

// Hex tokens after the command word, up to max. -1 on a bad token.
int parseHex(const String& args, uint32_t* out, int max) {
  int n = 0;
  const char* p = args.c_str();
  while (*p) {
    while (*p == ' ') p++;
    if (!*p) break;
    if (n >= max) return -1;
    char* end;
    const unsigned long v = strtoul(p, &end, 16);
    if (end == p || (*end && *end != ' ')) return -1;
    out[n++] = static_cast<uint32_t>(v);
    p = end;
  }
  return n;
}

void printHelp() {
  Serial.println("REPORT | SCAN | R dddd.. | MULTI | RATE n xx.. | DDID [dddd..] | MIX rounds [block] | PADS | RAW xx.. |");
  Serial.println("SESSION 01|03 | TP | KEEP ON|OFF | ECU xx | OBD | ID ttt rrr | TIMEOUT ms | PAD xx|NONE | TRACE ON|OFF |");
  Serial.println("LISTEN | SNIFF [ms] | WATCH xx.. | TX ON|OFF | S");
}

void handleLine(String cmd) {
  cmd.trim();
  cmd.toUpperCase();
  const int sp = cmd.indexOf(' ');
  const String word = sp < 0 ? cmd : cmd.substring(0, sp);
  const String args = sp < 0 ? String() : cmd.substring(sp + 1);
  uint32_t v[64];
  const int n = parseHex(args, v, 64);

  if (word == "S") {
    printStatus();
  } else if (word == "HELP" || word == "?") {
    printHelp();
  } else if (word == "REPORT") {
    cmdReport();
  } else if (word == "SCAN") {
    cmdScan();
  } else if (word == "MULTI") {
    cmdMulti();
  } else if (word == "PADS") {
    cmdPads();
  } else if (word == "SNIFF") {
    const long ms = args.length() ? args.toInt() : 1000;
    if (ms >= 1 && ms <= 10000) sniff(static_cast<uint32_t>(ms));
    else Serial.println("SNIFF: 1-10000 ms");
  } else if (word == "WATCH" && n >= 1) {
    uint8_t req[64];
    for (int i = 0; i < n; i++) req[i] = static_cast<uint8_t>(v[i]);
    cmdWatch(req, static_cast<size_t>(n));
  } else if (word == "R" && n >= 1 && n <= kMaxMulti) {
    uint16_t ids[kMaxMulti];
    for (int i = 0; i < n; i++) ids[i] = static_cast<uint16_t>(v[i]);
    readDids(ids, static_cast<uint8_t>(n));
    printOutcome();
    printTiming();
    Serial.println();
    if (reply.result == Result::Ok) {
      uint8_t starts[kMaxMulti], lens[kMaxMulti];
      if (splitReply(ids, static_cast<uint8_t>(n), starts, lens)) {
        for (int k = 0; k < n; k++) {
          Serial.printf("  %04X %u B:", ids[k], lens[k]);
          printHex(reply.data + starts[k], lens[k]);
          const int i = didIndex(ids[k]);
          if (i >= 0) printValue(kDids[i], reply.data + starts[k], lens[k]);
          Serial.println();
        }
      } else {
        Serial.print("  reply:");
        printHex(reply.data, reply.len);
        Serial.println();
      }
    }
  } else if (word == "RATE" && n >= 2) {
    // The count is decimal; the request bytes hex.
    const long count = args.substring(0, args.indexOf(' ')).toInt();
    uint8_t req[63];
    for (int i = 1; i < n; i++) req[i - 1] = static_cast<uint8_t>(v[i]);
    if (count > 0 && count <= 10000) rate(req, static_cast<size_t>(n - 1), static_cast<uint32_t>(count));
    else Serial.println("RATE: count 1-10000");
  } else if (word == "DDID" && n >= 0) {
    uint16_t ids[kMaxDdidSources];
    const int k = n > kMaxDdidSources ? kMaxDdidSources : n;
    for (int i = 0; i < k; i++) ids[i] = static_cast<uint16_t>(v[i]);
    cmdDdid(ids, static_cast<uint8_t>(k));
  } else if (word == "RAW" && n >= 1) {
    uint8_t req[64];
    for (int i = 0; i < n; i++) req[i] = static_cast<uint8_t>(v[i]);
    transact(req, static_cast<size_t>(n));
    printOutcome();
    printTiming();
    if (reply.len) {
      Serial.print(":");
      printHex(reply.data, reply.len);
    }
    Serial.println();
  } else if (word == "SESSION" && n == 1) {
    const uint8_t req[2] = {0x10, static_cast<uint8_t>(v[0])};
    transact(req, 2);
    printOutcome();
    if (reply.len) printHex(reply.data, reply.len);
    Serial.println();
  } else if (word == "TP") {
    const uint8_t req[2] = {0x3E, 0x00};
    transact(req, 2);
    printOutcome();
    printTiming();
    Serial.println();
  } else if (cmd == "KEEP ON" || cmd == "KEEP OFF") {
    keepAlive = cmd == "KEEP ON";
    printStatus();
  } else if (word == "ECU" && n == 1 && v[0] <= 0xFF) {
    setBmw(static_cast<uint8_t>(v[0]));
    printStatus();
  } else if (word == "OBD") {
    addr = kObd;
    printStatus();
  } else if (word == "ID" && n == 2 && v[0] <= 0x7FF && v[1] <= 0x7FF) {
    addr = {v[0], v[1], false, 0, 0, 0x55};
    printStatus();
  } else if (word == "TIMEOUT") {
    const long ms = args.toInt();
    if (ms >= 10 && ms <= 5000) timeoutMs = static_cast<uint32_t>(ms);
    printStatus();
  } else if (cmd == "PAD NONE") {
    addr.pad = -1;
    printStatus();
  } else if (word == "PAD" && n == 1 && v[0] <= 0xFF) {
    addr.pad = static_cast<int16_t>(v[0]);
    printStatus();
  } else if (word == "MIX" && n >= 1 && n <= 2) {
    const long rounds = args.toInt();
    const long block = n == 2 ? args.substring(args.indexOf(' ') + 1).toInt() : 1;
    if (rounds >= 1 && rounds <= 1000 && block >= 1 && block <= 100) {
      cmdMix(static_cast<uint32_t>(rounds), static_cast<uint32_t>(block));
    } else {
      Serial.println("MIX: rounds 1-1000, block 1-100");
    }
  } else if (cmd == "TRACE ON" || cmd == "TRACE OFF") {
    trace = cmd == "TRACE ON";
    printStatus();
  } else if (word == "LISTEN") {
    uint32_t frames, ids, errors;
    listen(frames, ids, errors);
    Serial.printf("LISTEN: %lu frames, %lu IDs, %lu bus errors in 500 ms\n", static_cast<unsigned long>(frames),
                  static_cast<unsigned long>(ids), static_cast<unsigned long>(errors));
  } else if (cmd == "TX ON") {
    Serial.printf("CAN: %s\n", startCan(false) ? "armed" : "FAILED to start");
  } else if (cmd == "TX OFF") {
    Serial.printf("CAN: %s\n", startCan(true) ? "listen-only" : "FAILED to start");
  } else if (cmd.length()) {
    Serial.printf("Unknown or malformed '%s'\n", cmd.c_str());
    printHelp();
  }
}

}  // namespace

void setup() {
  pinMode(kLedPin, OUTPUT);
  digitalWrite(kLedPin, HIGH);
  pinMode(kSilentPin, INPUT);  // listen-only until the bus has been heard

  // Never block on a USB host that isn't reading. With no wait, whatever
  // doesn't fit the transmit buffer is dropped, and the default buffer is 256
  // bytes: less than one status line and a SCAN line together. 16 KB holds
  // any burst the probe prints.
  Serial.setTxBufferSize(16384);
  Serial.setTxTimeoutMs(0);
  Serial.begin(115200);
  const uint32_t start = millis();
  while (!Serial && millis() - start < 1000) delay(10);

  Serial.println();
  Serial.println("Gnimu-CAN UDS probe");
  checkBusAndArm();
  printStatus();
  printHelp();
}

void loop() {
  // Bus-off: back to listen-only; TX ON (or a reset) to try again.
  if (canRunning && !listenOnly && canStatus().state == TWAI_STATE_BUS_OFF) {
    Serial.printf("CAN: bus-off - %s\n", startCan(true) ? "back to listen-only" : "FAILED to restart");
  }
  if (keepAlive && !listenOnly && millis() - lastKeepAliveMs >= kKeepAliveMs) {
    // 3E 80: tester present, no reply wanted.
    const uint8_t o = addr.ext ? 1 : 0;
    uint8_t f[4] = {addr.target, 0x02, 0x3E, 0x80};
    sendFrame(o ? f : f + 1, static_cast<uint8_t>(3 + o));
    finishSending();
    lastKeepAliveMs = millis();
  }
  // Drop traffic between commands, so the receive queue never fills.
  twai_message_t m;
  while (canRunning && twai_receive(&m, 0) == ESP_OK) {
  }

  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\r' || c == '\n') {
      if (line.length()) handleLine(line);
      line = "";
    } else if (line.length() < 160) {
      line += c;
    }
  }
  delay(1);
}
