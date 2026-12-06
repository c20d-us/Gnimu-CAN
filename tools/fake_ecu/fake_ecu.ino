// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

// ============================================================================
// TOOL: Fake ECU
//
// A bench stand-in for a car's engine ECU, on a second XIAO ESP32C6 and CAN Pal
// wired like the Gnimu-CAN carrier (D9 TX, D10 RX, D8 to the CAN Pal's S).
// It answers OBD-II Mode 0x01 requests on 0x7DF (functional) and 0x7E0
// (physical) from 0x7E8, with values that change over time:
//
//   PID 0x00  supported PIDs 01-20 (05, 0B, 0C, 0D, 0F, 11, 20)
//   PID 0x05  coolant temperature, 90 °C
//   PID 0x0B  manifold absolute pressure, 30-200 kPa following the throttle
//   PID 0x0C  RPM, sweeping 800-6500 and back over 20 s
//   PID 0x0D  vehicle speed, 0-120 km/h with the RPM sweep
//   PID 0x0F  intake air temperature, 30 °C
//   PID 0x11  throttle, a 0-100 % sawtooth every 5 s
//   PID 0x20  supported PIDs 21-40 (2F, 33, 40)
//   PID 0x2F  fuel level, 60 %
//   PID 0x33  barometric pressure, 101 kPa
//   PID 0x40  supported PIDs 41-60 (46, 49, 5C, 60)
//   PID 0x46  ambient air temperature, 20 °C
//   PID 0x49  accelerator pedal, following the throttle
//   PID 0x5C  oil temperature, 100 °C
//   PID 0x60  supported PIDs 61-80 (77)
//   PID 0x77  charge air cooler temperature (bank 1 sensor 1), 45 °C
//
// Any other PID gets no answer, as on a real car. In "broadcast" mode it also
// sends a frame on 0x100 every 10 ms, the kind of chatter an ungatewayed bus
// carries, so Gnimu-OBD's listen-only rate check has something to hear. In
// "gateway" mode it stays silent until asked, like an OBD port behind a
// gateway. With SECOND on, a transmission ECU answers too, on 0x7E9 and
// before the engine, supporting neither RPM nor throttle. If its controller goes bus-off, it restarts it by itself, as a
// real ECU would, and says so.
//
// Console commands (end with Enter):
//   GATEWAY       silent until asked (Gnimu-OBD must use its gateway probe)
//   BROADCAST     chatter on 0x100 (Gnimu-OBD finds the rate by listening)
//   RATE 500      or RATE 250: the bus bit rate, kbit/s
//   DELAY n       wait n ms (0-100) before each reply
//   OFF / ON      stop answering entirely (the car switched off), or resume
//   HIDE / SHOW   leave RPM (0C) and throttle (11) out of the supported list
//                 and don't answer them (an ECU with nothing Gnimu-OBD polls),
//                 or put them back
//   MUTE / UNMUTE keep the chatter going but ignore every request (a bus with
//                 traffic where no ECU answers OBD), or answer again
//   SECOND / ONE  add a transmission ECU (0x7E9, answers first, PIDs 01 and
//                 0D only: no RPM or throttle), or go back to the engine alone
//   SILENT xx     claim PID xx (hex) is supported but never answer it
//   REFUSE xx     answer PID xx with "not supported" (negative response 31)
//   NORMAL        answer every supported PID again
//   DIRECT OFF    ignore requests to 0x7E0, answering only 0x7DF, like a
//                 gateway that passes only functional requests; DIRECT ON
//                 answers both again
//   S             print the status line now
//
// Target: Seeed XIAO ESP32C6, serial console at 115200. Leave the CAN Pal's
// termination switch ON on the bench (one 120 ohm end each side), and OFF
// before either board goes near a car.
// Build and flash: scripts/tool.sh fake_ecu --flash --monitor --port <port>
// ============================================================================

#include <Arduino.h>
#include <driver/twai.h>
#include <math.h>

#if !defined(CONFIG_IDF_TARGET_ESP32C6)
#error "fake_ecu supports the ESP32-C6 only"
#endif

namespace {

constexpr gpio_num_t kTxPin = GPIO_NUM_20;  // D9
constexpr gpio_num_t kRxPin = GPIO_NUM_18;  // D10
constexpr uint8_t kSilentPin = 19;          // D8: CAN Pal S; low = transmit
constexpr uint8_t kLedPin = LED_BUILTIN;    // GPIO15, active low

constexpr uint32_t kFunctionalId = 0x7DF;
constexpr uint32_t kPhysicalId = 0x7E0;
constexpr uint32_t kReplyId = 0x7E8;
constexpr uint32_t kTcmRequestId = 0x7E1;  // SECOND: the transmission ECU
constexpr uint32_t kTcmReplyId = 0x7E9;
constexpr uint32_t kChatterId = 0x100;
constexpr uint32_t kChatterPeriodMs = 10;
constexpr uint32_t kStatusPeriodMs = 1000;

uint32_t bitrate = 500000;
bool gatewayMode = false;
bool answering = true;
bool hidePolled = false;  // HIDE: no RPM or throttle
int silentPid = -1;       // SILENT: claimed but never answered
int refusePid = -1;       // REFUSE: answered "not supported"
bool directAnswered = true;  // DIRECT OFF: requests to 0x7E0 ignored
bool muted = false;       // MUTE: chatter, but no replies
bool secondEcu = false;   // SECOND: a transmission ECU answers too, first
uint32_t replyDelayMs = 2;

uint32_t requests = 0;
uint32_t replies = 0;
uint32_t unsupported = 0;
uint32_t chatterSent = 0;
uint32_t busOffRecoveries = 0;
uint32_t ledOffAtMs = 0;
String line;

bool startCan() {
  twai_stop();
  twai_driver_uninstall();
  const twai_timing_config_t t500 = TWAI_TIMING_CONFIG_500KBITS();
  const twai_timing_config_t t250 = TWAI_TIMING_CONFIG_250KBITS();
  const twai_timing_config_t timing = bitrate == 250000 ? t250 : t500;
  // No-ACK mode: our frames complete even when nothing acknowledges them. On a
  // two-node bench, Gnimu-OBD listening silently can't acknowledge, and a
  // normal-mode sender would abort every frame with an error flag and retry,
  // so the listener would never receive one. On a car, other ECUs acknowledge.
  // This node still acknowledges frames it receives.
  twai_general_config_t general = TWAI_GENERAL_CONFIG_DEFAULT(kTxPin, kRxPin, TWAI_MODE_NO_ACK);
  general.rx_queue_len = 32;
  general.tx_queue_len = 8;
  const twai_filter_config_t filter = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&general, &timing, &filter) != ESP_OK) return false;
  return twai_start() == ESP_OK;
}

// The values a running engine might report, changing over time.
float rpmNow(uint32_t ms) {
  const float phase = (ms % 20000) / 20000.0f;  // 0..1 over 20 s
  const float tri = phase < 0.5f ? phase * 2.0f : 2.0f - phase * 2.0f;
  return 800.0f + tri * (6500.0f - 800.0f);
}

float throttleNow(uint32_t ms) { return (ms % 5000) / 50.0f; }  // 0..100 % every 5 s

// Mode 0x01 data bytes (A, B, ...) for `pid`, or 0 if unsupported.
uint8_t pidData(uint8_t pid, uint32_t ms, uint8_t (&d)[4]) {
  if (hidePolled && (pid == 0x0C || pid == 0x11)) return 0;
  switch (pid) {
    case 0x00:  // supported 01-20: 05, 0B, 0C, 0D, 0F, 11 and 20
      // Bit 7 of A is PID 01, bit 0 of D is PID 20.
      d[0] = 0x08;  // 05
      d[1] = hidePolled ? 0x2A : 0x3A;  // 0B, 0C (unless hidden), 0D, 0F
      d[2] = hidePolled ? 0x00 : 0x80;  // 11 (unless hidden)
      d[3] = 0x01;  // 20: more support data follows
      return 4;
    case 0x20:  // supported 21-40: 2F, 33, and 40 (more follows)
      d[0] = 0x00;
      d[1] = 0x02;  // 2F
      d[2] = 0x20;  // 33
      d[3] = 0x01;  // 40
      return 4;
    case 0x40:  // supported 41-60: 46, 49, 5C, and 60 (more follows)
      d[0] = 0x04;  // 46
      d[1] = 0x80;  // 49
      d[2] = 0x00;
      d[3] = 0x11;  // 5C, 60
      return 4;
    case 0x60:  // supported 61-80: 77
      d[0] = 0x00;
      d[1] = 0x00;
      d[2] = 0x02;  // 77
      d[3] = 0x00;
      return 4;
    case 0x0B:
      d[0] = static_cast<uint8_t>(30.0f + throttleNow(ms) * 1.7f);
      return 1;
    case 0x33:
      d[0] = 101;
      return 1;
    case 0x2F:
      d[0] = static_cast<uint8_t>(60 * 255 / 100);
      return 1;
    case 0x49:
      d[0] = static_cast<uint8_t>(throttleNow(ms) * 255.0f / 100.0f);
      return 1;
    case 0x5C:
      d[0] = 100 + 40;
      return 1;
    case 0x77:
      d[0] = 0x01;  // bank 1 sensor 1 present
      d[1] = 45 + 40;
      return 2;
    case 0x05:
      d[0] = 90 + 40;
      return 1;
    case 0x0C: {
      const uint16_t raw = static_cast<uint16_t>(rpmNow(ms) * 4.0f);
      d[0] = raw >> 8;
      d[1] = raw & 0xFF;
      return 2;
    }
    case 0x0D:
      d[0] = static_cast<uint8_t>((rpmNow(ms) - 800.0f) / (6500.0f - 800.0f) * 120.0f);
      return 1;
    case 0x0F:
      d[0] = 30 + 40;
      return 1;
    case 0x11:
      d[0] = static_cast<uint8_t>(throttleNow(ms) * 255.0f / 100.0f);
      return 1;
    case 0x46:
      d[0] = 20 + 40;
      return 1;
    default:
      return 0;
  }
}

// The transmission ECU's PIDs: 0x00 (supported: 01 and 0D), 0x01 (monitor
// status, all clear) and 0x0D (speed). No RPM, no throttle.
uint8_t tcmPidData(uint8_t pid, uint32_t ms, uint8_t (&d)[4]) {
  switch (pid) {
    case 0x00:
      d[0] = 0x80;  // PID 01
      d[1] = 0x08;  // PID 0D
      d[2] = d[3] = 0x00;
      return 4;
    case 0x01:
      d[0] = d[1] = d[2] = d[3] = 0x00;
      return 4;
    case 0x0D:
      return pidData(0x0D, ms, d);
    default:
      return 0;
  }
}

void sendReply(uint32_t id, uint8_t pid, const uint8_t* d, uint8_t n) {
  twai_message_t m = {};
  m.identifier = id;
  m.data_length_code = 8;
  m.data[0] = static_cast<uint8_t>(2 + n);  // ISO-TP single frame: mode, PID, data
  m.data[1] = 0x41;
  m.data[2] = pid;
  for (uint8_t i = 0; i < 8 - 3; i++) m.data[3 + i] = i < n ? d[i] : 0x55;
  if (twai_transmit(&m, pdMS_TO_TICKS(10)) == ESP_OK) {
    replies++;
    digitalWrite(kLedPin, LOW);
    ledOffAtMs = millis() + 20;
  }
}

void refuse(uint8_t pid) {
  twai_message_t m = {};
  m.identifier = kReplyId;
  m.data_length_code = 8;
  const uint8_t d[8] = {0x03, 0x7F, 0x01, 0x31, 0x55, 0x55, 0x55, 0x55};  // request out of range
  memcpy(m.data, d, 8);
  (void)pid;
  if (twai_transmit(&m, pdMS_TO_TICKS(10)) == ESP_OK) replies++;
}

void reply(uint8_t pid) {
  if (pid == silentPid) return;
  if (pid == refusePid) {
    refuse(pid);
    return;
  }
  uint8_t d[4] = {};
  const uint8_t n = pidData(pid, millis(), d);
  if (n == 0) {
    unsupported++;
    return;
  }
  if (replyDelayMs) delay(replyDelayMs);
  sendReply(kReplyId, pid, d, n);
}

void tcmReply(uint8_t pid) {
  uint8_t d[4] = {};
  const uint8_t n = tcmPidData(pid, millis(), d);
  if (n > 0) sendReply(kTcmReplyId, pid, d, n);
}

void handleFrame(const twai_message_t& m) {
  const bool toTcm = secondEcu && m.identifier == kTcmRequestId;
  if (m.extd || (m.identifier != kFunctionalId && m.identifier != kPhysicalId && !toTcm)) return;
  if (m.data_length_code < 3 || m.data[0] != 0x02 || m.data[1] != 0x01) return;
  requests++;
  if (!directAnswered && m.identifier == kPhysicalId) return;
  if (!answering || muted) return;
  // The transmission answers a functional request before the engine does.
  if (secondEcu && m.identifier != kPhysicalId) tcmReply(m.data[2]);
  if (!toTcm) reply(m.data[2]);
}



void sendChatter() {
  twai_message_t m = {};
  m.identifier = kChatterId;
  m.data_length_code = 8;
  const uint32_t ms = millis();
  memcpy(m.data, &ms, sizeof(ms));
  if (twai_transmit(&m, 0) == ESP_OK) chatterSent++;
}

void printStatus() {
  twai_status_info_t s = {};
  twai_get_status_info(&s);
  Serial.printf("up %lus | %s, %lu kbit/s, %s%s%s%s, delay %lu ms | requests %lu, replies %lu, unsupported %lu, chatter %lu | "
                "TEC %lu REC %lu%s, bus-off recoveries %lu\n",
                millis() / 1000, gatewayMode ? "gateway" : "broadcast", bitrate / 1000, answering ? "answering" : "OFF",
                muted ? ", MUTED" : "", secondEcu ? ", +TCM 0x7E9" : "", hidePolled ? ", RPM+throttle HIDDEN" : "", replyDelayMs, requests, replies, unsupported, chatterSent, s.tx_error_counter, s.rx_error_counter,
                s.state == TWAI_STATE_BUS_OFF ? " BUS OFF" : "", busOffRecoveries);
  if (silentPid >= 0) Serial.printf("  PID %02X: claimed, never answered (SILENT)\n", silentPid);
  if (!directAnswered) Serial.printf("  requests to 0x7E0 ignored (DIRECT OFF)\n");
  if (refusePid >= 0) Serial.printf("  PID %02X: answered \"not supported\" (REFUSE)\n", refusePid);
}

void handleLine(String cmd) {
  cmd.trim();
  cmd.toUpperCase();
  if (cmd == "GATEWAY" || cmd == "BROADCAST") {
    gatewayMode = cmd == "GATEWAY";
  } else if (cmd == "OFF") {
    answering = false;
  } else if (cmd == "ON") {
    answering = true;
  } else if (cmd == "HIDE") {
    hidePolled = true;
  } else if (cmd == "SHOW") {
    hidePolled = false;
  } else if (cmd.startsWith("SILENT ") || cmd.startsWith("REFUSE ")) {
    const int pid = static_cast<int>(strtol(cmd.substring(7).c_str(), nullptr, 16));
    if (cmd.startsWith("SILENT ")) silentPid = pid; else refusePid = pid;
  } else if (cmd == "DIRECT OFF" || cmd == "DIRECT ON") {
    directAnswered = cmd == "DIRECT ON";
  } else if (cmd == "NORMAL") {
    silentPid = refusePid = -1;
  } else if (cmd == "SECOND" || cmd == "ONE") {
    secondEcu = cmd == "SECOND";
  } else if (cmd == "MUTE") {
    muted = true;
  } else if (cmd == "UNMUTE") {
    muted = false;
  } else if (cmd == "RATE 500" || cmd == "RATE 250") {
    bitrate = cmd.endsWith("500") ? 500000 : 250000;
    Serial.printf("CAN: %s\n", startCan() ? "restarted" : "failed to restart");
  } else if (cmd.startsWith("DELAY ")) {
    const long v = cmd.substring(6).toInt();
    if (v >= 0 && v <= 100) replyDelayMs = static_cast<uint32_t>(v);
  } else if (cmd != "S") {
    Serial.printf("Unknown '%s': GATEWAY, BROADCAST, RATE 500|250, DELAY n, OFF, ON, HIDE, SHOW, SECOND, ONE, SILENT xx, REFUSE xx, NORMAL, DIRECT OFF|ON, MUTE, UNMUTE, S\n", cmd.c_str());
    return;
  }
  printStatus();
}

}  // namespace

void setup() {
  pinMode(kLedPin, OUTPUT);
  digitalWrite(kLedPin, HIGH);
  // This board always transmits: hold the CAN Pal out of silent mode.
  pinMode(kSilentPin, OUTPUT);
  digitalWrite(kSilentPin, LOW);

  // Never block on a USB host that isn't reading (see Gnimu-OBD's
  // docs/architecture.md, Console).
  Serial.setTxTimeoutMs(0);
  Serial.begin(115200);
  const uint32_t start = millis();
  while (!Serial && millis() - start < 1000) delay(10);

  Serial.println();
  Serial.println("Gnimu-CAN fake ECU");
  Serial.printf("CAN: %s at %lu kbit/s\n", startCan() ? "started" : "FAILED", bitrate / 1000);
  Serial.println("Commands: GATEWAY, BROADCAST, RATE 500|250, DELAY n, OFF, ON, HIDE, SHOW, SECOND, ONE, SILENT xx, REFUSE xx, NORMAL, DIRECT OFF|ON, MUTE, UNMUTE, S");
  printStatus();
}

void loop() {
  static uint32_t lastChatter = 0;
  static uint32_t lastStatus = 0;
  const uint32_t now = millis();

  // Bus-off: the controller has switched itself off after too many failed
  // transmissions (on the bench, when RATE changes while Gnimu-OBD is still
  // active at the old rate and error-frames everything sent). A real ECU
  // recovers, so this does too: restart the controller once a second.
  static uint32_t lastBusOffCheck = 0;
  if (now - lastBusOffCheck >= 1000) {
    lastBusOffCheck = now;
    twai_status_info_t st = {};
    if (twai_get_status_info(&st) == ESP_OK && st.state == TWAI_STATE_BUS_OFF) {
      busOffRecoveries++;
      Serial.printf("CAN: bus-off - restarting the controller (%lu so far): %s\n", busOffRecoveries,
                    startCan() ? "ok" : "FAILED");
    }
  }

  twai_message_t m;
  while (twai_receive(&m, 0) == ESP_OK) handleFrame(m);

  if (!gatewayMode && answering && now - lastChatter >= kChatterPeriodMs) {
    lastChatter = now;
    sendChatter();
  }
  if (ledOffAtMs && now >= ledOffAtMs) {
    digitalWrite(kLedPin, HIGH);
    ledOffAtMs = 0;
  }
  if (now - lastStatus >= kStatusPeriodMs * 5) {
    lastStatus = now;
    printStatus();
  }

  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\r' || c == '\n') {
      if (line.length()) handleLine(line);
      line = "";
    } else if (line.length() < 32) {
      line += c;
    }
  }
  delay(1);
}
