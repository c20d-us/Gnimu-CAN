# UDS probe test: the M2's DME

A step-by-step for finding out how the 2018 BMW F87 M2's engine ECU (DME, an N55) answers manufacturer identifiers, with the [`uds_probe`](../tools/uds_probe/) tool. Its results decide how the M2's [vehicle profile](architecture.md#vehicle-profiles) is built.

The steps run from the simplest to the most involved. Each one depends on the ones before it, so if a step fails, stop there and work out why before going on. Each stage ends with what its result decides. Stages 7 and later are optional.

The probe sends only reads and settings the ECU forgets by itself (see the top of [`uds_probe.ino`](../tools/uds_probe/uds_probe.ino)). It listens silently at boot and arms only if the bus sounds right. Armed, its transceiver is on and it acknowledges frames like any node, but it starts a frame only when you type a command.

**First run, 2026-12-03:** the DME doesn't answer on BMW's `0x6F1` through the OBD port. It answers 0x22 on the OBD functional address, `0x7DF` → `0x7E8`, so on the M2 type `OBD` before Stage 3 and every stage after it, instead of `ECU 12`. The [results](#results-m2-2026-12-03) are at the end, then what the [first drive](#first-drive-mode-0x01-values-refresh-at-about-5-hz) showed about how often the values refresh.

**Assumed before the first run** (from the [N55 PID list](https://thesecretingredient.neocities.org/bmw/dme/n55/), the [BMW page](https://thesecretingredient.neocities.org/bmw/) and the [RaceCapture script](https://github.com/jcevanco/rcp_bmw_service_0x22), tested on a G29):

- Requests go on `0x6F1` with the DME's address `0x12` first, and replies come on `0x612` with `0xF1` first.
- Reads work in the default session.
- Values are big-endian, scaled as raw × factor + offset.
- The identifier list's widths and scaling are right.
- The gateway won't take Mode 0x01 and 0x22 "at the same time". What that means for one request at a time is unknown.

---

## Stage 0: at the desk

With the unit on USB only, not plugged into anything. There's no bench rig, so this checks only what needs no bus: the build, the console, and the probe's own refusals.

- [ ] **Flash the probe:** `scripts/tool.sh uds_probe --flash --monitor`.
- [ ] **Stays listen-only with no bus.** The boot lines show `0 frames` and `staying listen-only`.
- [ ] **Won't transmit while listen-only.** `RAW 01 0C`: `can't transmit`.
- [ ] **Refuses services outside its list.** `RAW 11 01` (ECU reset) and `RAW 14 FF FF FF` (clear DTCs): both `not an allowed request`. They're refused before anything is sent, so this holds in the car too.
- [ ] **Termination switch off.** The CAN Pal's termination switch must be **off**: the car's bus is already terminated.

Nothing else can be checked before the car. Every request, reply, timeout and refusal from an ECU runs for the first time in Stages 2 and 3. That's why Stage 2 starts with the path the firmware already uses.

---

## In the car

Take the unit, the OBD-II helper, and the laptop with its USB-C cable.

**Every stage below:**

- Connect the laptop to the unit's USB-C **before** plugging the unit into the OBD-II port (see the USB-C note in [car-test.md](car-test.md)). Open the console and keep a copy of everything it prints:

  ```bash
  scripts/tool.sh uds_probe --monitor | tee m2-probe-1.log
  ```

  If the console misbehaves through `tee`, drop it and copy the terminal's output at the end instead.
- **Stop and unplug** if the car shows any new warning, or if `S` shows `BUS OFF` or rising `TEC`/`REC`.
- Afterwards, switch the ignition off and on once, and check the dash for warnings.

---

## Stage 1: listening only

No requests yet. This checks the unit arms cleanly and the bus settles.

1. Ignition on, engine running. Plug the unit in.
2. The boot lines show frames heard, `0 bus errors`, and `CAN: armed`. On the M2 the boot check hears about 2,300 frames from 1 ID: nothing else on the OBD segment acknowledges frames, so while the probe listens silently the gateway resends one frame back to back (seen 2026-12-03). If the unit was powered from USB before the car, the boot check ran on a dead bus: type `LISTEN`, then `TX ON` if it shows frames and no bus errors.
3. Once armed, `LISTEN` again. With the probe acknowledging, the flood should stop: fewer frames, more than one ID, still 0 bus errors. Note the counts.
4. `S`, wait a minute without typing, then `S` again: `TEC 0 REC 0`, and bus errors no higher.

| Result | Decides |
|---|---|
| Armed, counters at 0 | Go on |
| `staying listen-only` | The bus was silent or had errors at boot. `LISTEN` shows which. The firmware arms on the M2, so a reset with the engine running should fix it |
| `TEC`/`REC` or bus errors rising while idle | The controller is unhappy on this bus. Stop and unplug: bring the log back |

## Stage 2: Mode 0x01, the known-good path

The firmware already polls this car with Mode 0x01, so this checks the probe's transmit and receive path against something that is known to work.

1. `OBD`
2. `RAW 01 0C`: `OK` with `41 0C` and two bytes. RPM = ((A × 256) + B) ÷ 4, about the idle speed.
3. `RAW 01 05`: coolant temperature = A − 40 °C. Note it for Stage 4.

| Result | Decides |
|---|---|
| Both OK | Go on |
| `no reply` | Something basic is wrong with the probe, since the firmware gets replies here. `TRACE ON` and retry; compare with the firmware's `D` report |

## Stage 3: the first 0x22 read

The one that matters most: does the DME answer at all, and how? It's also the first time the extended addressing has run.

1. `ECU 12`
2. `TRACE ON`
3. `R 4807` (engine speed). Expect `OK`, then `4807 2 B: xx xx -> ... rpm`, close to the idle speed. The trace shows one `TX 6F1` line starting `12 03 22 48 07` and one `RX 612` line starting `F1 05 62 48 07`.
4. `TRACE OFF`

**If there's no reply**, try these in order and stop at the first that works:

1. `PADS`: the same read padded with `0xCC`, `0x55` and not at all. If only one works, set it with `PAD xx` or `PAD NONE`, and note it.
2. Look at the trace again: did any `RX 612` frame come at all? A frame starting `F1 03 7F 22` is a refusal; its third byte is the reason.
3. `SESSION 03`, `KEEP ON`, `R 4807`. If that works, the profile needs an extended session and keep-alives. `KEEP OFF` and `SESSION 01` afterwards.

| Result | Decides |
|---|---|
| OK in the default session | The framing is confirmed; the profile needs no session handling |
| OK only with one padding | The profile pads that way |
| OK only in session 03 | The profile needs `10 03` at the start of each session and tester present every couple of seconds |
| Nothing works | Stop. Mode 0x22 isn't reachable this way on the M2. Bring the trace back |

## Stage 4: which identifiers, and are the values right

1. Engine idling, in Park or neutral. `SCAN`.
2. For each line, note `OK` or the refusal, and the byte count. Any `(page says N bytes)` note means the page's width is wrong.
3. Check the values that can be checked:

| Identifier | Check against |
|---|---|
| `4807` engine speed | The tach, and Stage 2's RPM |
| `4300` coolant | Stage 2's Mode 0x01 coolant. **Two sources disagree:** the N55 list says 1 byte, × 0.75 − 48; the BMW page's example says × 0.1 − 273.14, which needs 2 bytes. The byte count settles it |
| `4402`, `4408` oil temperature | The cluster's oil temperature gauge |
| `5881` gear | Neutral or Park now; Stage 8 checks it moving |
| `586A` battery voltage | About 14V with the engine running |
| `4201` ambient pressure | About 1013 hPa at sea level, less with altitude |
| `580B` manifold pressure, `4205` boost | Below ambient pressure at idle |
| `4AB1` vehicle speed | 0 |
| `480B` pedal, `4600` throttle | Pedal about 0 at rest. Then press the pedal partway (engine running, in Park) and type `R 480B`, then `R 4600`, while holding it: pedal follows your foot, throttle opens. (One identifier each: several in one request waits for Stage 7) |

| Result | Decides |
|---|---|
| Which identifiers answer | What the profile can offer |
| Widths and scaling that check out | The profile's identifier table. Fix anything that doesn't check out before using it |

## Stage 5: one identifier per request, how fast

1. `RATE 200 22 48 07`: note the mean and max reply time, and the requests per second.
2. For comparison, `OBD`, `RATE 200 01 0C`, `RATE 200 01 0C 11 49`, then `ECU 12`.

| Result | Decides |
|---|---|
| 0x22 reply time | How many 0x22 requests fit in a 25 ms beat. The RaceCapture script saw 14–17 ms, which would be one per beat. Then RPM, throttle and pedal each every beat aren't possible one identifier at a time |
| Mode 0x01 against 0x22 | Which is faster on this car for the same RPM |

## Stage 6: Mode 0x01 and 0x22 in turn

The "won't do both" question. The probe never overlaps them: one request, its reply, then the next.

1. `MIX 100 1`: strict alternation, 100 of each.
2. `MIX 10 10`: blocks of 10 of each, 10 rounds.

| Result | Decides |
|---|---|
| Both all OK, times as in Stage 5 | One request at a time is fine. **A mixed profile works:** Mode 0x01 multi-PID for the fast channels, 0x22 for the rest |
| Fails only on the first after a switch | Switching costs a request. A mixed profile works if it switches rarely, for example 0x22 only every few beats |
| One side fails throughout | They can't be mixed even one at a time. **The profile is all 0x22**, so Stage 7 decides how fast it can be |

## Stage 7 (optional, but decides a lot): several identifiers per request

Optional because the profile can be built without it, but if Stage 6 rules out mixing, this decides how fast an all-0x22 profile can poll.

1. `MULTI`: 2, 3, 4… supported identifiers in one request, until the DME refuses one. Requests of 3 or more identifiers span two frames: the first multi-frame request and flow control on the car.
2. `RATE 200 22 48 07 48 0B 46 00` (RPM, pedal, throttle), if all three answered in `SCAN` and `MULTI` got to at least 3.

| Result | Decides |
|---|---|
| The most it took, and the reply time | Whether RPM, throttle and pedal fit in one request per beat |
| Refused at 2 (`NRC 13`) | One identifier per request only. Fast channels get fewer samples per second, or come from Mode 0x01 |

## Stage 8 (optional): a dynamic identifier

0x2C defines a temporary identifier in the DME made of several others, read with one request. DDID clears it afterwards.

1. `DDID`: defines `F300` from up to 8 supported identifiers, reads it, times 200 reads, clears it.
2. If the define is refused (`NRC 22`, `33` or `7F`): `SESSION 03`, `KEEP ON`, `DDID`, then `KEEP OFF`, `SESSION 01`.

| Result | Decides |
|---|---|
| Works in the default session, faster than `MULTI` | The profile can define one identifier per session and read only that |
| Only in session 03 | It works, but needs session handling and keep-alives |
| Refused | Not available; `MULTI` or single reads it is |

## Stage 9: the whole report

The record to bring back. `REPORT` runs Stages 4–8 again in one go (`PADS`, `SCAN`, `MULTI`, `RATE`, `DDID`, Mode 0x01 timing, `MIX`), in about a minute.

1. Engine idling. `REPORT`.
2. Keep everything from `==== REPORT ====` to `==== END ====`.

## Stage 10 (optional): driving

Needs a passenger at the laptop. Identifiers to watch while moving:

- [ ] `R 4807 4AB1 5881` (RPM, speed, gear) through the gears: gear numbers, and whether reverse and neutral have their own values.
- [ ] `R 4205 4201 580B` under load: boost above ambient pressure.
- [ ] `RATE 200 22 48 07` while driving, to compare reply times with idle.

## Stage 11 (optional): other ECUs

Gear and transmission temperature may be better from the transmission ECU, and brake pressure and steering angle from the stability control. The addresses below are from memory, **not checked**. `F190` is the standard UDS identifier for the VIN, a safe read that most ECUs answer.

- [ ] `ECU 18`, `RAW 22 F1 90`: the transmission ECU, if it's at `0x18`.
- [ ] `ECU 29`, `RAW 22 F1 90`: the stability control (DSC), if it's at `0x29`.
- [ ] `ECU 12` afterwards.

A VIN in reply means that address answers. What identifiers it offers is another list to find.

---

## Results: M2, 2026-12-03

Engine idling, warming up (coolant 51 → 75 °C over the session), in neutral. Four console logs, `m2-probe-1.log` to `-4.log`; the fourth holds the full `REPORT`. Each stage's result:

**Stage 0, at the desk:** passed. Listen-only with no bus, `can't transmit` while listen-only, `RAW 11 01` and `RAW 14 FF FF FF` refused before sending.

**Stage 1, listening:**

- **The OBD segment has nothing else that acknowledges frames.** Listening silently, the boot check heard about 2,300 frames in 500 ms from 1 ID, with 0 bus errors: one frame resent back to back because nobody acknowledged it.
- **The first build armed but silent, and that doesn't work here.** It kept the controller in normal mode behind a silent transceiver, so the controller counted a bit error on every frame for its own missing acknowledgement: 551,911 bus errors in 2 minutes, `REC 129` (error passive), `TEC 0`. Nothing reached the car. The probe now turns the transceiver on when it arms.
- **Acknowledged, the segment carries one frame:** `0x130`, `05 F0 FC FF FF`, every 100 ms. Probably the gateway's ignition (terminal) status. `TEC 0 REC 0`, no bus errors.
- This doesn't match the firmware's first session, which counted about 250 frames a second on this port ([car-test.md](car-test.md)). Not explained yet.

**Stage 2, Mode 0x01:** `RAW 01 0C` → `41 0C 0B E2`, 760 rpm, 3.0 ms. `RAW 01 05` → coolant 51 °C.

**Stage 3, the first 0x22 read: not on `0x6F1`.**

| Tried on `0x6F1` → `0x612`, extended addressing, DME `0x12` | Result |
|---|---|
| `R 4807` (`12 03 22 48 07 …`) | No reply in 250 ms, and none in 1000 ms |
| `TP` (`3E 00`) | No reply |
| `PADS` (`0xCC`, `0x55`, unpadded) | No reply with any |
| `SESSION 03` | No reply |
| `WATCH 3E 00`, `WATCH 22 48 07` (every frame, any ID, for 1 s) | Only `0x130`: nothing answered anywhere |

Every frame was acknowledged (`TEC 0`), so the gateway received them. It doesn't route `0x6F1` from the OBD port, at least in this state. The RaceCapture script's G29 did.

| Tried on `0x7DF` → `0x7E8`, normal addressing | Result |
|---|---|
| `R 4807` | `05 62 48 07 0B 4C`, 723 rpm, 11.3 ms |
| `ID 7E0 7E8`, then `R 4807` (physical request) | No reply, as the firmware found for Mode 0x01 |
| `PADS` | `0xCC` and `0x55` OK; **unpadded: no reply**. Frames must be 8 bytes |

No session change needed. The DME pads its replies with `0xAA`.

**Stage 4, identifiers: all 21 answer, and every width matches the page.** Values at idle:

| DID | What | Reading | Check |
|---|---|---|---|
| `4807` | Engine speed | 722–731 rpm | Matches Mode 0x01 (723–760 rpm) |
| `592A` | Engine speed, high resolution | 725.5–729 rpm | Agrees with `4807` |
| `4300` | Coolant | `A4` → 75.0 °C | **Matches Mode 0x01 exactly** (`41 05 73` → 75 °C, read just before). The 1-byte × 0.75 − 48 scaling is right; the BMW page's × 0.1 − 273.14 example isn't |
| `4402`, `4408` | Oil temperature | 54.75 / 54.8 °C | Two DIDs with different scaling agree. Not yet checked against the gauge |
| `586A` | Battery voltage | 14.99 V | Charging |
| `4201` | Ambient pressure | 1011.7 hPa | Plausible |
| `4205` | Boost pressure (actual) | 1011.2 hPa | About ambient at idle. Not yet seen under boost |
| `4AB0` | Boost setpoint | 1011.6 hPa | About ambient at idle |
| `580B` | Manifold pressure | 956–958 hPa | Close to ambient. Plausible for an N55 (Valvetronic, throttle mostly open), not yet seen under load |
| `5889` | Lambda | 0.999–1.007 | Idle |
| `59FA` | Ignition angle | 5.25–6.75° | Plausible idle |
| `58EF` | Rail pressure | 7.61 MPa | Plausible |
| `586F` | Oil pressure | 2,708–2,749 hPa | Plausible |
| `580F` | Intake air temperature | 12 °C | Plausible for the day |
| `5881` | Gear | 0 | Neutral. Not yet seen in gear |
| `4AB1` | Vehicle speed | 0 km/h | Stationary |
| `480B`, `4600` | Pedal, throttle | 0 %, 3.4 % | At rest. Not yet seen with the pedal pressed |
| `58B7` | Brake pressure | 0 hPa | Not checked |
| `4650` | "Transmission temperature" | `9D`, `A0` | **The same byte as coolant both times.** A copy of coolant or a model, not a transmission sensor |

**Stage 5, timing: about one request per 10 ms, whatever it is.**

| `RATE 200 …` | Reply min / mean / max | Requests per second |
|---|---|---|
| `22 48 07` | 7.7 / 10.0 / 11.6 ms | 100.0 |
| `22 48 07 48 0B` (2 DIDs, 2-frame reply) | 6.7 / 10.0 / 13.2 ms | 100.0 |
| `01 0C` | 8.0 / 10.0 / 12.0 ms | 100.0 |
| `01 0C 11 49` (3 PIDs, 2-frame reply) | 7.8 / 10.0 / 12.1 ms | 99.9 |

Every series came out at exactly 100 requests a second with a 10.0 ms mean, whatever the service, the number of identifiers or the number of frames. Single requests sent after a pause took 3–11 ms. It looks like the gateway or the DME takes one diagnostic request per 10 ms cycle. A 25 ms beat fits two requests.

**Stage 6, mixing: no problem.** `MIX 100 1` and `MIX 10 10`, both sides on `0x7DF`: Mode 0x01 and 0x22 all OK, first after a switch and the rest, 10.0 ms mean on both. The RaceCapture warning was about overlapping requests on `0x6F1`, which doesn't apply here.

**Stage 7, several DIDs per request: 2 at most.**

| Request | Result |
|---|---|
| 2 DIDs, 5 bytes (`4807 480B`) | OK, 9-byte reply in 2 frames. Flow control to `0x7E0` works |
| 3 DIDs, 7 bytes (`4807 480B 4600`) | No reply |
| 3 one-byte DIDs, 7 bytes (`5881 580F 4300`, a 10-byte reply) | No reply |

The reply length isn't the limit: a 10-byte reply failed where a 9-byte one worked. Either the DME takes 2 DIDs at most, or 7-byte requests are dropped. Silence rather than a refusal either way.

**Stage 8, dynamic identifier: not possible here.** The define needs a multi-frame request, and functional requests are single-frame only: `no reply` after the 1 s wait for flow control. Physical requests don't answer at all, so there's no other route. 0x2A (periodic identifiers) would need 0x2C too.

**Stages 10 and 11:** not run. Gear in gear, boost under load and pedal pressed are still to check; other ECUs can wait for a reason to want them.

### What it decides

| Question | Answer |
|---|---|
| How to reach the DME | 0x22 on `0x7DF` → `0x7E8`, normal addressing, frames padded to 8 bytes, default session. Flow control goes to `0x7E0` |
| Extended addressing, sessions, keep-alives | Not needed on the M2 |
| Mixed or all 0x22 | Mixed works: one address, one at a time, no switching cost |
| Throughput | About one request per 10 ms: two per 25 ms beat. Mode 0x01 up to 6 PIDs per request, 0x22 up to 2 DIDs |
| Dynamic or periodic identifiers | Not available through the OBD port |
| Identifier table | The page's widths and scaling are right for all 21 checked so far. Drop `4650` |

### Still to check

- [ ] Pedal and throttle with the pedal held: `R 480B 4807` parked, pedal partway down.
- [ ] Gear in each gear while driving: `R 5881 4807`, with a passenger.
- [ ] Boost and manifold pressure under load: `R 4205 4201`, `R 580B 4201`.
- [ ] Oil temperature against the gauge, once warm.
- [ ] Why the firmware counted about 250 frames a second on this port, when the probe hears only `0x130` at 10 Hz.
- [ ] Whether the 0x22 copies of the fast Mode 0x01 values (`4807` RPM, `480B` pedal, `4600` throttle) refresh faster than 5 Hz. See [the first drive](#first-drive-mode-0x01-values-refresh-at-about-5-hz).

## First drive: Mode 0x01 values refresh at about 5 Hz

A 14-minute drive on 2026-12-04 with the `bmw-f87` firmware (`0.1.0-5-g174d902-dirty`), from a Gnimu Monitor capture of the frames. Each beat (25 ms) polled RPM, throttle and pedal by Mode 0x01. Vehicle speed and boost were polled every fourth beat, and gear and oil pressure by 0x22 every 50 ms. Multi-PID polling stayed on the whole drive: the 0x22 values kept updating, and 0x22 polling stops if Mode 0x01 falls back.

**How often each value changed** in the frames, with the engine running:

| Value | Source | Polled every | Changed every (median) |
|---|---|---|---|
| RPM | Mode 0x01 `0C` | 25 ms | 209 ms |
| Accelerator pedal | Mode 0x01 `49` | 25 ms | 210 ms |
| Throttle | Mode 0x01 `11` | 25 ms | 210 ms |
| Vehicle speed | Mode 0x01 `0D` | 100 ms | 390 ms (shortest 10%: 180 ms) |
| Manifold pressure ("boost") | Mode 0x01 `0B` | 100 ms | 397 ms (shortest 10%: 188 ms) |
| Oil pressure | 0x22 `586F` | 50 ms | 59 ms |

The Mode 0x01 values are old, not just steady. Under full pedal in 2nd, RPM climbed in steps about 0.2 s apart: 3,961, 4,162, 4,488, 4,616, 4,865, 5,089. Each value the DME (or the gateway) gives over Mode 0x01 seems to be refreshed about 5 times a second, so polling it every 25 ms repeats each value about 8 times. Over 0x22, oil pressure changed nearly as often as it was polled, and gear showed each change within about 0.1 s.

So on the M2, faster RPM, pedal or throttle than 5 Hz can't come from Mode 0x01. Whether their 0x22 copies refresh faster is still to check. The other option is frames the car broadcasts.

---

## After the test

- [x] Bring back the log, and the Stage 9 report especially.
- [x] Note the Stage 3 framing, Stage 4 identifier fixes, Stage 6 mixing result, and Stage 7/8 throughput: [results](#results-m2-2026-12-03).
- [ ] Decide the profile's shape from those results: mixed or all 0x22, single, multi or dynamic identifiers, and session handling or none.
