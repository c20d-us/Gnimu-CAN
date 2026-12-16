# Architecture

This page describes how the Gnimu-OBD firmware is put together. Everything here is built, bench-tested and run in a car: the Santa Cruz on `obd2`, the M2 on `bmw-f87`. The [open questions](#open-questions) at the end still need answers.

Gnimu-OBD reads vehicle data from the car's CAN bus through the OBD-II port, by OBD-II PIDs and UDS identifiers, and streams it over BLE to a third-party app as a custom BLE sensor. It follows the shape of the [Gnimu](https://github.com/c20d-us/Gnimu) firmware: the same layers, fixed-rate scheduler, run-state machine, boot log, console and diagnostics.

The design goal is the same as Gnimu's: **consistency**. The receiving app gets a packet at a fixed rate no matter how fast or slow the car answers.

---

## Vehicle scope

Gnimu-OBD works on most cars with no per-vehicle setup, through standard OBD-II over CAN (ISO 15765-4) and Mode 0x01 PIDs using the `obd2` profile. A car with a [vehicle profile](#vehicle-profiles) of its own (so far the M2's `bmw-f87`), also gets manufacturer identifiers over UDS 0x22.

What "most cars" means here:

- **Covered:** cars that speak OBD-II over CAN. In the US that's every car from model year 2008, and many from 2003–2007.
- **Not covered:** older cars that use the pre-CAN OBD-II protocols (ISO 9141, KWP2000 on K-line, SAE J1850). This hardware has no transceiver for them.
- **Limits:** 11-bit IDs only, at 500 or 250 kbit/s. Cars that use the standard's 29-bit IDs aren't supported.
- **Per-car differences:** not every car supports every PID. The support check at ECU discovery drops polling for what the car doesn't supply, and says so in the log.

---

## Hardware

The first device built is the **12V CAN carrier (XIAO) v1.0** from [Gnimu-PCB](https://github.com/c20d-us/Gnimu-PCB/tree/main/boards/gnimu-can), connected to the car through the OBD-II helper board.

| Part | Role |
|---|---|
| Seeed XIAO ESP32C6 | MCU. Its TWAI controller is the CAN controller. |
| Adafruit CAN Pal | CAN transceiver, powered from the XIAO's 3V3. |
| Pololu D24V7F5 | 12V to 5V buck regulator, feeding the XIAO's 5V pin through a Schottky diode. |
| OBD-II helper | Breaks out CAN_H, CAN_L, GND and +12V (OBD pin 16) from the J1962 plug. |

| XIAO pin | GPIO | Net | Use |
|---|---|---|---|
| D0/A0 | 0 | `V12_SENSE` | Switched 12V through a ÷11 divider (100kΩ + 10kΩ). 14.8V reads as 1.35V. |
| D8 | 19 | `CAN_SILENT` | CAN Pal S pin. R1 on the PCB pulls it high, so the transceiver is listen-only until the firmware drives it low. |
| D9 | 20 | `CAN_TX` | TWAI TX |
| D10 | 18 | `CAN_RX` | TWAI RX |
| — | 15 | user LED | The XIAO's single yellow LED, active low. |

What follows from the hardware:

- **The device is powered whenever the car's battery is connected.** OBD pin 16 is unswitched. The carrier's switch (J3) can cut power by hand, but the firmware has no way to cut its own, and it doesn't sleep. **Whenever it isn't in use, switch it off with J3 or unplug it.** Left on, it stays fully awake and draws from the car's battery for as long as it's connected, and keeps asking the car for data (see [Power](#power)).
- **Listen-only is the hardware default.** A blank or crashed MCU can't put anything on the car's bus. The firmware drives `CAN_SILENT` low only once it has confirmed the bit rate, or for the single frame of a [gateway probe](#bring-up).
- **The firmware can see the vehicle's supply voltage.** That provides evidence of whether the engine is running (alternator charging, about 13.5–14.8V) or the car is parked (about 12.0–12.7V).
- **A USB console in the car needs a specific connection sequence.** The XIAO's 5V pin is the USB connector's VBUS line, so a device plugged into the OBD-II port with the switch on puts about 4.8V on it, and a USB-C host (such as a MacBook) won't attach to a VBUS that already has voltage present. To connect a laptop to a device plugged into the car's OBD-II port:
  1. Switch the device off with the carrier's power switch (J3).
  2. Plug the USB cable into the laptop and the device.
  3. Switch the device back on.

Plugging the laptop in before connecting the device to the OBD-II port works the same way. A USB-A port or hub on the laptop avoids the issue entirely. While both are connected, D2 keeps the laptop's 5V and the car's regulator apart.

The LiPo carrier has the same CAN section, with `VBAT_SENSE` (via ÷2 divider) on A0 instead. It would be a second hardware profile, as in Gnimu, with a battery power policy instead of the vehicle one. It's out of scope for v1 work, and may never get built.

A breadboard prototype runs the 12V carrier build unchanged. An adjustable bench supply stands in for the car's voltage, so the power logic sees real readings through the real divider (see [Bench rig](#bench-rig)).

---

## Layers

The same layers as Gnimu, plus `protocol/`, under `code/GnimuOBD/src/`, with the sketch and `Config.h` in `code/GnimuOBD/` as in Gnimu:

| Layer | What's in it |
|---|---|
| `core/` | Plain C++, host-tested: the scheduler, the run-state machine, the supply monitor, the bus search (listen windows, silence for gateway probes, starting over on a quiet bus), OBD discovery (every reply in P2, choosing the ECU, asking again), the gateway probe policy and probe sequence, the OBD-II request/reply codec, the Mode 0x01 decoders, the poller, the UDS 0x22 codec and DID poller, vehicle activity, the LED patterns, the report and status-line formatters, the event log, the BLE Console reply and Control's confirm rule, the BLE JSON documents, and the CAN controller's two halves (`CanIo.h`: `CanRx` listens, `CanTx` sends only the `TxFrame`s `ReadRequest.h` builds). |
| `platform/` | The board: clock, watchdog, reset reason, hardware ID, the TWAI controller and silent pin (`CanPort`, which `App` hands on as a `CanRx` and a `CanTx`), the supply ADC, the LED, the console port. ESP32-C6 only for now, but kept behind headers so `core/` stays testable. |
| `peripherals/` | The BLE transport: the Gnimu service on NimBLE, through the Arduino BLE library. |
| `protocol/` | The Gnimu protocol frame encoder and layout, the protocol repo's C++ reference, copied in. |
| `app/` | The job table, the state handling, the USB console, the BLE Console and Control (`BleConsole`), the diagnostics, and `ObdBus`: everything on the CAN bus (the 12V gate, the bus search, the gateway probe, listen-only or active, and `VehicleLink`'s discovery and two pollers with their log lines), working through `CanRx`, `CanTx` and a log port, so the host tests run it against car models as the firmware does. `App` turns what `ObdBus` reports (vehicle found, vehicle lost) into run-state changes. |
| `vehicles/` | The [vehicle profiles](#vehicle-profiles): `Profile.h`, the profile object and its checks; one header per profile; `Profiles.h`, every profile, all in every build. |

These Gnimu pieces carried over nearly unchanged, copied, not shared: `Scheduler`, `ConsoleEntry`, `Report`, `TextOut`, `StatusLine`, `DeviceId`, `BuildInfo`, `ResetReason`, `RateTracker`, `StatusLed`, and the build script's warnings-as-errors check.

---

## Data flow

```
CAN bus ──► can job ──────► OBD poller ──────────► emit job (frameMs) ────► BLE notify
            (drain RX,       (one request in         (Gnimu protocol frame)
             send requests)   flight; latest reply,
                              its time and counts)
supply ADC ──► power job ──────────────────────────►┘
```

Two clocks, one each ([The rates](#the-rates)):

- The **frames** (the `emit` job) go at the bound vehicle profile's rate, `frameMs`. Each is one packet with every field's latest value, if a client is subscribed. Nothing about polling moves them.
- The **tick** (the `poll` job) runs every `tickMs` of the bound vehicle profile, and plans that tick's requests on the one poll schedule, Mode 0x01 and the profile's 0x22 together, for the `can` job to send. Neither job waits on the bus.
- The **poller** runs whenever an ECU answers, whether or not an app is connected, so the latest values are already there when one subscribes. Replies are stored as they arrive.
- The poller keeps each channel's request, reply and timeout counts for console diagnostics.

### The rates

Gnimu-OBD has no GNSS, so under the protocol's [rate rule](https://github.com/c20d-us/Gnimu-protocol/blob/main/docs/frame.md#data-rate) it sends at a fixed rate of its own, and the app aligns its data to the app's GNSS source. (A device with GNSS sends one frame per GNSS solution instead.) Frames and requests each have their own clock:

- **Frames:** every `frameMs` of the bound [vehicle profile](#vehicle-profiles) (the `emit` job): 50 ms (20 Hz) for `obd2`, 40 ms (25 Hz) for `bmw-f87`. It's the bound profile's from boot, in any car, since the schema and Device info, read when an app connects, give it. Each frame has every field's latest value, valid while fresh. The header's device time is when it was sent.
- **Requests:** the tick, every `tickMs` of the bound profile (the `poll` job): 50 ms for `obd2`, 40 ms for `bmw-f87`, the same as their frames. Like `frameMs`, it's the bound profile's from boot, so a car that falls back to `obd2` under a `bmw-f87` binding is polled on a 40 ms tick. Each tick plans the requests for the channels whose turn it is, Mode 0x01 PIDs and 0x22 DIDs alike ([Polling](#polling)), and the `can` job sends them one at a time, each within a millisecond of the last reply, at most `maxRequestsPerTick(tickMs)` a tick, `kMaxObdRequestsPerSec` over the tick (5 on 50 ms, 4 on 40 ms).

The two run side by side, not in step. So a frame no longer carries exactly one new sample of each fast channel: a value's age in a frame ranges from about 0 to one of its periods, plus its reply time. On a car that refreshes its values more slowly than the tick (the M2 refreshes Mode 0x01 at 5 Hz), that's invisible; on one that refreshes faster, now and then a frame repeats a value or one is never sent. Frames don't carry their values' age.

- **A reply slower than a tick.** The frames go on regardless. A tick that comes before the last one's requests have all gone counts as late, and drops them (`late` and `dropped requests` in the D report); each channel in them skips a turn (`skipped turns`), and is carried into the next tick's requests, so an ECU slower than the tick halves the rates but starves no channel. The tick itself never moves.
- **One PID per request, and waiting for the vehicle.** The frames keep coming at the same rate; the fast channels are sampled one after another.

What limits the rates:

- **A tick's requests have to fit in it.** Replies of two CAN frames take about 19 ms on the Santa Cruz, and up to 26 ms; the M2 answers in about 10 ms. The busiest tick is 1 request on `obd2` and 4 on `bmw-f87`; in the M2 model about 1.4% of its ticks are late; in the M2 itself, two drives had none late.
- **The BLE connection.** One 115-byte frame is one notification. The phone checks for them every 15–30 ms and takes several per check. At 30 Hz no frame failed to send in any car run. A profile's `frameMs` is 20 ms (50 Hz) at the shortest.

How old a value is when the app records it: its age in the frame (above), the wait for the phone's next BLE check (15–30 ms), and the app's alignment to its GNSS. Running above the GNSS rate means every GNSS interval gets a new frame: the device's clock and the GNSS receiver's aren't synchronised, and at the same nominal rate they would drift past each other, now and then leaving an interval with no new frame.

The frames keep their rate fixed whatever happens upstream. That's the consistency goal.

---

## CAN and OBD-II

### Bring-up

1. **Controller check.** At boot, TWAI is started once in listen-only mode, with the transceiver still held silent by R1, and stopped again. A failure here is a hardware fault.
2. **12V supply.** CAN runs only with a 12V supply (6V or more at the divider). On USB alone, the device is on the bench or being flashed, not in a car: the console, BLE and the supply reading all work, but the CAN controller stays off, and the status line and D report say `no 12V`. When 12V arrives, bring-up starts. If it goes away again (switched off with a laptop still plugged in), CAN stops, what was found is forgotten, and the device goes back to WaitingForVehicle. So the switch works as on/off even with USB connected.
3. **Bit-rate check.** The firmware listens for traffic at 500 kbit/s, then 250 kbit/s, in windows of up to 2 s alternating between the two. The first clean frame at the rate it's listening at confirms that rate, so a live bus is found within milliseconds. Bus errors mean traffic at the other rate, so it switches early, after 200 ms. This step only listens and never transmits.
4. **Go active.** It restarts TWAI in normal mode at the confirmed rate and drives `CAN_SILENT` low.
5. **ECU discovery.** It sends Mode 0x01 PID `0x00` to the functional address `0x7DF` and, as ISO 15765-4 (4.2.2) specifies for a scan tool, collects **every** reply from `0x7E8`–`0x7EF` that arrives within P2 (50 ms). Most cars have more than one ECU that answers, typically the engine on `0x7E8` and the transmission on `0x7E9`, and which answers first varies, so taking only the first reply could pick an ECU with nothing to poll. Each reply is that ECU's support bitmap for PIDs `0x01`–`0x20`.
6. **Choosing the ECU.** The way python-OBD finds the engine: the ECU on `0x7E8` (ISO 15765-4 recommends `0x7E0`/`0x7E8` for the engine) if it supports any polled PID; otherwise, going down the polled PIDs in table order, the ECU supporting the first one, with the most PIDs supported in all. From then on, requests go to that ECU's physical address (response ID − 8, usually `0x7E0`), so only it answers. Polling then reads that ECU's later bitmaps (`0x20`, `0x40`, ...) for as long as each says the next exists. Any polled channel it doesn't list is dropped, and the log says so. The fake ECU's `SECOND` mode puts a transmission ECU ahead of the engine on the bench.

Discovery is OBD-only (`core/ObdDiscovery.h`). The bus search (`core/BusSearch.h`) only finds the bus, says when it's silent enough for a probe, and notices when it goes quiet; it knows nothing of ECUs. A future CAN tap build, which only listens and decodes broadcast frames, would share the bus search and `CanRx`, and leave out discovery, probes, polling and `CanTx`, so it has no way to transmit.

If no ECU answers discovery, or none that answers supports a polled PID, the device goes back to listening and asks again every 5 s, for as long as the bus has traffic. Plugging the device in or opening the door wakes many cars' buses well before the engine runs, and a car that has just switched off may keep chattering (the M2's does), so a start is found within about 5 s of the ECU answering, whenever it comes. A bus that chatters without ever answering OBD (modules awake in a parked car, or a car that answers only on 29-bit IDs) sees a request every 5 s for as long as the device is on; when it falls silent, the probe takes over.

When ECUs answer but none supports a polled PID, the device logs which answered, shows it in the D report (`OBD: answered: 0x7E9 - none supports the polled PIDs, asking again later`), and stays in WaitingForVehicle, asking again on that backoff rather than polling. Polling would find nothing to ask for, declare the vehicle lost after 2 s and rediscover it, over and over.

Either way, **once the bus goes quiet**, no frames for 10 s, the device takes it that the car has switched off and starts over: the bit-rate check, then probes and discovery.

If step 3 hears nothing, there are two possible reasons: the car is off, or the OBD port is behind a gateway that stays silent until a scan tool asks for something. Gatewayed ports are common from roughly the late 2010s on, the BMW F-series included. Nothing on a silent port tells the two apart, so the device asks:

- **With the bus silent at both rates** (a whole listen window at each, with no frame and no bus error), the car may be on behind a gateway, so the device makes a **gateway probe**. Silence at both rates means a live bus at the other bit rate is always found first, so a probe never goes onto a bus running at the other rate.
  1. It drives `CAN_SILENT` low and starts TWAI in normal mode at the probe rate, 500 kbit/s (set in `Config.h`). Nearly every gatewayed car uses that rate.
  2. It sends one Mode 0x01 PID `0x00` request to `0x7DF` as a **single-shot** frame. The controller doesn't retransmit it, so a wrong rate produces at most one bad frame.
  3. A valid reply within 1 s confirms the rate, and bring-up continues at step 4. That's longer than the 50 ms ISO 15765-4 allows an ECU: a gateway passing the request on may answer later, and waiting costs nothing.
  4. Otherwise it stops TWAI, releases `CAN_SILENT`, logs the result ("no acknowledgement", "acknowledged, no reply" or "controller error"), and keeps listening in WaitingForVehicle.
  5. It probes again every 5 s, counted from when each probe was sent, for as long as the bus stays silent. There's no cap, so a car started at any time is found: a parked car that never answers sees one frame every 5 s for as long as the device is on, which is one more reason to switch it off when it isn't in use.
- **Having heard the bus earlier doesn't rule a probe out.** Some gatewayed ports carry traffic only for a few seconds after a diagnostic request, then fall silent until asked again (the Santa Cruz does). Silence at both rates is the only condition, since it's what keeps a probe off a live bus at the other rate.

Neither the probe nor discovery waits inside a job. Each sends its request and returns. Later `can` runs, every millisecond, check whether the controller has reported the frame sent, take the replies as they arrive, or give up at the timeout. Until the step finishes, the rate check and probe policy stay paused. Waiting inside the job would hold BLE, the LED and the console for the whole timeout.

### Polling

- **One request in flight.** The poller sends a request and waits for its reply or for the 50 ms timeout (the ISO 15765-4 P2 limit) before sending the next. It never blocks: the `can` job runs every millisecond, takes any reply, and sends the next request when it's due, up to the request cap below.
- **One schedule, several PIDs per request.** SAE J1979 lets one Mode 0x01 request over CAN ask for up to six PIDs, and a round trip costs about the same whether it carries one or six. Once every channel's support is known and the ECU has answered, polling runs on one schedule, a tick every `tickMs` of the bound profile (see [The rates](#the-rates)), with Mode 0x01 PIDs and a profile's 0x22 DIDs alike on it. Each channel is due every *n*th tick, *n* being its `every` (in `kObdPolls` for a PID, in the profile for a DID). When the schedule starts, each channel is given the starting tick that keeps the busiest tick's requests fewest (`core/PollSchedule.h`). A tick's PIDs go in one request (another past `kObdMaxPidsPerRequest`), its DIDs as many to a request as the profile's ECU takes, slowest channel first, so a slow channel is never the one a full tick drops (`core/PollTicks.h`). The log lists the schedule once per session. The build checks each profile's busiest tick against the request cap's share of its tick, and refuses a schedule that doesn't repeat within 1,000 ticks, which it couldn't check. Every channel is due at the first tick, so the first values come at once, and rates are exact while the car answers within a tick.
- **Replies of several frames.** A reply to several PIDs is 0x41, then each PID the ECU supports followed by its data, in any order. Past seven bytes it spans several CAN frames (ISO 15765-2): a first frame, then consecutive frames once the device sends flow control. The flow control goes to the ECU's physical address, as ISO 15765-4 requires, even when requests go to everyone, and asks for the rest with no gaps and no further flow control. The `can` job sends it within about a millisecond of the first frame. The reply is split strictly against what was asked: each PID must be one asked for and not repeated, and the data lengths (each PID's length from SAE J1979, in `core/Obd2Pids.h`) must add up exactly. A frame out of sequence, or anything that doesn't split exactly, loses the whole reply, so a malformed reply can never put a wrong value in a channel.
- **A PID left out of a reply.** An ECU leaves out a PID it can't answer. That counts as a timeout for that channel only, and after 3 in a row the D report marks it `NOT ANSWERING`. It keeps its turns: leaving it in a request costs a byte, not a round trip.
- **Flow control a gateway drops.** A gateway might drop flow control sent to the ECU's physical address. The ECU's first frame then arrives and nothing follows, which the poller tells apart from a reply that never comes: it counts against multi-PID polling straight away, with the reason `nothing after flow control`. The M2's gateway, which passes only functional requests, does pass flow control to `0x7E0`.
- **Falling back to one PID per request.** A multi-PID request that times out, a reply that doesn't parse, or "not supported" to the request counts against multi-PID polling, not against its channels; a good reply starts the count over. A car switching off fails the same way (the Santa Cruz stops answering multi-PID requests a couple of seconds before single ones), so after 3 failures in a row the poller asks for RPM alone. No answer: the car has gone quiet, and the vehicle-lost rule below takes over. An answer with the engine running (400 rpm or more): the ECU doesn't take multi-PID requests, so the poller asks for one PID per request for the rest of the session, and the log and D report say why. An answer with the engine stopped: most likely a shutdown, so it keeps multi-PID requests and logs `multi-PID requests failed with the engine stopped (0 rpm) - keeping them`. Each session starts with multi-PID requests again. `kObdMaxPidsPerRequest = 1` in `Config.h` asks for one PID per request from the start.
- **A request cap.** Whatever the channel periods add up to, requests go no faster than `kMaxObdRequestsPerSec` (100 a second, in `Config.h`), so the car's diagnostic bus never sees more: on the schedule, at most its share of a tick (`maxRequestsPerTick(tickMs)`, 5 on a 50 ms tick, 4 on 40 ms); before it, while the support bitmaps are read, at least 9 ms apart.
- **Replies only from the polled ECU, exactly as asked.** A reply counts only if it comes from that ECU's response ID. Every reply, to one PID or several, a support bitmap included, goes through the same receiver and the same strict split: the PIDs asked for, each with exactly its SAE J1979 length. To one PID, anything else (a late reply to an earlier request, or one too short) is ignored, and the request waits on for its reply.
- **Direct requests, or ask everyone.** Requests go to the chosen ECU's physical address (`0x7E0` for `0x7E8`). Some gateways pass only functional requests (`0x7DF`) from the OBD port (the M2's does), so if the first 3 requests of a session all time out, polling asks everyone instead, still taking replies only from the chosen ECU. The switch is logged and remembered for the rest of the boot, and the D report shows `requests to 0x7DF, everyone`. Asking everyone means other ECUs that support a PID may answer too; those replies are ignored, and the request cap bounds the traffic.
- **Negative responses.** To a single-PID request, "not supported" (`0x11`, `0x12`, `0x31`) drops the channel for the session. "Response pending" (`0x78`) restarts the wait. Anything else, such as "busy", settles the request without counting a timeout, and the channel is asked again on its next turn. To a multi-PID request, "not supported" is about the request, so it counts against multi-PID polling instead.
- **Channels that stop answering.** One PID per request, after 3 timeouts in a row, a channel is asked only every 5 s, on the schedule and before it, so it doesn't take the other channels' share of the ECU's replies. It returns to its own rate when it answers. The D report marks it `NOT ANSWERING`.
- **A slow ECU.** One that answers later than the 50 ms timeout still gets polled: a late reply that arrives while the same PID is in flight is taken as its answer. Its channels get well under their rates, and the D report counts the timeouts and late ticks. ISO 15765-4 requires 50 ms, so this shouldn't happen on a real car.
- **Reply times.** The D report gives each channel's average and longest time from request to reply. They're measured in `can` job steps, so they read to about a millisecond. In a multi-PID request every channel gets the request's reply time.
- **Vehicle lost.** No reply from the ECU for 2 seconds: the device logs it, goes back to listening, and returns to WaitingForVehicle. If the port then falls silent, probes start again as soon as it has been silent at both rates.
- **One PID per request, throughput is shared.** A car typically answers 20–60 single-PID requests per second, and every polled PID takes a share of that. Each channel's period is then a target: the default table asks for about 85 requests a second this way on `obd2`'s 50 ms tick, within the cap (100), but more than many cars answer. A tick's requests go slowest channel first, and one whose requests haven't all gone by the next tick drops the rest, carrying them into the next: the slower channels keep their rates and the fast ones (RPM, throttle, pedal) share what's left, and the D report counts the late ticks. After the fall back every PID is asked again at once. The status line shows the rate each one actually gets.
- **Bus-off.** Not handled on its own: a controller that goes bus-off stops getting replies, so after 2 s the vehicle-lost path restarts it in listen-only mode.

### Channels

Which channels are polled, and how often, is the `kObdPolls` table in `Config.h`: one line per channel, naming the frame field it fills and how often it's asked for, in ticks: 1 is every tick, 2 every second, 0 turns it off. The table is tuned for `obd2`'s 50 ms tick; another profile's tick scales every channel's rate with it (on `bmw-f87`'s 40 ms, 1 s becomes 800 ms), and the startup log gives each channel's period in milliseconds. Order matters: discovery prefers the ECU supporting the first channels, and the status line shows the first four polled. Each channel already has its field in the [Gnimu protocol frame](https://github.com/c20d-us/Gnimu-protocol/blob/main/docs/frame.md), so adding one never changes the frame.

How each PID decodes is fixed by SAE J1979 and lives in `core/Obd2Pids.h`, not in the configuration: value = raw × scale + offset, from one data byte or two, minus a second PID's value for a difference such as boost. A field can also have a second-choice PID, asked for when the car's support bitmaps don't list its own but do list that one: some engines (the Santa Cruz's, for one) report coolant only as `0x67`. The D report and log then name the PID asked for (`PID 67 Coolant`). A host test checks the decoders against example replies, and `tests/check_obd_spec.py` checks their PIDs against the frame spec's Mode 0x01 PID column.

| Channel | PID | Decode | Frame field | Default |
|---|---|---|---|---|
| RPM | `0x0C` | (256A + B) / 4 | Engine speed | Every tick (50 ms) |
| Throttle position | `0x11` | A × 100 / 255 % | Throttle position | Every tick (50 ms) |
| Accelerator pedal | `0x49` | A × 100 / 255 % | Accelerator pedal position | Every tick (50 ms) |
| Vehicle speed | `0x0D` | A km/h | Vehicle speed | 2 ticks (100 ms) |
| Coolant temperature | `0x05`, else `0x67` | A − 40 °C; from `0x67`, B − 40 °C (A says which sensors exist) | Coolant temperature | 20 ticks (1 s) |
| Intake air temperature | `0x0F` | A − 40 °C | Intake air temperature | 20 ticks (1 s) |
| Oil temperature | `0x5C` | A − 40 °C | Oil temperature | 20 ticks (1 s) |
| Charge air cooler temperature | `0x77` | B − 40 °C (A says which sensors exist) | Charge air cooler temperature | 20 ticks (1 s) |
| Ambient air temperature | `0x46` | A − 40 °C | Ambient air temperature | 100 ticks (5 s) |
| Fuel level | `0x2F` | A × 100 / 255 % | Fuel level | 100 ticks (5 s) |
| Boost | `0x0B` minus `0x33` | manifold absolute pressure A kPa, minus barometric pressure A kPa | Boost | 2 ticks (100 ms) |
| Supply voltage | ADC, divider × 11 | — | Supply voltage | Always, from the ADC, not the bus |

**Boost** is the difference of two PIDs. Manifold absolute pressure (`0x0B`) is polled at boost's period, and barometric pressure (`0x33`) as a helper every 5 s (`kHelperPeriodMs`, in ticks `helperEvery(tickMs)`), with no frame field of its own; it shows in the D report as `Barometric`. Boost is fresh only while both are, and reads negative under vacuum. `0x0B` tops out at 255 kPa absolute, about 1.5 bar of boost at sea level.

**Support.** The PID `0x00` reply covers PIDs `0x01`–`0x20`. Before polling, the poller reads every later support bitmap the ECU has (`0x20`, `0x40`, … `0xE0`), each only when the one before says it exists: they settle the channels above `0x20`, and show what else the car offers. That's at most seven requests, a few tens of milliseconds, at the start of each session. A channel the ECU doesn't list isn't polled, and the log says so once support is known. The log also gives the bitmaps themselves, once a boot, so it shows everything a car offers in Mode 0x01, not just the channels polled: each answering ECU's PID `0x00` bitmap from discovery, then the chosen ECU's later ones as the poller reads them, each in hex with the PIDs it lists (`OBD: 0x7E9 PIDs 01-20 (98180001): 01 04 05 0C 0D 20`). Only the chosen ECU's later bitmaps are read.

**Fresh values.** A channel's value goes into the frame only while it's at most three of its periods old, and never less than 1 second, so a 1 Hz temperature doesn't flicker out between polls. The schema's vehicle fill mask lists the enabled channels' fields; a field the car isn't providing at the moment is sent as 0.

### Vehicle profiles

Everything vehicle-specific sits behind a **vehicle profile**. Every profile is in every build; the device runs the one bound to the car it's in, and the generic `obd2` in any other (below, What's built). A profile gives the car's ECU and how to address it, its changes to the Mode 0x01 table, the UDS 0x22 identifiers (DIDs) to read and how to decode them, and its frame and poll rates. The scheduler, pollers, BLE frame, power handling, console and states are the same for every profile: a channel is a channel, wherever it came from. Requests use normal 11-bit addressing, with ISO-TP multi-frame replies and flow control; extended addressing and diagnostic sessions with tester-present keep-alives aren't built, since the M2 doesn't need them.

**The M2 (F87, N55 DME), as measured with `tools/uds_probe`:**

- **The DME answers 0x22 on the OBD functional address,** `0x7DF` → `0x7E8`, the same path Mode 0x01 uses: normal addressing, frames padded to 8 bytes, the default session. Flow control for a multi-frame reply goes to `0x7E0`. BMW's own `0x6F1` with extended addressing gets no reply through the OBD port, and neither do physical requests to `0x7E0`.
- **About one request per 10 ms,** Mode 0x01 or 0x22, one identifier or several: four requests fit a 40 ms tick, now and then.
- **At most 2 identifiers per 0x22 request** (Mode 0x01 takes up to 6 PIDs). Functional requests are single-frame only, so 0x2C dynamic identifiers, and 0x2A periodic ones with them, aren't available.
- **Mode 0x01 and 0x22 mix freely,** one request at a time, with no cost for switching.
- **All 21 candidate identifiers** from the [N55 list](https://thesecretingredient.neocities.org/bmw/dme/n55/) answer, with the list's widths and scaling. RPM, coolant and battery voltage check out, and two oil temperature identifiers agree; `4650`, listed as transmission temperature, only repeats coolant. Boost checked out on a drive; throttle is still in question (below).

So the M2 profile needs no new addressing scheme: it adds 0x22 requests of up to 2 identifiers, on the same schedule as Mode 0x01 (below).

The `obd2` profile also stays useful on these cars: Mode 0x01 PIDs answer on the M2, so the generic build works there without its own profile.

**What's built.** Two profiles, `obd2` and `bmw-f87`, each a `constexpr Profile` in a header in `src/vehicles/` (`Profile.h` defines it; `Profiles.h` lists them all). Every profile is in every build, and the device chooses at run time:

- **The profile object.** A plain aggregate whose defaults are `obd2`; a profile names only the fields it changes (`{.name = "bmw-f87", .makers = ..., .ecu = ..., .dids = ...}`), so a setting added later gets a default and no profile changes. Facts go in profiles; behaviour stays in the shared code, which finds out what each car does at run time (asking everyone, second-choice PIDs, the multi-PID fall back, a DID asked for alone before it joins). A profile may hint, as `bmw-f87`'s ECU entry does by saying its DME answers only requests to everyone, but a hint is never the only way the code copes.
- **What a profile says.** Its name; the **maker codes** (VIN positions 1–3) it may be bound to (`WBS`, BMW M GmbH, for `bmw-f87`; none for `obd2`, which is never bound); its **ECU entry** (a physical request ID, or 0 for the ECU Mode 0x01 polls; the functional hint; DIDs per request; addressing, of which only normal 11-bit is built); **changes to Mode 0x01** against `Config.h`'s `kObdPolls` (`remove`, `every`, `add`), so a profile never copies the table and improvements to it reach every profile; its 0x22 **DIDs**, each with the frame field it fills and its decoding (big-endian, signed or not, scale and offset; or a **value map** of raw values to values, such as reverse to −1; or a **function** where neither says it), and optionally a helper PID **subtracted** from it (barometric pressure, for gauge oil pressure), polled every 5 s while the DID is, and its period on the schedule, `every`, in ticks (1 by default).
- **Checked when the firmware compiles** (`Profiles.h`), every profile: `obd2` first, with no makers or DIDs; names of lower-case letters, digits and hyphens, at most 15 characters, each once; maker codes of three characters; an ECU entry that's built; each Mode 0x01 change naming a field once, one in the table (remove, every) or not (add); each DID once, 1–4 bytes, its field once and not also polled over Mode 0x01, anything subtracted a helper PID; each DID's `every` 1 or more; 1–3 DIDs per request in the ECU entry; and (in `SystemConfig.h`) the busiest tick of its schedule, Mode 0x01 and 0x22 together, within `maxRequestsPerTick(tickMs)`, and a schedule that repeats within 1,000 ticks. The pollers are sized for the largest profile.
- **The VIN.** Once discovery has chosen an ECU, `VehicleLink` asks for the VIN (Mode 0x09 PID 02) of everyone (`0x7DF`, which gateways pass), takes only the chosen ECU's reply, sends flow control to its physical ID, and waits 300 ms (`kVinReplyMs`) for it, asking again up to 3 times in all (`kVinAttempts`), so one lost reply doesn't cost a bound car its profile for the drive. The log gives it (`OBD: VIN WBS...`, or `OBD: no VIN from 0x7E8 (asked 3 times)`), and the D report has it with the session's profile.
- **Choosing the session's profile** (`core/Vin.h`): the bound profile only on an exact VIN match; `obd2` otherwise: unbound, no VIN, or another car's (`Vehicle profile: obd2 (VIN differs, bound to bmw-f87)`). Each vehicle session chooses again, and the pollers take that profile's tables. A car that gives no VIN always runs `obd2`, since it can't be told from any other.
- **Binding: the `PROFILE` command.** `PROFILE` alone shows the binding, and this car's VIN and profile. `PROFILE <name>` (over USB, or [BLE Control](gnimu-protocol.md#control) from a bonded phone, since it changes the device; sent twice within 10 s either way) binds a profile to the car connected now: one must have been found and given a VIN, and the VIN's maker code must be one the profile lists (`PROFILE: bmw-f87 is for VINs starting WBS; this car's is 1G1... - not bound`). `PROFILE obd2` clears the binding. The binding is saved in flash (`platform/ProfileStore`, NVS), survives a flash, and the device restarts once it's saved, so Device info, the schema and polling all follow it from boot. The boot log says which (`Profile: bmw-f87, bound to VIN WBS...; obd2 in any other car`), as does `V`.
- **What follows the binding, from boot:** Device info's `vehicle`, `pids` and `dids`, the `V` lines with its DIDs by period, and the schema's vehicle fill mask and the `P` table, which cover the bound profile and `obd2` together, since either may run.
- **Reads only.** Every request the firmware can build goes through `core/ReadRequest.h`'s `readOnlyRequest<Service>`, whose service must be 0x01, 0x09, 0x21 or 0x22, checked when it compiles (`tests/run.sh` checks that a write doesn't). The send paths (`CanTx`) take only a `TxFrame`, which only that and the ISO-TP flow control builder make, so a frame put together elsewhere can't be sent by mistake (`tests/run.sh` checks that too).


`bmw-f87` reads RPM (`4807`), pedal (`480B`), throttle (`4600`) and boost (`4205`) over 0x22 instead of Mode 0x01, which it doesn't poll for them: the DME refreshes them at 50–100 Hz there, against 5 Hz over Mode 0x01. With gear (`5881`) and oil pressure (`586F`), that's six DIDs: RPM, pedal, throttle and boost every 40 ms tick, gear and oil pressure every second (80 ms), as many to a request as the DME takes (`didsPerRequest`, 2). Speed over Mode 0x01 drops to every 5 ticks (200 ms) to make room. Gear maps 7 to −1 for reverse; boost and oil pressure, both absolute, have barometric pressure (PID `0x33`, every 5 s) subtracted. Engine speed for the device's own use (vehicle activity, the multi-PID fall back's check) comes from whichever source fills it, here `4807`. Mode 0x01 keeps the slower channels, so a tick carries two or three 0x22 requests and at most one Mode 0x01 request: 4 at the busiest. Brake pressure (`58B7`) waits for its scaling to be checked. What `4600` measures is still open: it read 50–69% at full pedal.

`core/Uds.h` builds 0x22 requests, splits replies (an ECU may leave a DID out, but not reorder them), and decodes DIDs (big-endian, signed or not, times a scale plus an offset). `core/DidPoller.h` sends the DIDs the schedule says, one request in flight shared with Mode 0x01:

- **On the schedule, with Mode 0x01.** Each tick's requests go one at a time, Mode 0x01 or 0x22, slowest channel first. A 0x22 request is never abandoned at a tick: the ECU might still be working on it, and a new request could be dropped, or leave its reply's first frame waiting for flow control. So a reply that runs past the tick holds the rest of the tick's requests until it's in (they're dropped if the next tick comes first), and one unanswered for 50 ms **times out** (`kObdReplyTimeoutMs`, as for Mode 0x01).
- **A DID joins the rotation only once it has answered alone.** One that hasn't is asked for alone, after the tick's other requests if there's room: at once when the session starts, then every 5 s (`kSilentRetryMs`) until it answers, while the schedule runs with the DIDs that have. A DID the ECU refuses ("not supported") is dropped for the session. One asked for alone in the rotation (the only one due, or after the fall back) that goes unanswered 3 times in a row (`kDidSilentAfter`) leaves it, and is asked for alone every 5 s again. So a DID that wasn't answering when the car woke up still joins once it does, and one that stops answering costs a request every 5 s, not one every turn.
- **Falling back to one DID per request.** A request for several DIDs that times out, is malformed or refused counts against asking for several at once, since each DID answered alone. After 3 in a row (`kDidFallBackAfter`), the DIDs go one per request for the rest of the session.
- **Its own failures.** A DID left out of a reply to several is a miss for that DID; 3 in a row mark it silent, still asked for: it costs nothing, as the other DID in the request is asked for anyway. Nothing on the 0x22 side touches Mode 0x01's rules (asking everyone, its own fall back).
- **Mode 0x01's route.** Requests go wherever Mode 0x01 sends (`0x7DF` on the M2), replies come from the ECU's response ID, and flow control goes to its physical request ID.

**In the firmware.** `VehicleLink` (`src/app/VehicleLink.h`), which `ObdBus` calls, runs the two pollers on the one schedule:

- **When.** The schedule, and 0x22 polling with it, starts at the first tick once the ECU has answered and every channel's support is known. 0x22 polling carries on if Mode 0x01 falls back to one PID per request, and stops when the car is lost.
- **One request in flight.** The tick's requests go one at a time, each only while neither poller has one in flight, so the ECU never has two at once.
- **Keeping the replies apart.** While a 0x22 request is in flight, every frame from the ECU goes to the DID poller: Mode 0x01 has nothing in flight then, and a reply's consecutive frames carry nothing to tell whose they are. A 0x22 reply (`62 ...` or `7F 22 ...`) goes to the DID poller at any time, so one that comes after its request timed out never counts against Mode 0x01.
- **Vehicle lost.** No reply of either kind for 2 seconds.
- **The frame.** A DID's value goes into its field while fresh, by the same rule as the Mode 0x01 channels: three of its periods, never less than 1 s. The schema's vehicle fill mask and the `P` table include the profile's scheduled DIDs, and Device info lists them (`dids`).
- **Logs and reports.** The log gives the schedule when it starts (`Polling: a tick every 40 ms, the busiest with 4 requests`, then `Polling: every 40 ms: DID 4807 RPM, ...`, a line per period), when 0x22 polling starts, each DID joining or leaving the rotation (`UDS: DID 5881 Gear answered - polling`, `... unanswered - asking for it alone every 5 s`, `... refused by the ECU - not polled`), and the fall back. The boot log's `Config:` lines give the tick and the bound profile's DIDs by period (`bmw-f87's 0x22 DIDs every 40 ms: 4807, 480B, 4600, 4205`, then `every 80 ms: 5881, 586F`). The D report gives the ticks (`Polling: a tick every 40 ms, busiest 4 requests`, then ticks, late and dropped requests), the 0x22 requests, replies, timeouts, malformed and refused, then a line or two per DID, like the Mode 0x01 channels (`UDS: 586F Oil press: 173.0 kPa, every 80 ms, ...`), with `skipped turns` for any channel whose tick ended before its request went. The status line still shows only the first four Mode 0x01 channels: with `bmw-f87`, speed and the temperatures, not RPM.

A host test runs both pollers on the schedule against a fake DME that fails the test if it's ever sent a request while still answering one. With the M2's model (Mode 0x01 replies of 8 to 12 ms, a fifth of them up to 22 ms, 0x22 replies of 10 ms), on `bmw-f87`'s 40 ms tick (25 Hz): about 62 0x22 requests a second, the busiest tick 4 requests, about 1.4% of ticks late (each dropping one request), at most 70 requests in any second. In the M2 itself, two drives and a 28-minute sit had no late ticks or dropped requests: 0x22 replies averaged 9 ms (at most 20), Mode 0x01 5–6 ms.

---

## BLE

The device advertises as `Gnimu-OBD` followed by the 10-digit device ID, the same scheme as Gnimu, with the service UUID in the advertising data so AutoXDL's scan finds it. It sends only the 115-byte [Gnimu protocol frame](https://github.com/c20d-us/Gnimu-protocol/blob/main/docs/frame.md), the layout shared by the whole Gnimu family, every `frameMs` ([The rates](#the-rates), 20 Hz on `obd2`, 25 Hz on `bmw-f87`) while a client is subscribed, to one client at a time. It fills the header, the vehicle fields it polls and the supply voltage, and sends the GNSS and IMU blocks as zeros. The encoder is the protocol repo's C++ reference, copied unchanged into `src/core/vendor/gnimu_frame/`, whose README names the upstream commit. The UUIDs, the fields it fills and the AutoXDL setup are in [gnimu-protocol.md](gnimu-protocol.md).

The console's `P` command prints the protocol setup (service, notify characteristic, packet length, and each filled field's type, offset and scale), so setting up an app means copying it from the console.

---

## Run states

| State | Meaning | Jobs running |
|---|---|---|
| **Starting** | Boot: supply reading, CAN bring-up, BLE start. | None yet |
| **WaitingForVehicle** | Hardware is fine, but no ECU is answering yet: the bus is silent, or discovery is under way or being retried. | All |
| **Polling** | An ECU answers, and the vehicle fields are being polled. Streams when a client is subscribed. | All |
| **Fault** | The CAN controller or BLE failed to start. Doesn't retry; `R` restarts. | `power`, `led`, `console` |

| From | Event | To |
|---|---|---|
| Starting | Hardware failed | Fault |
| Starting | Hardware fine | WaitingForVehicle |
| WaitingForVehicle | ECU found | Polling |
| Polling | No replies for 2 s | WaitingForVehicle |

Starting always goes through WaitingForVehicle, even when traffic is heard at boot: discovery runs in the `can` job, so the device is waiting until the ECU answers, a few milliseconds later.

The state is called Polling, not Running, because it's about whether the device can talk to the car, not whether the engine runs: an ECU answers with the ignition on and the engine off too. Whether the engine runs is the separate [vehicle activity](#vehicle-activity). The frame header's state code for it stays "running" (2), since that code describes the device.

Unlike Gnimu, Polling and WaitingForVehicle move back and forth without a restart. A car switching off and on again is normal operation, not a failure. There's no sleep state: the device runs until it's switched off or unplugged.

While waiting, a subscribed client still gets a packet every `frameMs`, so the app's connection stays up. The vehicle fields read 0, the header's state says waiting, and the supply voltage stays live.

---

## Power

> **Switch the device off with its switch (J3), or unplug it, whenever it isn't in use.** OBD pin 16 is powered even with the car off, and the firmware has no sleep and no low-voltage cutoff: switched on, the device stays fully awake, drawing from the car's battery, for as long as it's connected. On a parked car it also keeps asking: a gateway probe every 5 s on a silent bus, or an ECU request every 5 s on a bus that chatters. Left on in a parked car, it can flatten the battery and may keep the car's own network from going to sleep.

The supply is still watched, every 100 ms in every state:

- **For the frame:** the supply voltage is a frame field, live in every state.
- **For CAN:** below 6V the regulator can't run the XIAO, so the device must be on USB with no 12V connected. CAN stays off then, so a bench session or a flash never touches a car's bus, and the D report says `CAN: off - no 12V supply (USB alone)`.
- **For the vehicle activity** below.

### Vehicle activity

Separate from the run state (can the device talk to the car?), the device keeps track of what the car is doing, from the best signal it has:

| Signal available | Activity |
|---|---|
| **RPM, fresh** (answered within the last second) | **Engine running** at 400 RPM or more, past cranking speed. **Ignition on** below that: an ECU answers, but the engine isn't turning. |
| **No fresh RPM** (bus silent, or no ECU) | **Engine running** with the supply at 13.2V or more for 3 s. **Parked** below that. |
| Neither (no supply reading yet) | **Unknown** |

The console logs each change as `Vehicle: …`, and the status line and `D` report show it, which gives an event log an easy timeline of a start and a switch-off. RPM overrides the supply voltage whenever it's fresh. That matters on cars with intelligent alternator control, whose supply can sit at 12.4–12.8V with the engine running: voltage alone would call that parked. And the M2's supply stays above 13.2V for 15–20 s after a switch-off, so voltage alone calls it running a little longer than it is. Nothing acts on the activity: it's for reading.

---

## Scheduler jobs

| Job | Every | Work |
|---|---|---|
| `can` | 1 ms | Drains TWAI RX. Waiting: checks the bit rate, makes gateway probes, runs ECU discovery. Polling: matches replies, times out the request in flight, sends the next, and notices the car going quiet. |
| `poll` | The bound profile's `tickMs` (50 ms, `bmw-f87` 40 ms), with `can` | The poll schedule's tick: plans the tick's Mode 0x01 and 0x22 requests, which `can` sends. |
| `emit` | The bound profile's `frameMs` (50 ms, `bmw-f87` 40 ms) | Encodes a Gnimu protocol frame from the latest values and notifies, if a client is subscribed. |
| `power` | 100 ms | Reads the supply ADC, filters it, and logs supply and vehicle-activity changes. |
| `ble` | 10 ms | BLE housekeeping. |
| `led` | 25 ms | Status LED. |
| `console` | 10 ms | Commands and the status line. |

Table order is priority, as in Gnimu: draining the bus comes first.

---

## Console and diagnostics

Same port, baud and commands as Gnimu: `D` report, `C` clear counters (every counter in the `D` report: the job table, loop count, CAN, OBD and BLE counts, and console bytes dropped; the CAN controller's TEC and REC are its own error state and stay), `V` version and config, `L` status line, a number *n* for that many status lines (`0` stops them), `R` restart. Plus `P`, which prints the BLE protocol setup, `E`, which prints the event log (`E n` for the last *n* events), `S`, which shows the BLE bond status, and `PROFILE`, which shows the [vehicle profile](#vehicle-profiles) binding (`PROFILE <name>` binds one to this car). Commands may be typed in lower case. `B` opens the BLE bonding window and `U` forgets every bond, or over Control every bond but the sender's (see [Control](gnimu-protocol.md#control)). `U` and `PROFILE <name>` take two presses, on USB as over Control: the first logs what the second will do, the same command again within 10 s goes ahead, and any other command in between cancels it. The boot log ends with this list, marking `C`, `R`, `B`, `U` and `PROFILE <name>` as USB or BLE Control and `L` as USB only, since the boot log is also read over the BLE Console, where they're refused.

**The event log.** Every console log line is also kept, stamped with the uptime it was logged at: the first 2 KB of lines after each boot (the boot sequence, kept whole), then a rolling 16 KB of the most recent, oldest dropped first, with a count of what was dropped. A line repeated straight after itself is kept once with a count, so a retry loop doesn't fill the log. Lines that repeat every few seconds with a different count, a gateway probe's result and a discovery that found no ECU, are logged the first time and on a change, then once a minute (`kRepeatLogEvery`, 12 in a row: `CAN: gateway probe 120 at 500 kbit/s: still no acknowledgement (24 in a row)`), so a long park doesn't push the drive out of the log; the D report keeps the probe count. It lives in RAM, so a restart or a power cycle starts it afresh.

**The console over BLE.** The [Console characteristic](gnimu-protocol.md#console) carries the report commands (`D`, `E`, `E n`, `V`, `P`, `PROFILE`, `S`, and a number for status lines) to a phone, with replies as notifications ending in `0x04`, each starting with a `> ` line that names the command it answers. Commands that change the device are refused over BLE. A command that arrives while a reply is going out is answered `busy`, naming it, once that reply has finished (`core/ConsoleReply.h`'s `ConsoleGate`). A written command is handed from the BLE host's task to the loop, which runs it through the same parser as the USB console; the reply goes out one notification per `ble` job run, behind the frames, and is dropped if the client disconnects. A status line armed from BLE shares its once-a-second timing with the USB one.

**Control over BLE.** The [Control characteristic](gnimu-protocol.md#control) takes the commands that change the device from a bonded phone. Its writes need an encrypted link, and each is handed to the loop with whether its client is bonded. `BleConsole` gives Control its own reply buffer and `busy` gate, parses the command with the same parser, and holds `U` and `PROFILE <name>` for a second write (`core/ConfirmWindow.h`, which tells commands apart by their line, argument included); the USB console holds them the same way, with its own (`App::confirmedOnUsb`). A command that passes goes to `App::change`, the one path the USB console's `C`, `R`, `B`, `U` and `PROFILE <name>` also take, so each action exists once; what `PROFILE <name>` does is decided in `vehicle::decideBinding`, host-tested. From Control, a restart waits until its reply is out, plus 250 ms (`kControlActDelayMs`). Bonding is on in the BLE stack only while the window is open: `core/BondWindow.h` keeps its time and the most bonds kept (`kBleMaxBonds`, checked against the stack's), and `BlePeripheral` turns bonding on and off with it. The window opens at every boot, closes when the bond count goes up (a bonded phone reconnecting doesn't close it), and won't open with every slot taken, so the key store never overflows; the subscription store can, and is handled without removing a bond ([gnimu-protocol.md](gnimu-protocol.md#control)). `S` (`core/BondStatus.h`) reports it all on the Console, the client's part by matching the connection's resolved identity address against the bonds kept.

**Console output never blocks.** The console is the C6's built-in USB serial port. With a cable attached but no terminal reading, its transmit buffer fills, and by default every write then waits 100 ms for room, which stalls the whole loop: polling, BLE frames, everything. The firmware sets the port's transmit timeout to 0 (`Serial.setTxTimeoutMs(0)`), so output nobody is reading is dropped instead.

Boot log in the same style:

```
BUILD,version=0.1.0,revision=...,utc=...,target=esp32c6
Device ID: 0301821570
Config: hardware 12v, CAN auto 500/250 kbit/s, gateway probe at 500 kbit/s
Config: profile obd2, none bound
Config: BLE "Gnimu-OBD 0301821570", Gnimu protocol frame v1, 115 bytes
Config: a frame every 50 ms (20 Hz); a poll tick every 50 ms,
     at most 5 requests, busiest 1
Config: supply calibration 1.028, engine running 13.20V
Gnimu-OBD starting
Reset: power-on
Watchdog: 5000 ms ✅
Profile: obd2, none bound
Supply: 14.20V, engine running
CAN: controller ok ✅
BLE: advertising as "Gnimu-OBD 0301821570" ✅
Job can: every 1000 us, budget 1000 us
...
Waiting for vehicle.
Commands, each ended by Enter:
  D report, E event log (E n: the last n), V version, P protocol
  PROFILE: the vehicle profile, its binding and this car's VIN
  S BLE bonding: this phone's bond, the window, the bonds kept
  A number 0-3600: that many status lines, one a second; 0 stops
  USB or BLE Control: C clear counters, R restart, B bonding window,
  U forget bonds, PROFILE <name> bind to this car (obd2: unbind);
    U and PROFILE <name> go ahead when sent twice within 10 s
  USB only: L status on/off (up to 3600 lines)
CAN: 12V supply - looking for the vehicle at 500 and 250 kbit/s
Vehicle: engine running
CAN: traffic at 500 kbit/s ✅
OBD: answered: 0x7E8, 0x7E9
OBD: 0x7E8 PIDs 01-20 (BE3FA813): 01 03 04 05 06 07 0B 0C 0D 0E 0F 10 11
     13 15 1C 1F 20
OBD: VIN 5NTJCDAE0TEST0001
Vehicle profile: obd2 (no profile bound)
OBD: ECU 0x7E8 chosen, polling via 0x7E0 ✅
OBD: PID 0C RPM supported ✅
OBD: PID 11 Throttle supported ✅
...
```

The `D` report keeps every line below its job table within 73 columns, for a phone, continuing longer ones on an indented second line. It adds CAN and OBD lines to Gnimu's job table: bus state and error counters, the ECU being polled and every ECU that answered discovery, and for each channel its latest value with its request, reply and timeout counts, or that the ECU supports none of the polled PIDs, then the [vehicle activity](#vehicle-activity). The status line shows the state, the supply voltage, `CAN: off, no 12V` on USB alone, each channel's value and reply rate (replies per second since the previous line), the vehicle activity, and the subscribed client's packet rate.

The status LED is the XIAO's single yellow LED, so it shows patterns only, like Gnimu's ESP32 build:

| Pattern | Meaning |
|---|---|
| A short flash every 2 s | WaitingForVehicle |
| Slow blink (1 s on, 1 s off) | Polling, no client |
| Solid | Polling, client connected |
| Fast blink | Fault |

---

## Testing

- **Host tests** (`tests/run.sh`) for `core/`, a file per part (`tests/test_*.cpp`): the scheduler, console, supply monitor, states, LED and text output; the bus search, probes and discovery; OBD-II and UDS 0x22 encoding, reply splitting (malformed and wrong-ECU replies included) and decoding, checked against the frame spec; both pollers (timeouts, negative responses, silent channels, the fall backs, flow control); the poll schedule (each profile's busiest tick, late ticks and dropped requests); vehicle profiles, the VIN and the `PROFILE` command, including the compile-time checks turning bad profiles away; the event log; the BLE Console reply, the confirm rule and the bonding window. Each runs plain and under AddressSanitizer and UndefinedBehaviorSanitizer; the host tests build as C++20, and the protocol headers, shared with Gnimu, are also checked as C++11.
- **Car models** (`tests/FakeCar.h`, `tests/CarModels.h`): `ObdBus`, the code the firmware runs, driven as `App` drives it, against fake cars that answer as a model says: the M2, the Santa Cruz, and awkward cars (slow replies, flow control lost, multi-PID requests ignored, a transmission answering first, an ECU that answers "busy", one that never answers). The fake car is the CAN controller too, and every run checks that nothing is sent while listen-only or without 12V, at a rate other than the bus's, or after a gateway probe before listening again; that a single-shot frame is only ever the probe; that no request reaches the ECU while it's still answering, the request cap, what goes in each request, and that every fresh value is one the car sent. `test_cars.cpp` runs `obd2` against every model, and a gatewayed (silent) port the probe finds, a bus nobody answers, and the 12V supply coming and going; `test_cars_bmw_f87.cpp` runs every profile bound to every model, and checks that another car's VIN, or none, runs `obd2`.
- **Build checks** with warnings as errors in the project's own code, as in Gnimu.
- **On hardware**: everything on the [bench rig](#bench-rig), then the car itself: the bit-rate check or gateway probe, poll throughput, and timing under load from the diagnostics job table.

### Bench rig

Two breadboards, joined by a CAN_H/CAN_L/GND pair:

- **Device:** a XIAO ESP32C6 and a CAN Pal wired as on the 12V carrier, with R1 on `CAN_SILENT` and the ÷11 divider on A0. An adjustable bench supply (0–30V) on the 12V input powers it through the buck regulator and plays the car's voltage: about 12.4V parked, about 14.2V engine running, and anything in between to test the transitions. Set its current limit to about 150–200 mA. Keep below about 16V if the TVS diode (D1) is fitted, since it starts conducting around 17V. Keep the Schottky diode (D2) between the regulator and the XIAO's 5V pin: the USB cable for the console will be plugged in at the same time.

  **Connect USB before turning the supply on.** The XIAO's 5V pin is the USB connector's VBUS line, so with the supply on, about 4.8V sits on VBUS before a cable is attached. A USB-C host (such as a MacBook) checks that VBUS is at 0V before it attaches, sees the voltage, and doesn't enumerate the board. In the other order it attaches normally and stays attached. A USB-A port or hub doesn't make that check. The same applies to the 12V carrier if a USB-C cable is plugged into a board already running from the car. CAN runs only once the supply is on: on USB alone the device keeps CAN off, so a fake ECU test needs the bench supply.
- **Fake ECU:** a second XIAO ESP32C6 and CAN Pal running a small sketch (`tools/fake_ecu/`) that answers Mode 0x01 requests on `0x7E8` with changing RPM and throttle values. It has settings for a reply delay, so it can stand in for slow or fast ECUs, for staying silent until asked, like a gatewayed port, for a transmission ECU that answers first without RPM or throttle (`SECOND`), for supporting neither RPM nor throttle (`HIDE`), and for chattering without answering OBD at all (`MUTE`). It answers one PID per request only, so with it the device's multi-PID requests time out and it falls back to one PID per request after 3. If its controller goes bus-off (it can, when its bit rate is changed while the device is still active at the old one), it restarts it by itself. It runs from the USB-C or from the 5V supply from the Gnimu-CAN breadboard that has an in-line Schottky diode (a 1N5819, like D2), so it's safe to have its USB cable plugged in too. It has no voltage divider or buck regulator.
- **Termination:** both CAN Pals' termination switches **on** for the bench, so the bus has a 120Ω end on each side as a car does. Both must be **off** before either is used in a car.

Without the fake ECU, the device alone still exercises boot, states, voltage sense, BLE and the gateway probe's failure path (no node to acknowledge it). With it, the whole OBD path can be tested: discovery, the gateway probe's success path, polling rates and the diagnostics.

---

## Open questions

1. **Supply voltage through a drive and after shutdown.** The M2's first readings, at the battery posts, were 12.6V parked and 15.1–15.15V in the first 4 minutes after a cold start: the charging phase. After a switch-off its supply stayed above 13.2V for 15–20 s, and after a restart its alternator took about 11 s to reach it. Still needed: the low phase of intelligent alternator control while cruising, which the RPM override is built for. Only the vehicle activity depends on these, and only when RPM isn't fresh. The device's reading is at OBD pin 16, after the car's wiring and fuse, so it may sit slightly below the battery-post figures.
2. **"Response pending" (NRC 0x78) without end.** Each 0x78 restarts the request's 50 ms wait and counts as a reply, so an ECU that sent nothing else would hold the one request in flight indefinitely: polling stalls, values go stale, and the car is never found lost. Never seen; left until a car does it. The fix then: cap a request's total wait (about 1 s) and count 0x78s in the D report.
3. **Saving the binding as one value.** `ProfileStore::save` writes `profile`, then `vin`, each committed on its own. A power cut between them can mix a new profile with the old car's VIN only when re-binding from one bound profile to another, so only once there are two besides `obd2`. Left until a second bindable profile is added. The fix then: one key holding both (`bmw-f87 WBS...`), with `load` reading the old two keys once so a bound device keeps its binding.
4. **A schedule that fits after a fall back.** If fast channels lose too many turns after a multi-PID or 0x22 fall back, the schedule builder could take a limit on requests per tick (about 4 per 50 ms on the M2) and rebuild the schedule at the fall back, so it fits instead of dropping requests every tick. Not built until a car needs it.
