# Gnimu-CAN over BLE

Gnimu-CAN streams the **[Gnimu protocol frame](https://github.com/c20d-us/Gnimu-protocol/blob/main/docs/frame.md)**, a telemetry frame layout shared by every Gnimu-family device. It never sends anything else. This page covers only what's specific to Gnimu-CAN: its identity, which frame fields it fills, and how to set up AutoX Data Logger (AutoXDL). The layout itself, the conventions, and the encoding rules are in the [Gnimu protocol](https://github.com/c20d-us/Gnimu-protocol) repo.

> [!NOTE]
> The Gnimu protocol frame v1 is still in progress, so details here may change before it's published; Gnimu-CAN's 0.x releases send the layout as it stands. Everything on this page is implemented except the Control characteristic.

## Identity

The device advertises as **`Gnimu-CAN <device ID>`**, with the service UUID in its advertising data. AutoXDL's scan only lists devices that advertise the service UUID entered in its settings.

These are the Gnimu protocol's UUIDs, the same on every Gnimu device. The Control characteristic isn't implemented yet.

| Item | UUID | Properties |
|---|---|---|
| Service | `9074beb4-2f1a-4b5f-9818-fe2d2277ef05` | |
| Frame characteristic | `0752d3c3-ceaf-462f-a944-bcc06c57284b` | Notify, Read |
| Schema characteristic | `1c9b3945-10eb-4fd0-a5a4-b9d80842380d` | Read |
| Device info characteristic | `6d0adfef-8218-488a-a5f9-1ba05f422c22` | Read |
| Console characteristic | `10c6ca42-2889-4c3e-aa00-25211918ec8f` | Write, Write without response, Notify |

It also provides the standard Device Information Service (`0x180A`):

| Characteristic | Value |
|---|---|
| Manufacturer Name | `Gnimu Labs` |
| Model Number | `Gnimu-CAN` |
| Serial Number | The 10-digit device ID |
| Firmware Revision | The firmware version, such as `0.1.0` |
| Hardware Revision | `XIAO ESP32C6, 12V carrier v1.0` |

## What Gnimu-CAN fills

Capabilities **12** (vehicle and power). Every field not listed here is sent as 0 with its valid bit clear; the GNSS and IMU blocks' masks are 0.

| Frame field | Block, bit | Offset | Source | Polled every | Valid when answered within |
|---|---|---|---|---|---|
| Header | — | 0–7 | Device time, sequence, capabilities, state | — | Always valid |
| Engine speed | vehicle, 0 | 75 | OBD-II PID `0x0C`; `bmw-f87`: UDS 0x22 DID `4807` | 50 ms; `bmw-f87` 40 ms | 1 s |
| Throttle position | vehicle, 1 | 77 | `0x11`; `bmw-f87`: `4600`, the opening, 0 % closed | 50 ms; `bmw-f87` 40 ms | 1 s |
| Accelerator pedal position | vehicle, 2 | 79 | `0x49`; `bmw-f87`: `480B`, travel, 0 % at rest | 50 ms; `bmw-f87` 40 ms | 1 s |
| Vehicle speed | vehicle, 3 | 81 | `0x0D` | 100 ms; `bmw-f87` 200 ms | 1 s |
| Coolant temperature | vehicle, 4 | 83 | `0x05`, or `0x67` when the car lists only that (the Santa Cruz) | 1 s | 3 s |
| Intake air temperature | vehicle, 5 | 85 | `0x0F` | 1 s | 3 s |
| Ambient air temperature | vehicle, 6 | 87 | `0x46` | 5 s | 15 s |
| Oil temperature | vehicle, 7 | 89 | `0x5C` | 1 s | 3 s |
| Charge air cooler temperature | vehicle, 9 | 93 | `0x77` | 1 s | 3 s |
| Boost pressure | vehicle, 11 | 97 | `0x0B` (intake manifold pressure) minus `0x33` (barometric pressure); `bmw-f87`: `4205` (boost pressure, absolute) minus `0x33` | 100 ms; `bmw-f87` 40 ms (`0x33` every 5 s) | 1 s, with `0x33` within 15 s |
| Fuel level | vehicle, 12 | 99 | `0x2F` | 5 s | 15 s |
| Oil pressure | vehicle, 10 | 95 | `bmw-f87` only: `586F` (absolute) minus `0x33` | 80 ms (`0x33` every 5 s) | 1 s, with `0x33` within 15 s |
| Gear | vehicle, 24 | 120 | `bmw-f87` only: `5881`: 0 neutral, 1–6, −1 reverse | 80 ms | 1 s |
| Supply voltage | power, 0 | 134 | The supply ADC, through the carrier's ÷11 divider | — | Always, once the first reading is taken |

The `bmw-f87` sources are the M2's DME through its [vehicle profile](architecture.md#vehicle-profiles), once it's bound to the car: the DME refreshes them at 50–100 Hz over 0x22, against 5 Hz over Mode 0x01; each DID is asked for alone before it's polled, and one the DME doesn't answer stays invalid, asked for again every 5 s (`UDS: DID 5881 Gear unanswered - asking for it alone every 5 s`). Boost from `4205` isn't yet checked under load, nor pedal and throttle with the pedal held. A field is polled only if the car's support bitmaps list its PID; one the car doesn't support stays invalid, and the log says so at the start of each session (`OBD: PID 5C Oil temp not supported - not polled`). Of the two cars tested, the M2 supports all of these but charge air cooler temperature, and the Santa Cruz all but oil and charge air cooler temperature. The periods are `obd2`'s, on its 50 ms tick; on `bmw-f87`'s 40 ms tick the other Mode 0x01 periods scale with it (1 s becomes 800 ms, valid within 2.4 s; 5 s becomes 4 s, within 12 s). A value is valid while it's fresh: answered within three of its poll periods, and never less than a second (`kStalePeriods`, `kChannelStaleMs`). The polling itself, several PIDs per request, is in [architecture.md](architecture.md#polling).

More vehicle fields come as the firmware polls more PIDs, or reads them some other way. Each new one fills its existing frame field, so the frame and any app setup already made don't change.

**State** in the header follows the device's [run states](architecture.md#run-states): 1 starting, 2 running (Gnimu-CAN's Polling state), 3 waiting for the vehicle, 4 fault. The protocol names code 2 "running" for every Gnimu device.

## Rate

Gnimu-CAN has no GNSS, so under the protocol's [rate rule](https://github.com/c20d-us/Gnimu-protocol/blob/main/docs/frame.md#rate) it sends at a fixed rate while a client is subscribed: one frame every `frameMs` of the bound vehicle profile, 50 ms (20 Hz) for `obd2` and 40 ms (25 Hz) for `bmw-f87`, the rate the schema's `r` and Device info's `emit_hz` give. Each frame has every field's latest value. Frames run on their own clock, apart from the requests, so a value's age in a frame varies by up to one of its poll periods (see [The rates](architecture.md#the-rates)).

AutoXDL accepts frames at whatever rate the device sends them and aligns the values to its GNSS source's cadence, with each recorded row carrying the latest value.

## Setting up AutoX Data Logger

In **Settings → Custom Sensor**:

- **Service UUID:** `9074beb4-2f1a-4b5f-9818-fe2d2277ef05`
- **Notify UUID:** `0752d3c3-ceaf-462f-a944-bcc06c57284b`
- **Packet length:** **140**. Any other value and the app drops every frame.

Add channels. Up to four are allowed in the current version of AutoXDL.

| Name | Type | Byte offset | Scale |
|---|---|---|---|
| RPM | int16 | 75 | 1 |
| Throttle (%) | int16 | 77 | 10 |
| Supply (V) | uint16 | 134 | 100 |
| Device time (ms) | int32 | 0 | 1 |

Device time is optional, but worth recording: it lets a log be re-timed afterwards from the device's own clock. Any other field above can take one of the four places instead, with its offset and scale from the `P` output below.

The console's `P` command prints the same setup, laid out like the app's form:

```
Gnimu CAN Protocol
  Service         9074beb4-2f1a-4b5f-9818-fe2d2277ef05
  Notify          0752d3c3-ceaf-462f-a944-bcc06c57284b
  Packet length   140

  Name                Type    Offset  Scale
  Device time (ms)    int32        0      1
  RPM                 int16       75      1
  Throttle (%)        int16       77     10
  Pedal (%)           int16       79     10
  Speed (km/h)        int16       81     10
  Coolant (°C)        int16       83     10
  Intake air (°C)     int16       85     10
  Ambient (°C)        int16       87     10
  Oil temp (°C)       int16       89     10
  CAC temp (°C)       int16       93     10
  Boost (kPa)         int16       97     10
  Fuel (%)            uint8       99      1
  Supply voltage (V)  uint16     134    100
```

## Schema

The schema characteristic returns what the device fills, as defined by the frame spec:

```json
{"v":1,"d":"Gnimu-CAN","r":20,"fill":{"vehicle":6911,"power":1}}
```

`vehicle` 6911 is bits 0–7, 9, 11 and 12: every field `obd2` can fill. With a profile bound it also has the profile's fields (gear and oil pressure for `bmw-f87`), since either may run. It's fixed from boot by the binding, not by what the car supports; a field the car doesn't answer is sent with its valid bit clear.

## Device info

The device info characteristic returns the build and current settings, in the [format the protocol defines](https://github.com/c20d-us/Gnimu-protocol/blob/main/docs/frame.md#device-info). Gnimu-CAN's `cfg` keys:

| Key | Example | Meaning |
|---|---|---|
| `hw` | `"12v"` | Hardware profile |
| `vehicle` | `"obd2"` | The bound vehicle profile (`PROFILE`), `"obd2"` if none: `"obd2"` or `"bmw-f87"`. It runs only in the car it's bound to; `obd2` runs in any other |
| `can` | `"auto 500/250"` | CAN bit rates tried, in order |
| `probe_kbps` | `500` | Gateway probe bit rate |
| `emit_hz` | `20` | Frame rate: 1000 / the bound profile's `frameMs` |
| `run_v` | `13.20` | Engine-running threshold, V |
| `supply_cal` | `1.028` | Supply calibration factor |
| `pids` | `"0C,11,49,0D,0B,05,0F,5C,77,46,2F"` | Mode 0x01 PIDs the bound profile polls, from `kObdPolls` with its changes: each field's own PID. The second choice (`0x67` for coolant) and the helper (`0x33` for boost) aren't listed |
| `dids` | `""` | The bound vehicle profile's UDS 0x22 DIDs: empty for `obd2`, `"4807,480B,4600,4205,5881,586F"` for `bmw-f87`, whose `pids` then leave out `0C`, `11`, `49` and `0B` |

It also has the protocol's optional `console` key, listing the [Console](#console) commands it accepts: `["D","E","V","P","PROFILE","n"]`.

```json
{"v":1,"build":{"rev":"7f7efe5f4d6a","utc":"2026-10-30T17:27:43Z","target":"esp32c6"},
 "cfg":{"hw":"12v","vehicle":"obd2","can":"auto 500/250","probe_kbps":500,"emit_hz":20,"run_v":13.20,"supply_cal":1.028,"pids":"0C,11,49,0D,0B,05,0F,5C,77,46,2F","dids":""},
 "console":["D","E","V","P","PROFILE","n"]}
```

The `V` console command prints the same settings, as text.

## Console

The Console characteristic is the [protocol's Console](https://github.com/c20d-us/Gnimu-protocol/blob/main/docs/frame.md#console): the USB console's report commands, readable with just a phone, in Gnimu Monitor or a generic BLE app such as LightBlue or nRF Connect. Turn on notifications, write a command, and the reply arrives as text ending in the byte `0x04`. Its first line names the command it answers: `> ` and the command as written, upper-cased, such as `> D`, `> E 20` or `> 60` (an unrecognised one too, cut to 32 bytes).

```
> E 3
      1287.412  OBD: no replies for 2 s - waiting for the vehicle
      1287.903  CAN: traffic at 500 kbit/s ✅
      1288.015  OBD: answered: 0x7E8, 0x7E9
```

| Command | Reply |
|---|---|
| `D` | The diagnostics report |
| `E` | The boot log and recent events |
| `E n` | The last *n* events |
| `V` | Version and settings |
| `P` | Protocol setup for an app |
| `PROFILE` | The vehicle profile bound, and this car's VIN and the profile it runs |
| a number *n* | `status line once a second` (or `status line off` for `0`), then the status line once a second, *n* times, each its own reply starting `> n` |

`C`, `L`, `R` and `PROFILE <name>` change the device, and are refused over BLE (`> R`, then `not available over BLE without bonding`). A number too large gets `number out of range`, anything else `unrecognised command`. Commands come at most every half second: one sooner gets its `> ` line and `busy` straight away, and one that arrives while a reply is still going out gets the same once that reply has finished; of several, only the last is answered. A write of only CR or LF gets no reply. Replies go out one notification per 10 ms, behind the frames, so the full event log (up to about 18 KB) takes under a second at the usual MTU.

The `D` report keeps its lines below the job table within 73 columns, so a phone can show it unwrapped: longer lines, such as each channel's, continue on an indented second line.

## Limits

AutoXDL connects to one custom sensor at a time, so Gnimu-CAN has one service, and the app reads at most four of its fields at once. Gnimu-CAN itself accepts one connection at a time, as the protocol requires for v1, and stops advertising while connected.
