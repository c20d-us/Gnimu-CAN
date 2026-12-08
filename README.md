<p>
  <img src="https://raw.githubusercontent.com/c20d-us/Gnimu-branding/main/svg/gnimu-icon-default-rounded.svg" alt="Gnimu icon" height="72">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="https://raw.githubusercontent.com/c20d-us/Gnimu-branding/main/wordmark/gnimu-labs-wordmark-transparent-white.svg">
    <img src="https://raw.githubusercontent.com/c20d-us/Gnimu-branding/main/wordmark/gnimu-labs-wordmark-transparent-navy.svg" alt="gnimu labs" height="72">
  </picture>
</p>

# Gnimu-CAN: CAN bus motorsports telemetry

[![License: GPL v3+](https://img.shields.io/badge/License-GPLv3%2B-blue.svg)](LICENSE)
[![Platform: ESP32-C6](https://img.shields.io/badge/platform-ESP32--C6-000000.svg)](#hardware)
[![Language: C++ (Arduino)](https://img.shields.io/badge/language-C%2B%2B%20(Arduino)-00599C.svg)](https://www.arduino.cc/)

Gnimu-CAN is firmware for a Seeed Studio XIAO ESP32C6 that reads vehicle data from a car's CAN bus and streams it over BLE (Bluetooth Low Energy) at a fixed rate, for telemetry apps to record alongside GNSS and IMU data. It's a companion to [Gnimu](https://github.com/c20d-us/Gnimu), and its first target app is [AutoX Data Logger](https://autoxdrivermod.com), which reads it as a custom BLE sensor.

Its first device, **Gnimu-OBD** (`code/GnimuOBD/`), plugs into the OBD-II port. It polls standard Mode 0x01 OBD-II PIDs, which should work on most cars from 2008 on; a car with a vehicle profile bound to its VIN (so far `bmw-f87`, for the BMW M2) also gets manufacturer-specific UDS 0x22 identifiers, at a higher rate. It streams the shared [Gnimu protocol frame](https://github.com/c20d-us/Gnimu-protocol); what it fills and how to set up AutoXDL are in [docs/ble-protocol.md](docs/ble-protocol.md).

> [!NOTE]
> **Pre-release (v0.1.0).** The firmware finds the car's CAN bit rate (or reaches a gatewayed port with a probe), discovers the vehicle's ECUs, polls the defined Mode 0x01 PIDs (several per request) and, with a bound profile, UDS 0x22 identifiers, and streams the reported values with the supply voltage in Gnimu protocol frames over BLE. It has been tested on two cars, a 2018 BMW M2 and a 2024 Hyundai Santa Cruz ([car-test.md](docs/car-test.md)). The [Gnimu protocol frame](https://github.com/c20d-us/Gnimu-protocol) it sends is still in progress, so the BLE interface may change before 1.0, and anything here may change between releases.

> [!WARNING]
> **This device connects to your car's diagnostic port and transmits on its CAN bus.** It's a personal project, not a product: it hasn't been tested on any cars other than the author's, and it comes with no warranty. If you build or use it, you do so entirely at your own risk. Read [Use at your own risk](#use-at-your-own-risk) first.

> [!IMPORTANT]
> **Switch the device off or unplug it whenever you're not using it.** The OBD-II port has power even with the car off, and the firmware has no sleep and no low-voltage cutoff. Switched on, the device stays fully awake and draws from the car's battery for as long as it's plugged in. Use the carrier's switch or unplug it from the OBD-II port to prevent battery run-down.

## Hardware

The firmware targets the Gnimu-CAN carrier boards in [Gnimu-PCB](https://github.com/c20d-us/Gnimu-PCB/tree/main/boards/gnimu-can): a Seeed Studio XIAO ESP32C6 with an [Adafruit CAN Pal transceiver](https://www.adafruit.com/product/5708), connected to the car through the OBD-II helper board.

| XIAO pin | GPIO | Net |
|---|---|---|
| D0/A0 | 0 | `V12_SENSE`, supply voltage ÷11 |
| D8 | 19 | `CAN_SILENT`, CAN Pal S (high = listen-only) |
| D9 | 20 | `CAN_TX` |
| D10 | 18 | `CAN_RX` |

To build the 12V carrier and OBD-II helper into a finished unit in a project box, see [Assembling the 12V device](docs/assembly.md).

> [!NOTE]
> The firmware design is in [docs/architecture.md](docs/architecture.md).

## Toolchain

- [`arduino-cli`](https://arduino.github.io/arduino-cli/) (`brew install arduino-cli`)
- ESP32 Arduino core **3.3.12**. Install it with `scripts/setup.sh`. CAN (TWAI) and BLE (NimBLE) support both come with the core, so no extra libraries are needed.

## Build and flash

```bash
scripts/build.sh GnimuOBD
```

```bash
scripts/flash.sh GnimuOBD --monitor
```

Each takes the sketch's name, its folder under `code/`; while there's only one, it can be left out.

To build a release, check out its tag first (`git checkout v0.1.0`). `build.sh` stamps the version (from the latest tag, as in `0.1.0-3-gabc1234-dirty`), git revision and build time into the firmware, and fails on any compiler warning in the sketch's own code. `flash.sh` uploads what was last built (add `--build` to build first) and finds the XIAO by its USB ID; with more than one plugged in, pass `--port /dev/cu.usbmodemXXXX`.

Every [vehicle profile](docs/architecture.md#vehicle-profiles) is in every build: `obd2` for any car, and `bmw-f87`, which reads RPM, pedal, throttle and boost from the M2's DME over UDS 0x22, where they refresh far faster than over OBD-II, and adds gear and oil pressure. The device runs `obd2` until a profile is bound to the car: plug in, wait until it's polling, then type `PROFILE bmw-f87` on the USB console. That saves the profile with the car's VIN and restarts; from then on the device runs it in that car and `obd2` in any other. `PROFILE` alone shows the binding, and `PROFILE obd2` clears it.

With a USB-C host, connect USB before powering the board from 12V, or it won't show up (see [Bench rig](docs/architecture.md#bench-rig)).

The host tests cover the hardware-independent logic in `code/GnimuOBD/src/core`, and run everything the firmware does on the CAN bus (`src/app/ObdBus.h`: the bus search, the gateway probe, discovery and polling) against modelled cars, the M2, the Santa Cruz and some awkward ones, with every vehicle profile bound to each:

```bash
tests/run.sh
```

## Layout

```
code/GnimuOBD/          The Gnimu-OBD firmware sketch
  GnimuOBD.ino          Open this in the Arduino IDE
  Config.h              The settings you might change
  src/
    core/               Logic with no hardware: scheduler, states, supply monitor, OBD-II and UDS codecs and pollers, report text (host-tested)
    platform/           The board: clock, watchdog, reset reason, CAN controller, LED, supply ADC, console port
    peripherals/        BLE (the Gnimu service on NimBLE)
    protocol/           The Gnimu protocol frame encoder, copied from Gnimu-protocol
    app/                The job table, states, boot log, console and diagnostics; ObdBus: the bus search, probe, discovery and polling (host-tested)
    vehicles/           Vehicle profiles: obd2, bmw-f87
docs/
  architecture.md       Firmware design
  assembly.md           Building the 12V device into its project box
  ble-protocol.md       BLE identity, frame fields and AutoXDL setup
  car-test.md           Checklist and results of the car tests
  polling-proposal.md   The plan for one poll schedule and vehicle profiles
  refresh-test.md       How often the M2's DME refreshes its values
  uds-probe-test.md     Probing the M2's DME for UDS 0x22 identifiers
images/assembly/        Assembly photos (full size and thumbs/)
scripts/                setup.sh, build.sh, flash.sh, and tool.sh for the diagnostic sketches
tests/                  Host tests for src/core, and the fake car and car models
tools/                  Standalone diagnostic sketches
```

To check a new board and the command-line toolchain, see [tools/](tools/README.md). The plan for the first test in a car is [docs/car-test.md](docs/car-test.md).

## Use at your own risk

Gnimu-CAN is open source, and anyone is welcome to build, use or fork it. That said, it plugs into your car and interacts with the vehicle's electronics. **Make sure you understand what that means before you experiment with it.**

- **It transmits on your car's bus.** It listens first, and it's designed to stay quiet unless it has a reason to speak, but to read data it sends OBD-II requests through the connector, and on a car whose diagnostic port is behind a gateway it sends probe frames to find out whether the car is on. Any device on a car's bus can, in the wrong circumstances, cause warning lights, stored fault codes, modules that wake up or misbehave, or worse.
- **It draws power from your car's battery.** The OBD-II port is powered even when the car is off, and the device never sleeps or cuts itself off on a low battery. Left switched on in a parked car, it keeps drawing current and keeps asking the car for data, which can flatten the battery and may keep the car's own modules awake. **Switch it off or unplug it whenever you're not using it.**
- **The hardware is yours to get right.** Wiring mistakes, a short, the wrong termination setting or a poor connection can damage the device, the car's wiring or its electronics. Check your build carefully before plugging it in.
- **Don't let it distract you while driving.** Set it up, read the console and change settings with the car parked, or with a passenger doing it. Follow your local laws, and the rules of any event or track you take it to.
- **It's not affiliated with any car maker, and nobody supports it for you.** Vehicle and product names used here are for identification only.

**You are solely responsible for how you use this software and hardware, and for any damage to your vehicle, other property or anyone else that results.** As the [license](LICENSE) states, it's provided "as is", without warranty of any kind, and the author accepts no liability for any loss or damage arising from its use. If you aren't comfortable with that, *do not* connect it to a car.

## License

Released under the **GNU General Public License, version 3 or (at your option) any later version**. See [LICENSE](LICENSE).

The Gnimu and Gnimu Labs names and logos are not covered by this license. See the [Gnimu Labs branding usage policy](https://github.com/c20d-us/Gnimu-branding/blob/main/LICENSE.md).
