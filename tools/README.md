# Tools

Standalone diagnostic sketches for the XIAO ESP32C6. Each one is a folder with a single `.ino` of the same name. None of them are part of the firmware.

Build, flash and open the console with [`scripts/tool.sh`](../scripts/tool.sh):

```bash
scripts/tool.sh board_check --flash --monitor
```

- `scripts/tool.sh --list` lists the tools.
- `--monitor` on its own opens the console without building or flashing.
- `--dump <file>` saves a tool's log to a file, for tools that keep one (`voltage_log`).
- With one XIAO plugged in, the port is found automatically. With several, pass `--port /dev/cu.usbmodemXXXX`.

If an upload can't connect, put the XIAO into its bootloader by hand: hold **BOOT**, tap **RESET**, release **BOOT**, then flash again. Press **RESET** afterwards to start the new sketch.

| Tool | What it does |
|---|---|
| [`board_check`](board_check/) | Confirms the toolchain and a bare XIAO: prints chip and flash details, blinks the LED, advertises over BLE, reads A0 once a second, and echoes console input. |
| [`fake_ecu`](fake_ecu/) | A bench stand-in for a car's engine ECU on a second XIAO and CAN Pal: answers OBD-II Mode 0x01 requests for every PID Gnimu-OBD can poll, with sweeping RPM and throttle, and the support bitmaps up to `0x60`. Console commands switch it between broadcast chatter and a silent gatewayed port, add a transmission ECU that answers first without RPM or throttle (`SECOND`), change the bit rate and reply delay, turn it off and on like the car's ignition, hide RPM and throttle (`HIDE`), keep chattering while ignoring requests (`MUTE`), claim a PID but never answer it (`SILENT xx`), answer one "not supported" (`REFUSE xx`), or ignore requests sent to `0x7E0` and answer only `0x7DF` (`DIRECT OFF`). Restarts its controller by itself after bus-off. |
| [`uds_probe`](uds_probe/) | A car-side probe for manufacturer identifiers, ahead of a vehicle profile: UDS 0x22 reads with BMW extended addressing (default: the DME, `0x6F1` → `0x612`) or normal addressing, multi-frame both ways. `SCAN` reads each candidate identifier (the N55 DME list) and decodes it, `MULTI` finds how many identifiers one request takes, `RATE` times a request, `DDID` tries a 0x2C dynamic identifier, `MIX` alternates Mode 0x01 and 0x22 requests to see whether the gateway handles both, `PADS` checks whether padding matters, and `REPORT` runs them all and adds Mode 0x01 timing for comparison. Sends only read and temporary services, arms only after hearing clean traffic, and starts a frame only for a command. |
| [`voltage_log`](voltage_log/) | A car-side logger for a complete unit: once a second it appends the supply voltage (mean, min and max over the second) and the OBD port's CAN frame and bus-error counts to a log in flash, listening only. Holds about 13 hours, survives power cycles, and starts a new section each boot. |

### Logging a drive with `voltage_log`

1. Flash it with the unit on USB: `scripts/tool.sh voltage_log --flash --monitor`. Type `CLEAR LOG` to start from an empty log, and `STATUS` to check it's logging.
2. In the car, with the CAN Pal's termination switch **off**, plug the unit into the OBD-II port. It logs from power-up; the LED blinks once a second while it does.
3. Do the drive. Note roughly when each step happened (engine started, pulled away, parked, switched off), as minutes after plugging in: the log's `t_s` column counts seconds from power-up.
4. Leave it plugged in for 30–60 minutes after switching off, then unplug it.
5. Back at the computer, with the unit on USB only: `scripts/tool.sh voltage_log --dump drive.csv`.

A brown-out while cranking restarts the unit; the log then has a new `# boot` section, with `t_s` counting from that restart.

### Probing a car with `uds_probe`

Its commands, what each finds out, and the services it may send are described at the top of [`uds_probe.ino`](uds_probe/uds_probe.ino). Start with `OBD` and Mode 0x01, which any car answers, then try 0x22 reads; on the M2 the DME answers 0x22 on the OBD functional address (`0x7DF` → `0x7E8`).
