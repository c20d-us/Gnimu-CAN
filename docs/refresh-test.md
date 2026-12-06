# Refresh test: how often the cars update their values

What to gather from the M2 and the Santa Cruz with the firmware and tools as they are now, before deciding the rates and the rest of the [polling proposal](polling-proposal.md). No code changes: today's `bmw-f87` build (on the device now), the [`uds_probe`](../tools/uds_probe/) tool, and today's `obd2` build.

The [first drive](uds-probe-test.md#first-drive-mode-0x01-values-refresh-at-about-5-hz) found the M2 refreshing its Mode 0x01 values about 5 times a second. This test answers:

1. Do the M2's 0x22 copies of RPM, pedal and throttle refresh faster than Mode 0x01?
2. Is `4205` the boost pressure before the throttle, rising smoothly under load where PID `0x0B` didn't?
3. Is the M2's 5 Hz the DME's, or did sharing the beat with 0x22 cause it?
4. How often does the Santa Cruz refresh its Mode 0x01 values?
5. How did 0x22 polling go on a drive: deferred, overran, timeouts (the D report that was missed last time)?

The sessions are in the order that needs the fewest reflashes.

## Session 1: M2, `bmw-f87` build (as flashed now)

**Answers:** 5, and a second capture for 1–3.

1. Start Gnimu Monitor's capture before starting the car.
2. Drive 10–15 minutes. Include:
   - two or three full-pedal pulls in 2nd or 3rd;
   - a rev-matched downshift or two;
   - reverse once.
3. At the end, engine still running, in the app's console send `D`, then `E`. Copy both replies.
4. Stop the capture.

**Bring back:** the capture file (note the time, so it's clear which session it is) and the `D` and `E` replies.

## Session 2: M2, the probe, parked and then under load

**Answers:** 1 and 2, at about 10 ms resolution, much finer than a drive gives.

**Setup:**
```bash
scripts/tool.sh uds_probe --flash --monitor | tee m2-refresh-1.log
```
Engine running, parked. Then type `OBD` (the M2 answers on `0x7DF`, as in the probe test), then `TRACE ON`. Trace prints every frame sent and received with its time, which is what shows how often each value changes. `RATE` sends the same request as fast as the car answers, about 100 a second.

**Parked, revving.** For each line, type it, then rev the engine up and down (to about 3,000 rpm and back, a couple of times) until it finishes, about 5 s:

| Command | What it reads |
|---|---|
| `RATE 500 01 0C` | RPM, Mode 0x01 |
| `RATE 500 22 48 07` | RPM, 0x22 |
| `RATE 500 01 49` | Pedal, Mode 0x01 |
| `RATE 500 22 48 0B` | Pedal, 0x22 |
| `RATE 500 01 11` | Throttle, Mode 0x01 |
| `RATE 500 22 46 00` | Throttle, 0x22 |
| `RATE 500 01 0C 11 49` | RPM, throttle and pedal in one request, as the firmware asks |
| `RATE 500 22 58 6F` | Oil pressure, 0x22: the value that refreshed fast on the drive |

Then, still parked: `R 4201` (ambient pressure) once.

**Under load.** Boost needs a pull; revving parked won't do it. A passenger runs the laptop, or you start the command before setting off:

| Command | What it reads |
|---|---|
| `RATE 2000 22 42 05 58 0B` | Boost pressure (`4205`) and manifold pressure (`580B`) together, about 20 s |

During those 20 s, do one full-pedal pull in 2nd or 3rd, from about 2,500 rpm. If they differ as expected, `4205` rises smoothly to about 2 bar absolute, while `580B` dips each time the throttle closes, as `0x0B` did on the first drive.

**Bring back:** `m2-refresh-1.log`. If `tee` misbehaves, copy the terminal instead. Then reflash for session 3.

## Session 3: M2, `obd2` build

**Answers:** 3, and checks that the generic profile works on the M2 as it is.

```bash
scripts/flash.sh --build --monitor
```
That builds `obd2`, the default, and flashes it. Then:

1. Start the capture, drive 5–10 minutes with a full-pedal pull or two.
2. At the end, engine running, send `D` and copy the reply.
3. Stop the capture.

With no 0x22 traffic, if RPM, throttle and pedal still change only every ~200 ms, the 5 Hz is the DME's.

**Bring back:** the capture and the `D` reply.

## Session 4: Santa Cruz, `obd2` build

**Answers:** 4. The device is already on `obd2` from session 3.

1. Start the capture, drive 10–15 minutes with a few hard accelerations.
2. At the end, engine running, send `D` and copy the reply.
3. Stop the capture.

**Optional:** the probe on the Santa Cruz, parked and revving, with `RATE 500 01 0C` and `RATE 500 01 11` (with `OBD` and `TRACE ON` first), for 10 ms resolution. Its port goes quiet a few seconds after each diagnostic request ([car test](car-test.md#results-hyundai-santa-cruz-2026-11-25)), and the probe only starts sending after hearing clean traffic, so it may not get going. The drive alone answers the question.

**Bring back:** the capture and the `D` reply.

## What it decides

| Finding | Decides |
|---|---|
| 0x22 RPM, pedal, throttle refresh faster than 5 Hz | Whether `bmw-f87` polls them over 0x22, and whether its frame rate goes above 20 Hz |
| `4205` rises smoothly, `580B` dips with the throttle | Boost from `4205` minus barometric pressure in `bmw-f87` |
| M2 still 5 Hz on `obd2` | That it's the DME, not the shared beat |
| Santa Cruz refresh rate | The `obd2` frame rate (20 Hz proposed) |
| Session 1's D report | How well today's shared beat did, as a baseline for the new schedule |
| All of it | Whether the in-firmware refresh measurement is still worth building, or a probe run per new car is enough |

## Results

### Session 1, M2 drive with `bmw-f87`, 2026-12-05

A 26-minute drive (`Gnimu-2026-12-05-094000.jsonl`), with console reports from 2.5 minutes in and from the end (`Gnimu-CAN-1447005429-console-20261205-*.txt`, in the Monitor folder).

**Polling held up, but 0x22 lost about a sixth of its turns.** From the end-of-drive D report:

| | Count | Share |
|---|---|---|
| Mode 0x01 multi-PID requests | 62,827 | every one answered, no failures, no late cycles |
| 0x22 lines due (every other beat) | 31,414 | |
| 0x22 requests sent | 26,453 | 84%: every one answered, no timeouts, malformed or refused |
| deferred (too little of the beat left) | 4,961 | 16% |
| overran (reply ran past the beat, Mode 0x01 waited) | 1,368 | 5% of those sent |

Mode 0x01 replies averaged 10 ms but reached 22 ms. When one took more than about 14 ms, the 0x22 request didn't have its 11 ms left, so gear and oil pressure came every 59 ms on average instead of every 50 ms. The early report (2.5 minutes in, mostly idling and warming up) had 20% deferred.

**The frames** (63,788 at 40.0 Hz, none rejected):

- RPM, pedal and throttle changed every 209–211 ms (median), as on the first drive: 5 Hz.
- Oil pressure changed every 60 ms (median), close to its 50 ms poll.
- Gear: 0 in neutral, 1–6 forward, 7 in reverse, as before.
- Oil pressure with the ignition on and the engine off, cold: 107.1 kPa, steady for 7 s, against barometric pressure of 101 kPa from PID `0x33`. On the first drive, warm, it read 99.9–102.3 kPa. Subtracting barometric pressure would leave about +6 kPa cold, about 0 warm.
- Boost (PID `0x0B`) peaked at 81 kPa. No new information: `4205` wasn't polled.
- 2% of frames arrived more than 60 ms after the one before, the longest 180 ms. The device sent 63,766 with none failing, so the gaps are on the phone's side of the BLE link.

**Start-up:** the DME answered at 11.6 s, went quiet at 17.5 s (`no replies for 2 s`), and was found again at 28.1 s; the engine was running at 36.8 s. Both times gear and oil pressure joined within 70 ms of 0x22 polling starting.

### Session 2, M2 probe parked, 2026-12-05

From `m2-refresh-1.log`. Each `RATE 500` ran at 100 requests a second, every one answered, replies 10.0 ms on average, while the engine was revved. How often the value in the reply changed:

| Request | Changed every (median) | Shortest gap | Distinct values in 500 replies |
|---|---|---|---|
| `01 0C` RPM | 200 ms | 199 ms | 26 |
| `22 48 07` RPM | 20 ms | 10 ms | 182 |
| `01 49` pedal | 200 ms | 200 ms | 10 |
| `22 48 0B` pedal | 10 ms | 9 ms | 64 |
| `01 11` throttle | 200 ms | 199 ms | 13 |
| `22 46 00` throttle | 10 ms | 9 ms | 157 |
| `01 0C 11 49` RPM, throttle, pedal | 200 ms | 199 ms | 25 |
| `22 58 6F` oil pressure | 10 ms | 8 ms | 244 |

- **Mode 0x01 refreshes at exactly 5 Hz**, for one PID or three in a request. Every gap between changes was 200 ms.
- **0x22 refreshes at 50–100 Hz:** RPM every 20 ms (each value seen twice at 10 ms polling), pedal, throttle and oil pressure about every 10 ms, as fast as the probe asked. A rev shows it: `4807` climbed 882, 925, 965, 1005, 1045, 1087 … rpm in 20 ms steps, where Mode 0x01 moves once per 200 ms.
- **The 0x22 values are the real ones, not sensor voltages.** `480B` pedal reads 0% at rest, where PID `0x49` reads 14.5%. `4600` throttle read 2.6–10.8% where PID `0x11` read 12.5–20.8%. (The revs differed between runs, so the ranges aren't a side-by-side comparison.)
- `R 4201`: ambient pressure 1026.3 hPa.
- **Not run:** the `4205` and `580B` pull under load.
