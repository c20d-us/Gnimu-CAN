# Proposal: frames and polling on their own clocks

**Status:** built, 2026-12-05: all six steps of the [build order](#build-order), then run in the M2 the same day ([Step 6's notes](#step-6s-notes)). Kept as the record of the design and how it was built; [architecture.md](architecture.md) describes the firmware as it is. Written as a plan after the [refresh test](refresh-test.md), so up to the build order, "today" means before step 1. It replaced how requests are timed, not what they ask for, and folded in the [vehicle profile](architecture.md#vehicle-profiles) rework planned after the first `bmw-f87` drive.

## Why

Today one beat (`kCycleMs`, 25 ms, 40 Hz) paces both the frames and the requests ([The rates](architecture.md#the-rates), then called The cycle). Each beat sends a frame, then starts that beat's Mode 0x01 multi-PID request, so every frame carries a fresh reply for RPM, throttle and pedal, all the same age. The 0x22 DIDs of a vehicle profile share the same beat: their request follows Mode 0x01's reply, only with 11 ms or more of the beat left.

The first `bmw-f87` drive ([results](uds-probe-test.md#first-drive-mode-0x01-values-refresh-at-about-5-hz)) showed that the M2's DME refreshes its Mode 0x01 values only about 5 times a second. Polling RPM, throttle and pedal every 25 ms gets each value about 8 times, and the frames repeat it. The alignment the beat exists for buys nothing there. The [refresh test](refresh-test.md#results) then showed the same DME giving RPM, pedal and throttle at 50–100 Hz over 0x22, against exactly 5 Hz over Mode 0x01, and that sharing the beat cost 0x22 16% of its turns on a 26-minute drive (deferred for lack of time, though every request sent was answered). What the beat costs is the machinery that lets 0x22 share it:

- the "time left in the beat" rule (`kDidMinTimeLeftMs`), and requests **deferred** when there isn't enough;
- requests that **overran** the beat, and Mode 0x01 waiting for them;
- a 25 ms minimum beat whenever a profile has 0x22 lines;
- 0x22 waiting for Mode 0x01's reply each beat, and stopping for the session when Mode 0x01 falls back to one PID per request;
- a beat that also limits the frame rate: the Santa Cruz's two-frame replies (19–26 ms) barely fit 25 ms.

Mode 0x01 and 0x22 themselves mix without trouble: on the M2 they go to the same address, one at a time, at the same cost ([Stage 6](uds-probe-test.md#results-m2-2026-12-03)). The complication is timing both to the frame.

## The idea

Two clocks, each simple:

- **Frames** go out at the profile's frame rate, each with every field's latest value. Nothing about polling moves them.
- **Requests** follow one schedule built from every channel the profile polls, Mode 0x01 and 0x22 alike, on a **poll tick** of its own. One request is in flight at a time; the next goes as soon as the reply is in.

## Frames

- **Rate:** `frameMs` per profile. The protocol's [rate rule](https://github.com/c20d-us/Gnimu-protocol/blob/main/docs/frame.md#rate) asks a device without GNSS for a fixed rate, which this still is. Device info's `emit_hz` gives it.
- **Content:** every field's latest value, valid while fresh by today's rule (three of its periods, never less than 1 s).
- **Device time** in the header stays the time the frame was sent.
- **What changes:** a frame no longer carries exactly one new sample of each fast channel. A value's age in a frame ranges from about 0 to one poll tick, plus its reply time. On a car that refreshes at 5 Hz that's invisible. On one that refreshes faster than the tick, it adds up to one tick of delay, and now and then a frame repeats a value or one is never sent. Frames don't carry the age of their values (decided 2026-12-04): the device knows when a reply arrived but not when the ECU last refreshed the value, which on the M2 is the larger part of the age, so an age field would fix only the smaller part. Worth revisiting in the protocol if a car refreshes faster than the tick and the app's alignment suffers.

## Requests

### The schedule

Each channel, a Mode 0x01 PID or a 0x22 DID, has a period in poll ticks: 1 is every tick, 4 every fourth, as `kObdPolls` counts cycles today. When polling starts, the builder (today's `core/ObdSchedule.h`, extended) lays out one rotation of ticks. Each tick holds the requests for the channels due in it:

- the Mode 0x01 PIDs due, in one request (a second one past six PIDs);
- the 0x22 DIDs due, grouped by ECU, up to that ECU's DIDs per request (2 on the M2's DME).

As today, each channel gets a starting tick, fastest first, each taking the ticks least loaded so far, so slow channels spread out. The same tables always give the same schedule, and the log lists it once per session.

Decided 2026-12-04: a tick schedule, not "most overdue first". Sending the most overdue channel next (today's one-PID-per-request rule) needs no ticks, but its requests are harder to predict and to bundle. A late tick's leftovers are dropped rather than queued (below).

### Sending

- At each tick, that tick's requests go one after another: each as soon as the previous reply is in or has timed out (50 ms).
- **Slowest channel first.** Within a tick, requests go in order of their slowest channel's period, longest first, fixed when the schedule is built. A request that asks for a DID alone, to join or on its 5 s retry, goes last.
- **What didn't go is dropped.** At the next tick, any of the previous tick's requests still unsent are dropped, and the tick counts as **late**. A request in flight finishes first: a request is never abandoned while the ECU may still be answering it. Each dropped channel waits for its next turn. Because the slowest go first, what's dropped is the fastest channels, which are back within a tick or two; a rarely polled channel never misses its turn because faster ones are packed behind it. There's no queue, carry-over or priority. The D report counts late ticks, and skipped turns per channel.
- `kMaxObdRequestsPerSec` (100 a second) still caps the total. A compile-time check keeps each profile's busiest tick within it, so a car answering in about 10 ms (the M2) never runs late.

There is no time-left rule, no deferral and no overrun: a 0x22 request is just the next request in its tick.

### What stays as it is

What polling has learned about cars stays, applied per channel or per request kind:

- **Mode 0x01:** discovery, support bitmaps, second-choice PIDs, helper PIDs (barometric pressure), asking everyone after 3 unanswered direct requests, strict reply splitting, negative responses, channels that stop answering.
- **Multi-PID fall back:** after 3 failed multi-PID requests in a row, RPM asked alone decides, as today. After a fall back, each tick's Mode 0x01 PIDs go one per request. That can be more requests than a tick holds: the leftovers are dropped, slowest first going out, so the fastest channels lose turns. 0x22 carries on: its requests are part of the same ticks.
- **0x22:** each DID asked for alone before it joins the schedule, then every 5 s while it doesn't answer; refused DIDs dropped; silent DIDs keeping their turns; one DID per request after 3 failed pairs.
- **Vehicle lost:** no reply from the polled ECU for 2 s, from either kind of request.

## Profiles

A profile becomes everything that differs from car to car. `obd2` is just the defaults.

### Writing profiles

The aim: a new car's oddity changes that car's profile, or adds shared code, but never means reworking the profiles already written.

- **A profile states only what differs.** Every setting and table entry has a default, and entries name their fields: `{.field = F::Gear, .did = 0x5881, .bytes = 1, .map = kGearMap}`. A field added later gets a default, so no existing profile changes. The firmware compiles as C++23; the host tests are C++20 (build step 1), so they compile the same headers.
- **One profile object** per profile, starting from the `obd2` defaults and overriding what it needs, and one list of every profile (every build has them all). A new setting is added once, to the defaults, not to every profile.
- **Facts in profiles, behaviour in the shared code.** The generic profile works on almost any car because the shared code detects what each car does at run time: asking everyone when direct requests go unanswered, second-choice PIDs, the multi-PID fall back, asking for a DID alone before it joins. A profile may hint to skip a detection ("this car answers only `0x7DF`"), but a hint is never the only way the code copes. An oddity found on a new car becomes either detection in the shared code (every car benefits) or a fact in that car's profile (no other car is touched).
- **Mode 0x01 changes are written as changes** to the generic table: remove a PID, replace one, change a period. A profile never copies `kObdPolls`, so improvements to the generic table reach every profile.
- **Decoders: a common form, plus a function when that isn't enough.** The common form covers bytes, sign, scale, offset, a value map and a subtracted value. Anything stranger is a small function in that car's profile. It moves into the common form only when a second car needs the same thing.
- **Channels name a source,** and each kind of source is shared code behind one interface: Mode 0x01 and 0x22 at an ECU now; Mode 0x21 or frames the car broadcasts when a car needs them. A broadcast source sends nothing, so the schedule allows channels with no requests. A new kind of source is new shared code; existing profiles don't change, since their channels default to the kinds they use now.
- **Every profile is built and tested on every change.** The host tests loop over every profile: the build-time checks, the general tests, and the car models (below). A change to the shared code that breaks any car fails at once.

| Setting | `obd2` | `bmw-f87` (sketch) |
|---|---|---|
| Makers it can be bound to (VIN positions 1–3) | any (never bound) | BMW's codes, from the M2's VIN |
| Frame rate (`frameMs`) | 50 ms, 20 Hz | 40 ms, 25 Hz |
| Poll tick | 50 ms | 40 ms |
| ECUs | none beyond Mode 0x01's | DME: requests to `0x7DF`, replies from `0x7E8`, flow control to `0x7E0`, normal 11-bit addressing, 2 DIDs per request |
| Mode 0x01 channels | `kObdPolls` | `kObdPolls` without RPM, throttle, pedal and boost (`0x0C`, `0x11`, `0x49`, `0x0B`), which come over 0x22; speed every 5th tick (200 ms, the DME's refresh); barometric pressure (`0x33`) kept, for subtracting |
| 0x22 DIDs | none | every tick: RPM `4807` with pedal `480B`, throttle `4600` with boost `4205`; every 2nd tick: gear `5881` with oil pressure `586F` |

`bmw-f87`'s requests: 2 two-DID requests every tick, a third every other tick, and a Mode 0x01 request on the ticks its slower channels are due, so 2–4 per 40 ms tick and about 68 a second, inside the DME's 100 and the cap. A typical tick takes 20–30 ms of its 40; a tick with a slow reply (up to 22 ms on the M2) now and then won't finish, and its last request is dropped. The values that matter most on a track come at 25 Hz, fresh each time: the DME refreshes them at 50–100 Hz. `480B` reads the pedal as 0–100 % of travel, and `4600` the throttle's opening, so both read 0 at rest, unlike PIDs `0x49` and `0x11`. Boost from `4205` is assumed to be the pressure before the throttle; the pull under load in the refresh test would confirm it.

An ECU entry names its request and response IDs (default: Mode 0x01's), its addressing (normal 11-bit now; BMW extended addressing and 29-bit IDs are named but not built), whether requests go functional or physical, and how many DIDs one request takes. A request kind the car needs that isn't built yet (Mode 0x21, frames the car broadcasts) gets an entry when a car needs it. A diagnostic session isn't one of these: it would change the reads-only rule below.

A DID decoder gains:

- **a value map,** for a value that isn't a plain number: `bmw-f87`'s gear, where 7 is reverse and the frame wants −1;
- **a subtracted value:** another channel's value, from any source, subtracted, for a pressure read as absolute: `bmw-f87`'s oil pressure (`586F`) and boost (`4205`), each minus barometric pressure (PID `0x33`, polled every 5 s). With the engine off, oil pressure then reads about 0 warm and about +6 kPa cold ([session 1](refresh-test.md#results));
- **a byte offset,** so several fields can come from one DID.

**How sure each fact is** (decided 2026-12-04: a convention, no code). Each decoder's comment says how it was checked and where the evidence is (a probe log, a drive), or that it's unchecked. A DID whose decoding hasn't been checked stays out of the schedule until it has, as brake pressure (`58B7`) does now.

### Choosing the profile

Decided 2026-12-04. Every build has every profile in it; the device runs one, chosen by console command and bound to one car by its VIN.

- **One binding, saved across power-offs:** a profile and the VIN it was set for.
- **Commands,** over USB or the BLE console:
  - `PROFILE` shows the saved profile and its VIN, or `obd2`, unbound.
  - `PROFILE bmw-f87`, plugged into the car, reads the VIN and binds the profile to it, replacing any earlier binding.
  - `PROFILE obd2` clears the binding. It needs no car, so it works on the bench.
- **Binding needs the VIN.** The device reads it with Mode 0x09 PID `02`; it isn't otherwise checked, since nothing depends on it beyond the maker code and the match below. If the car won't give a VIN, it can't be bound, and runs `obd2`. Almost every car from about 2008 on gives one.
- **Binding needs the right maker.** Each profile lists the maker codes (VIN positions 1–3) it accepts, several for makers that use several, and `PROFILE` refuses any other. That keeps the M2's profile off the Santa Cruz. It doesn't tell an M2 from an M3: a profile on the wrong model of the right maker gives wrong or missing values, never harm (see reads only, below).
- **Each time a car is found,** the device reads its VIN during discovery, before polling starts. It runs the bound profile only on an exact match. Any other car, or one that gives no VIN, runs `obd2` for that session, and the binding stays for when the device is back in its car.
- **Shown everywhere:** the boot log, the D report and Device info give the binding, and the profile running this session and why (`vehicle obd2: VIN differs from bmw-f87's`).
- **Device info and the schema's fill mask** are read when the app connects, often before the car is found. The fill mask says what the bound profile can fill; the frames' valid bits say what's filled now, so in a different car the profile's fields just stay invalid. To confirm against the frame spec.
- **Sizing:** the pollers are sized for the largest profile. Every profile is checked when the firmware compiles.

### Reads only

The firmware sends only services that read: Mode 0x01 (current data), Mode 0x09 (vehicle information) and UDS 0x22 (ReadDataByIdentifier), and Mode 0x21 if a car ever needs it. The code that builds requests allows nothing else, and a request for any other service fails to compile. So no profile, on any car, can write data (0x2E), control outputs (0x2F), run routines (0x31), reset an ECU (0x11), turn off communication (0x28) or change the diagnostic session (0x10). The worst a wrong profile can do is read the wrong thing. A car that needs a diagnostic session would be a deliberate change to this rule, with its risks weighed then.

## Rates

The frame rate should follow what the car refreshes, not what the link can carry. Polling faster than the ECU refreshes, or sending faster than values change, only sends copies.

- **`obd2`: 20 Hz.** It halves the BLE load, fits the Santa Cruz's two-frame replies easily, and is still 4 frames per refresh on a car like the M2, whose Mode 0x01 values refresh at exactly 5 Hz. A Santa Cruz drive (refresh test, session 4) will show whether its values refresh faster; the rate is one setting either way.
- **`bmw-f87`: 25 Hz** (decided 2026-12-05). Its fast values come over 0x22, which the DME refreshes at 50–100 Hz, so every frame carries fresh RPM, pedal, throttle and boost. About 68 requests a second, two thirds of what the DME takes (20 Hz would be about 57). The D report's late ticks and skipped turns show if the 40 ms tick is too tight; if so, gear and oil pressure every 4th tick (160 ms), or 20 Hz, are each one setting.
- **`bmw-f87` stays at 25 Hz after the car run** (decided 2026-12-05). The limit is the request channel, not the DME: one request in flight, 2 DIDs each, replies of 9 ms on average and up to 20 ms. 40 ms ticks had no late ticks in about 30,000. A 33 ms tick (30 Hz) fits the cap at 3 requests a tick but would run late on slow replies, for a 20% gain; 25 ms (40 Hz) doesn't fit with all four fast DIDs every tick.
- **The rate belongs to the profile, not to the request kind.** The same car gives 5 Hz over one service and 50–100 Hz over another; only measurements say which.
- **Measuring a new car:** a probe run, parked, with `TRACE ON` and `RATE` on each candidate value while the engine is revved, as in [session 2](refresh-test.md#results). It took five minutes on the M2. A refresh measurement in the firmware isn't planned; it comes back if profiling cars this way gets tedious.

## What goes away

- `kDidMinTimeLeftMs`, deferred and overran requests, and their D report counts;
- the 25 ms minimum beat for profiles with 0x22;
- 0x22 waiting for Mode 0x01's reply, and stopping when Mode 0x01 falls back;
- `ObdPoller::idle()`, `DidPoller::busy()` and the two-way hand-off in `App`;
- the separate 0x22 rotation of lines: DIDs are channels in the one schedule;
- the profile-coupled DID poller tests (they get their own tables);
- per-vehicle builds: `build.sh --vehicle`, the `build/gnimucan/vehicle` record and `flash.sh`'s check against it.

## What it costs

- A rewrite of how `ObdPoller` and `DidPoller` time their requests, and of the `App` loop that drives them. The rules about cars, listed above, carry over with their tests.
- Frames no longer line up with replies, which matters only on a car that refreshes faster than the tick.
- D report and log changes: late ticks instead of late cycles, skipped turns per channel; no deferred or overran.
- The shared-beat simulation test becomes a schedule simulation, against the same fake DME (one request at a time, 10 ms replies, two-frame replies).

## Before building

### Car models in the tests

Decided 2026-12-04. Built before the schedule rewrite, against today's code, so the same tests check the rewrite.

- **A fake car** in the host tests, driven by a model: which requests it answers (physical, functional, both) and its ECUs and support bitmaps; the most PIDs and DIDs per request; reply times; what a request sent while it's still answering gets (dropped, or "busy"); whether flow control works; the order it stops answering at shutdown; each value over a short scripted drive (idle, accelerating, shifting, reverse), and how often the car refreshes it.
- **Models, each citing its evidence:** the M2 ([probe test](uds-probe-test.md), [refresh test](refresh-test.md): `0x7DF` only, 2 DIDs per request, about 10 ms per request with replies up to 22 ms, Mode 0x01 refreshed at exactly 5 Hz, 0x22 at 50–100 Hz, gear 7 for reverse, oil pressure absolute); the Santa Cruz ([car test](car-test.md): two-frame replies of 19–26 ms, coolant only as `0x67`, multi-PID requests dropped before single ones at shutdown); and awkward cars for the generic behaviour (a slow ECU, one that drops flow control, one that rejects multi-PID requests, a transmission answering before the engine).
- **The generic profile against every model:** finds the right ECU and polls, values valid within a few seconds, never a request while the car is still answering one, never over the request cap, never a wrong value in a field. That's the "plugs into most cars and mostly works" test.
- **Each profile against its own car's model:** the same, plus its DIDs decoded to the model's values (gear −1 in reverse, oil pressure 0 with the engine off).
- **A new car's oddity becomes a new model,** and every profile runs against it.
- **The same code as the firmware:** what ties the pollers together (which gets a received frame, who sends next, the beat) moves out of `App` into a hardware-free class that `App` calls and the tests drive, so the tests don't keep a copy of it. The one schedule lives there later.
- **Decoders against real bytes:** Monitor captures hold decoded frames, not CAN bytes, so they can't be replayed. The probe logs' raw replies are what the decoders are tested against. A console command logging raw requests and replies on a drive would allow real replay later.

### Measurements

The [refresh test](refresh-test.md) settled what the design needed: the M2 refreshes Mode 0x01 at 5 Hz and 0x22 at 50–100 Hz, and sharing the beat deferred 16% of 0x22 turns. Still to run, neither blocking: the `4205` pull under load (until then, `4205` is assumed to be boost), and the Santa Cruz drive (until then, `obd2` at 20 Hz).

## Build order

Each step leaves the host tests passing and every profile building.

1. **Car models** (above), with the polling glue moved out of `App`, against today's code, and the host tests on C++20. Done 2026-12-05: see [Step 1's findings](#step-1s-findings).
2. **Profiles:** the profile object and its defaults, the rules in [Writing profiles](#writing-profiles), ECU entries and sources, decoder value maps and subtracted values, Mode 0x01 changes per profile, periods per channel; every profile in every build, the VIN binding and `PROFILE`; reads only. Today's beat stays. Done 2026-12-05: see [Step 2's notes](#step-2s-notes).
3. **`bmw-f87`'s values:** gear's map (7 → −1); oil pressure minus barometric pressure; RPM, pedal, throttle and boost from `4807`, `480B`, `4600` and `4205`, with their Mode 0x01 PIDs removed. On today's beat, at its rates for now, so drives give the right values while the rest is built. Vehicle activity and the multi-PID fall back's RPM check take RPM from whichever source fills it, not only PID `0x0C`. Done 2026-12-05: see [Step 3's notes](#step-3s-notes).
4. **Frame clock:** `frameMs` per profile, frames on their own job. Done 2026-12-05: see [Step 4's notes](#step-4s-notes).
5. **One schedule:** Mode 0x01 and 0x22 requests in one rotation on the poll tick, with the 0x22 rules moved in. The beat-sharing code goes. Done 2026-12-05: see [Step 5's notes](#step-5s-notes).
6. **Rates:** `obd2` at 20 Hz on a 50 ms tick, `bmw-f87` at 25 Hz on a 40 ms tick, its channels at the periods in its table. Done 2026-12-05: see [Step 6's notes](#step-6s-notes).

### Step 1's findings

`VehicleLink` (`src/app/VehicleLink.h`) now holds discovery, both pollers and their log lines; `App` calls it, and `tests/test_cars.cpp` and `tests/test_cars_bmw_f87.cpp` drive it against the models in `tests/CarModels.h`. The log lines and behaviour are unchanged. Three things the models showed about today's code:

- **The request cap is a 9 ms gap, so up to 112 requests a second, not 100.** `Config.h` says at most `kMaxObdRequestsPerSec` (100) a second; the poller takes it as a minimum gap of `1000 / 100 - 1` ms, the 1 ms under to absorb the can job's tick. An ECU that answers one PID within the gap gets more than 100: 101 a second at 8–12 ms replies, 112 at 2–4 ms. The tests check the gap as built. The one schedule (step 5) sets requests per tick instead.
- **Shutting down, "keeping them" is logged about 6 times a second.** When the ECU stops answering multi-PID requests before single ones (the Santa Cruz on 2026-11-27), each round of three failures asks RPM alone, reads 0 rpm, keeps multi-PID and logs `multi-PID requests failed with the engine stopped (0 rpm) - keeping them`: 12 lines in the model's 2 s before the ECU goes quiet. Harmless, but it floods the event log.
- **`bmw-f87` on the Santa Cruz never sends a 0x22 request.** Its replies of several frames take 19–26 ms of the 25 ms beat, never leaving the 11 ms a 0x22 request needs, so every line is deferred. Mode 0x01 is unaffected. The one schedule (step 5) removes the time-left rule.

The M2 model's reply times are calibrated to the 2026-12-05 drive: with a fifth of Mode 0x01 replies taking 12–22 ms, `bmw-f87` defers about 18% of its 0x22 lines (16% on the drive).

### Step 2's notes

Every profile is now in every build (`src/vehicles/Profiles.h`), and `build.sh` and `flash.sh` no longer take `--vehicle`. The binding is saved in flash and chosen per vehicle session as above. `bmw-f87`'s values are unchanged, on today's beat. Where it differs from the plan, or leaves something for later:

- **`PROFILE <name>` is USB only.** It changes the device, so the BLE console refuses it without bonding, like `C`, `L` and `R`; `PROFILE` alone works over BLE. The plan said either.
- **The binding takes effect through a restart.** `PROFILE <name>` saves, then restarts, so Device info, the schema's fill mask and polling all follow it from boot rather than changing under a connected app.
- **The fill mask and `P` table** cover the bound profile and `obd2` together, since either may run in a session.
- **Sources** are the ECU entry and per-decoder fields (value map, function, subtracted helper PID); a separate source interface, and a byte offset within a DID, wait until a profile needs them.
- **Periods per channel** are Mode 0x01's `every` changes and the rotation, as today; per-channel periods in milliseconds come with the one schedule (step 5).
- **The VIN read adds up to 300 ms** (`kVinReplyMs`) between discovery and polling, and only for a car that doesn't answer it. A car whose flow control never arrives can't give its VIN (a reply of three frames), so it runs `obd2`.
- **`bmw-f87`'s maker codes** (`WBS`, `WBA`) aren't yet checked against the M2's own VIN.
- **Subtracted values** are tested through the poll table (the helper polled for the DID) but not yet on a car model, since no profile uses one until step 3.

### Step 3's notes

`bmw-f87` now reads RPM (`4807`), pedal (`480B`), throttle (`4600`) and boost (`4205`) over 0x22, with PIDs `0x0C`, `0x11`, `0x49` and `0x0B` removed from its Mode 0x01 table; gear maps 7 to −1; boost and oil pressure have barometric pressure (`0x33`) subtracted. `VehicleLink` takes engine speed from whichever source fills it. On today's 25 ms beat:

- **The rotation is three lines,** `{4807, 480B}`, `{4600, 4205}`, `{5881, 586F}`: every DID every 75 ms (13 Hz), against 5 Hz of real refresh over Mode 0x01 before. Step 6 sets the planned rates (RPM, pedal, throttle and boost at 25 Hz).
- **Fewer lines defer.** Mode 0x01 keeps only the slower channels, so most beats have no Mode 0x01 request and the 0x22 line has the beat: 6% deferred in the M2 model, against 18% before. About 48 requests a second.
- **There's no multi-PID fall back on `bmw-f87` any more.** With so few Mode 0x01 channels, the schedule puts one PID in each request (`the busiest with 1`), so no multi-PID request is sent, and nothing can fail. So 0x22 never stops for a Mode 0x01 fall back on the M2. The fall back's RPM check reads 0x22 RPM all the same, for a profile that still has one.
- **The Santa Cruz, bound to `bmw-f87`, now gets its 0x22 requests sent** (and refuses each DID, as it should): Step 1's finding that it never sent one came from Mode 0x01 filling every beat.
- **The status line** shows the first four Mode 0x01 channels: with `bmw-f87`, speed and temperatures, no longer RPM, throttle and pedal. The D report has every DID.
- **Still to check in the car:** boost from `4205` under load, pedal and throttle with the pedal held, and RPM, pedal and throttle read through the firmware rather than the probe.

### Step 4's notes

Each profile has `frameMs` (default 25 ms, so both profiles still send at 40 Hz until step 6), and the frames have their own job, `emit`, apart from the requests' beat, now the `poll` job (`kCycleMs`, 25 ms).

- **The bound profile's rate, from boot, in any car.** The schema's `r` and Device info's `emit_hz`, read when an app connects, give the rate, and the binding only changes through a restart (step 2). So a car running `obd2` under a `bmw-f87` binding gets `bmw-f87`'s frame rate. Its fields are the same either way.
- **The emit job's period is set at boot** from the binding, before the scheduler starts (`MemberJobs::setPeriod`); the job table logs it.
- **Not yet in step:** the two clocks have the same 25 ms period but aren't aligned, so values reach a frame from 0 to 25 ms old plus the reply time, rather than all the same age. The car models check values against what the car sent, not frames; the frames themselves are encoded as before.

### Step 5's notes

Mode 0x01 and 0x22 now share one schedule: `core/PollSchedule.h` (the builder, constexpr) and `core/PollTicks.h` (each tick's requests), driving `ObdPoller` (`sendChannels`) and `DidPoller` (`sendDids`, `joinDue`). The `poll` job is the tick; the `can` job sends the tick's requests. `core/ObdSchedule.h`, the rotation (`DidLine`, `kRotation`), the time-left rule (`kDidMinTimeLeftMs`), deferred and overran, `late cycles` and the multi-PID `busiest` are gone. Each DID has an `every` in ticks (`bmw-f87`: 3, so 75 ms, until step 6). Where it differs from the plan, or leaves something for later:

- **A dropped request's channels are carried into the next tick.** The plan said no carry-over. With the plain drop, the slow-ECU model (replies of 35–45 ms, longer than the tick) dropped every other tick's request, and with it whatever channels were in it: barometric pressure was asked once in 28 s, so boost was never fresh. Carried, every channel gets about half its rate there and none starves. Still counted: `late`, `dropped requests` and each channel's `skipped turns`.
- **Every channel is due at the first tick, and every Mode 0x01 PID again after its fall back.** Otherwise a 5 s channel's first value can come 5 s after the schedule starts, and after a fall back (whose last requests failed) barometric pressure waited about 6 s, leaving boost stale. Now the first values come within a few ticks.
- **The busiest tick is counted in requests,** as the plan's compile-time check needs: `obd2` 1, `bmw-f87` 2 (a Mode 0x01 request and a pair of DIDs), against `kMaxRequestsPerTick` (2 at 100 a second and 25 ms). So on the schedule the cap is 80 requests a second, not the 9 ms gap's 112 (Step 1's finding); the gap stays only for the bitmaps before it.
- **After a Mode 0x01 fall back, nearly every tick is late.** `obd2` one PID per request asks for about 145 requests a second against 80. Slowest first, the slow channels keep their rates and RPM, throttle and pedal share the rest, about 18 a second each in the models; the D report then shows `late` close to `ticks`. The open question below covers a schedule that fits instead.
- **The M2 model:** about 40 0x22 requests a second (one pair a tick), no tick late, nothing dropped, at most 56 requests in a second, against 48 a second and 6% deferred at step 3.
- **`bmw-f87` sends multi-PID requests again.** The builder now joins a PID to a tick that already has a Mode 0x01 request, so its slow PIDs share requests (about 1.4 PIDs each in the M2 model), and Step 3's "no fall back on `bmw-f87`" no longer holds: the fall back, and its RPM check from `4807`, can happen there.
- **The DIDs per request come from the profile's ECU entry** (default now 1; `bmw-f87` 2), checked at 1–3, the most a single frame carries.
- **Vehicle lost** counts replies of either kind, as planned.
- **Not yet in the car.** The device still has the UDS probe flashed.

### Step 6's plan

Done in checkpoints. Each one leaves the host tests passing and the firmware building, and is ticked off here when done, so the work can stop and resume between them:

- [x] **6a. The tick per profile, nothing changed yet.** Done 2026-12-05. `Profile.tickMs` (default 25 ms, today's `kCycleMs`), checked at 20–1000 ms and no shorter than the request cap's gap. The tick is the bound profile's, from boot, like `frameMs`: the `poll` job's period is set from it, and a session running `obd2` under another binding uses that tick too, with `obd2`'s periods in it. Everything that used `kCycleMs` takes the tick instead: the channel periods in ms, the requests a tick (`kMaxObdRequestsPerSec` × tick), the helper PIDs every 5 s (`kHelperPeriodMs`, in ms, not ticks), the logs, the D report and `V`. The compile-time check takes each profile's busiest tick at its own tick, and `obd2`'s at every profile's. `kCycleMs` goes from `Config.h`.
- [x] **6b. The rates.** Done 2026-12-05. `obd2`: `tickMs` and `frameMs` 50 (20 Hz), with `kObdPolls` retuned to the 50 ms tick so the slower channels keep their periods in ms (100 ms, 1 s, 5 s) and only the fast ones drop to 20 Hz. `bmw-f87`: `tickMs` and `frameMs` 40 (25 Hz); speed every 5th tick (200 ms); `4807`, `480B`, `4600`, `4205` every tick, `5881` and `586F` every 2nd. Tests updated to the new rates; the M2 model's late ticks and skipped turns recorded.
- [x] **6c. Docs and notes.** Done 2026-12-05. `architecture.md` (The cycle is now [The rates](architecture.md#the-rates)), `ble-protocol.md` (the periods, `r` and `emit_hz` 20 on `obd2`), and the notes below.

### Step 6's notes

Each profile now has its own tick, `tickMs`, beside `frameMs`: `obd2` 50 ms (20 Hz), `bmw-f87` 40 ms (25 Hz), each the same as its frames. `kCycleMs` is gone. Where it differs from the plan, or leaves something for later:

- **The tick is the bound profile's, from boot,** like `frameMs`, not the running profile's. A car that runs `obd2` under a `bmw-f87` binding (another car, or the M2 before its VIN is read) is polled on the 40 ms tick, and `obd2`'s periods in ticks scale with it: 1 s becomes 800 ms, 5 s becomes 4 s, the fast channels 25 Hz. Switching the tick mid-boot would mean rebuilding the jobs' periods each session, for a difference the frame rate hides. The compile-time check covers `obd2` at every profile's tick.
- **`kObdPolls` was retuned to 50 ms ticks,** rather than keeping its tick counts: speed and boost every 2 (100 ms), the temperatures every 20 (1 s), ambient and fuel every 100 (5 s). Only RPM, throttle and pedal change rate, 40 Hz to 20 Hz.
- **The helper PIDs are every 5 s in ms** (`kHelperPeriodMs`), so barometric pressure keeps its period on any tick.
- **The request cap per tick follows the tick:** `kMaxObdRequestsPerSec` × tick, 5 on 50 ms and 4 on 40 ms, so the cap is the full 100 a second on the schedule now, not 80.
- **The M2 model:** about 62 0x22 requests a second and 5 Mode 0x01 (about 2 PIDs each), the busiest tick 4 requests, at most 70 requests in a second, 1.4% of ticks late (10 of 697), each dropping one request. Step 5 had 40 0x22 requests a second and none late; the plan expected about 68 a second. The late ticks are the M2 model's slow Mode 0x01 replies (a fifth up to 22 ms) landing on a busy tick. If the car shows more, gear and oil pressure every 4th tick (160 ms) is one setting.
- **After a Mode 0x01 fall back, `obd2` now fits.** One PID per request asks for about 85 requests a second on the 50 ms tick, within the cap of 100: in the quick ECU model, at most 89 in a second and 4 of 558 ticks late. A car that answers fewer than that still drops requests, slowest channels first.
- **`bmw-f87`'s speed is every 5th tick** (200 ms), through the profile's Mode 0x01 changes, to leave the tick to the DIDs.
- **In the car (M2, 2026-12-05):** two drives of about 10 minutes each, an idle check, and a 28-minute sit with the device left on. Not one late tick or dropped request: 14,885 and 15,771 ticks, about 62 0x22 requests a second and 5 Mode 0x01 (1.8 PIDs each), no timeouts of either kind. 0x22 replies average 9 ms (at most 20), Mode 0x01 5–6 ms (at most 16), faster than the model. Every frame came 40 ms apart by device time (35–45 ms), with no sequence gaps, and every polled field was valid in every frame. RPM changed in about 90% of frames.
- **Boost from `4205` under load:** a full-pedal pull in 3rd gear rose from about 5 kPa to a plateau of 86–88 kPa (about 0.87 bar) from 2,600 to 3,500 rpm, and fell away when the pedal lifted. It behaves like boost. At full pedal, throttle (`4600`) read 50–69%, not near 100%; whether that's the real opening or a scaling still to check is open.
- **The sit:** the device stayed in WaitingForVehicle, probing the silent port every 5 s (300 probes, none acknowledged). When the bus woke, the DME didn't answer until the engine started, about 96 s later; then everything started within 0.3 s. The device had a power-on reset (not a brownout) about 30 s after the first drive's report, as the engine stopped: most likely the carrier's latching power switch, which is sensitive enough that a touch can cut power for a moment, not the car.

## Open questions

- **One request in flight across all ECUs, or one per ECU?** One across all is the proposal: on the M2 the gateway takes one diagnostic request per 10 ms whichever ECU it's for, and the cap is simpler that way.
- **A schedule that fits after a fall back.** If the skipped-turn counts show fast channels losing too many turns after a multi-PID or 0x22 fall back, the builder can take a limit on requests per tick (about 4 per 50 ms on the M2) and rebuild the schedule at the fall back, so it fits instead of dropping requests every tick. It only changes where channels land, so the sending above stays as it is. Not built until a car needs it.
- **"Response pending" (NRC 0x78) without end.** Each 0x78 restarts the request's 50 ms wait and counts as a reply, so an ECU that sent nothing else would hold the one request in flight indefinitely: polling stalls, values go stale, and the car is never found lost. Never seen; left until a car does it (decided 2026-12-05). The fix then: cap a request's total wait (about 1 s) and count 0x78s in the D report.
- **Saving the binding as one value.** `ProfileStore::save` writes `profile`, then `vin`, each committed on its own. A power cut between them can mix a new profile with the old car's VIN only when re-binding from one bound profile to another, so only once there are two besides `obd2`. Left until a second bindable profile is added (decided 2026-12-05). The fix then: one key holding both (`bmw-f87 WBS...`), with `load` reading the old two keys once so a bound device keeps its binding.
