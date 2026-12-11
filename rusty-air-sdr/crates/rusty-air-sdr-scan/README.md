# rusty-air-sdr-scan

Scanning and automation for RustyAirSDR: scan lists, the scanner, sweeps, the scheduler, triggers, watchlists and alerts, automation
rules, "auto" signal parameter detectors and the trunk pool.

Platform package `scan` (number 2): see [docs/PLATFORM_PLAN.md](../../docs/PLATFORM_PLAN.md). The panels are in
`crates/rusty-air-sdr-app/src/panels/scan.rs` (menu group `Scan`): Scanner, Sweep, Scheduler, Watchlists, Rules, Triggers.

Licence: GPL-3.0-or-later. Based on OnAir by Kristijonas Adomaitis - https://on-air.dev

## Parts

| Module | What it does | C++ source |
|---|---|---|
| `lists` | Scan lists: single frequencies and stepped ranges, CSV import. | `scan/scan_lists.cpp` |
| `lockout` | Automatic lockout of channels that open with no proof (ageing schedule), permanent and timed lockouts, the noise guard. | `scan/lockout.cpp` |
| `scanner` | `ScannerTap` (`SPECTRUM \| STATUS \| STATE`): tune, settle, listen, hold, hang, dwell, priority visits, hits. It sends `SetCenter` / `SetOffset` / `SetMode` through `TapCtx::send`. | `engine/scanner.cpp`, the retune-and-listen part of `fastscan/hunt.cpp` |
| `hitlog` | The hit log: JSON lines with rotation, CSV export. `HitWriter` writes on its own thread. | `scan/hit_log.cpp` |
| `sweep` | `SweepTap`: steps the centre, averages the engine's spectrum frames per step, joins them on one bin grid, noise floor, signal finder, signal log, CSV files, sweep compare. | `sweep/sweep.cpp`, `sweep_io.cpp`, `panorama.cpp` |
| `fastscan` | The scan of a range ("390-600", "Whole span"): `FastScanTap` (`IQ \| STATE`) steps the centre, drops the settle samples, averages its own FFTs per step, keeps current / average / max / min / floor traces with coverage, finds channels over the floor (hit tracker, confirmation, spur / image / DC flags, rough type), lockout and priority. The UI uses `FastScanHandle` (commands in, `FastScanSnapshot` out). | `fastscan/plan.cpp`, `floor.cpp`, `hits.cpp`, `qualify.cpp`, `profile.cpp`, `radio_caps.cpp`, the per-step part of `scanner.cpp` |
| `sched` | Scheduler: once, every N seconds, daily, weekly, cron; overlap, missed runs, disk guard, file names, JSON. `SchedRunner` runs it on its own thread with the wall clock. | `sched/sched.cpp` |
| `trigger` | Record-on-decode rules, the clip planner, the oldest-first disk limit, SigMF annotations. | `trigger/trigger.cpp` |
| `watchlist` | Aircraft, ships, APRS calls, frequencies and words; alerts with rate limit, cooldown and quiet hours; ntfy / Telegram / webhook requests are built (not sent). | `watchlist/watchlist.cpp` |
| `event`, `expr`, `automation` | The normalised event, the condition language (a small evaluator with hard limits) and the rule engine. `AutoRunner` runs it on its own thread. | `automation/rules.cpp`, `engine.cpp`, `expr.cpp`, `event.h` |
| `autoparam` | FSK tone pairs, FSK baud, multi-tone comb, readable text fraction. | `autoparam/autoparam.cpp` |
| `trunkpool` | Channel plan (P25 identifier table, CSV), access list, device roles, single-radio time slices, call state machine, preemption, device loss, call log. Receive only; encrypted calls are logged and never followed. | `trunkpool/chanplan.cpp`, `adapters.cpp`, `pool.cpp`, part of `one_radio.cpp` |
| `util` | Civil dates, CSV fields, the wall clock. | |

Threads: the taps run on the engine thread and do only short work. The hit writer, the scheduler and the rule engine have their own
threads. All queues are bounded; a full queue drops the item and counts it.

## Dependencies

`rusty-air-sdr-core`, `rusty-air-sdr-engine`, `crossbeam-channel`, `serde`, `serde_json`, `rustfft`, `regex` (MIT or Apache-2.0). No C libraries, no
`unsafe`.

## Tests

`cargo test -p rusty-air-sdr-scan`. Each module has known-answer tests. Nothing needs a radio or the network.

* Fast scan: a fake engine loop retunes a simulated band with tones at known frequencies over 4 steps; the tones are found within
  one bin, the trace covers the range, stop tunes back; a source that does not retune; lockout and priority. One test runs the
  real engine on the simulated radio (`bandsim` driver of `rusty-air-sdr-sdr`).
* Scanner and sweep: a fake engine loop calls `Tap::event` with made-up spectrum, status and state events and checks the commands
  (retune, offset, mode), the squelch, dwell, hang and settle times, priority visits, lockouts and the joined sweep trace.
* Lockout: three empty opens lock, the ageing schedule, a proven open clears, timed and permanent locks, the noise guard.
* Lists: CSV parse, range stepping, the channel limit.
* Hit log: write, rotate, read back, CSV.
* Scheduler: cron parsing and next run times, daily and weekly jobs, overlap rules, missed runs, the disk guard, JSON round trip.
* Expressions and rules: operators, units, functions, limits, cooldown, limit per hour, time window, geofence, actions.
* Triggers, watchlists, autoparam, trunk pool: matches, clip windows, alert limits, FSK pairs and baud on synthetic audio, grants,
  preemption and device loss.

## Not ported

* `scan/learn.cpp`, `learnwire.cpp` (learn mode), `spur_db.cpp` (spur database), `trace.cpp`, `radio_pool.cpp`, `log_view.cpp`.
* From `fastscan/`: the HackRF firmware sweep (`fwsweep`), the floor file, fast-scan recording, "name new signals", the smart
  revisit order, the measured settle time (`calibrateSettle`). The hunt (`hunt.cpp`) is the `scanner` part.
* `sweep/station_health.cpp`, `sweep/survey.cpp`.
* `sched/recmgr.cpp` (the recording manager). The scheduler asks the panel to tune; recording needs the `audio` package.
* `automation/catalog.cpp`, `recipes.cpp`, `script.cpp`; the `run` action (start a program) is always refused. `json_mini.cpp` is
  replaced by `serde_json`.
* `watchlist/plane_alert.cpp` (the plane-alert database).
* `trunkpool/capture_voice.cpp`, `cc_health.cpp`, `coverage.cpp`, `recorder.cpp`.
* Push alerts and webhooks are built but not sent: they need the HTTP client of the `net` package.
* Trigger clips are planned but not saved: they need the IQ ring of the `audio` package.
* Scan lists from memories and band plans: they need the `store` package.
