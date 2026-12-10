# rusty-air-sdr-tools

Analysis tools that work on captured IQ. Platform package `tools` (see
[docs/PLATFORM_PLAN.md](../../docs/PLATFORM_PLAN.md)). The panels are in
`crates/rusty-air-sdr-app/src/panels/tools.rs` (menu Tools).

Each tool works on an `IqClip`: IQ that the `CaptureTap` copied from the engine
(a bounded queue; a full queue drops the block and counts it), or IQ from a file
(raw, WAV, SigMF). Long work runs on a `Job` thread, never on the engine or the
UI thread. A panic in a job gives an error text, not a crash.

## Modules

| Module | What it does | C++ it replaces |
|---|---|---|
| `capture` | The engine tap (source or channel IQ), the bounded buffer, load from a file, save as SigMF. | `signallab` capture parts, `doctor` clip |
| `job` | One closure on its own thread, the result taken without waiting. | - |
| `util` | FFT (rustfft), Welch spectrum, mixer, channeliser, percentiles, a deterministic random generator. | parts of each tool |
| `signallab` | Blind analysis of an unknown digital signal: channel, modulation class, symbol rate (four methods), symbol recovery, line code and descramblers, frames and sync, checksum search, fields, JSON / CSV / hex / mode JSON export. | `core/src/signallab` |
| `protolab` | Packet protocol workbench: bursts, demodulators, baud rate, bit slicer, line code, preamble and sync, bytes, CRC catalogue and CRC solver, fields, protocol JSON and rtl_433 flex spec. | `core/src/protolab` |
| `doctor` | Reception doctor: overload, weak signal, off-centre signal, rate too narrow, adjacent interferer, drops, DC spike, I/Q image, wrong mode; one-click fixes; decode progress; when to open by itself; clip of a failed signal; antenna and gain coach. | `core/src/doctor` |
| `selfcal` | Frequency self-calibration: tone meter (acquisition FFT and block phase fit), FM stereo pilot meter, errors from other decoders (cell, GPS), combination with outlier rejection, history per radio with drift, the dialog stages, the live feed, the reference lists (FM, ATSC, DVB-T, DAB, GSM, time signals, AM), averaging, sanity limits, quick check, drift track. | `core/src/selfcal` |
| `df` | Direction finding for a coherent array: UCA / ULA / custom arrays, covariance, forward-backward averaging, spatial smoothing, Bartlett, Capon, MUSIC, root-MUSIC, correlative interferometer, MDL source count, element calibration, LCMV beam weights, circular statistics. | `core/src/df/df.cpp` |
| `df::position` | Position fix from bearing lines: Stansfield, maximum likelihood (Gauss-Newton), RANSAC rejection of bad lines, 95 % ellipse and CEP, Vincenty geodesics, one line with a range prior. | `core/src/df/position.cpp` |
| `rfi` | Interference hunter: spur and hump finder, comb fit, source rules (switching supply, LED lamp, powerline, clock leak), baseline monitor with alerts, walk meter with CSV / GPX, NMEA parser. | `core/src/rfi/rfi.cpp` |
| `fingerprint` | RF fingerprint of an NFM / WFM / AM transmitter: channel filter, carrier offset and drift, keying transient, deviation, pre-emphasis, hum, WFM pilot, wideband spurs and I/Q image, comparison score, library. | `core/src/fingerprint` |

## Panels

IQ capture, Signal Lab, Protocol Lab, Reception doctor, Frequency calibration,
Interference hunter (reads the engine spectrum; monitor and walk), Direction
finding: position fix.

## Tests

`cargo test -p rusty-air-sdr-tools`. All tests use synthetic signals with known answers
and a deterministic random generator; nothing needs a radio or the network.

* capture: tap arming, bounded queue drops, file load and SigMF round trip.
* signallab, protolab: the generators of the C++ `gen.cpp` harnesses (OOK, FSK,
  GFSK, PSK, QAM, Manchester, NRZI, whitening, CRC catalogue) through the
  pipelines give the expected modulation, rate, sync, CRC and fields.
* doctor: each finding on a made-up capture; progress and auto-open rules.
* selfcal: a 10 MHz carrier with +12.5 ppm and -33 ppm (error < 0.05 ppm), an FM
  station with +20 ppm through the live path (error < 0.5 ppm), combination,
  store, wizard, the reference tables.
* df: Jacobi eigen decomposition against a known matrix, all four estimators on
  a 5-element UCA (error < 1.5 deg), MUSIC with two sources and MDL, root-MUSIC
  on a ULA, element calibration, beam nulls, circular statistics.
* df::position: Vincenty's own test case (Flinders Peak - Buninyong, error
  < 1 cm), a three-station fix (error < 5 m), a bad fourth line rejected, the
  range prior.
* rfi: a 65 kHz comb (switching supply) and a 25 MHz clock leak, a powerline
  hump with notches on the amateur bands, the monitor (learn, alert, floor rise,
  clear), the walk meter and its exports, NMEA GGA / RMC with checksums.
* fingerprint: a keyed NFM carrier (offset, deviation, rise time, chirp, hum),
  the same transmitter against another one (score), the channel path from a
  1 Msps clip, a WFM pilot (level and 0.3 Hz error).
* Bad input (empty, NaN, too short) does not panic in any module.

## Changes from the C++

* `selfcal::Store`, `LiveCal`: no mutex; the caller keeps one per thread.
* `fingerprint::Library` is kept as JSON, not the C++ key=value text.
* `df::eigh` does the Jacobi rotation on two rows and columns, not a full matrix
  product per rotation (same result, n times faster).
* `rfi::Walk` keeps at most 100 000 readings; the monitor log is bounded.

## Not ported

* `df`: `beam.cpp`, `group.cpp`, `rtl_group.cpp`, `source.cpp`, `rfcam.cpp`
  (the multi-channel coherent source: it needs a driver of the `sdr` package for
  KrakenSDR / several RTL-SDRs that share a clock). The DF algorithms are ready
  for it; the panel only does position fixes.
* `rfi/display_emission.cpp` (TEMPEST-like display emission view).
* `fingerprint` Watcher (the log of each transmission on a channel).
* `autodet` (TV and digital voice standard detection).
* `radar/passive.cpp` (passive radar), `ros/ros_detect.cpp`, `railway/*`,
  `smart5/*` (27 small monitors), `image/*` (enhance, GIF loop, JPEG 2000),
  `dsp/imgproc*`, `dsp/wxstudio*`.

## Tools that should be modes

These read a live stream and give decodes, tables or images, so they fit the
`Receiver` trait better than a tool panel:

* `autodet`: "TV (auto)" and "Digital voice (auto)" (find the standard, then
  switch to its mode).
* `railway`: a receiver of railway telemetry (it has a modem, a protocol and a
  generator).
* `ros/ros_detect`: a ROS (HF digital mode) detector.
* `radar/passive`: a passive radar range-Doppler image (needs two channels).
* `fingerprint` Watcher: logs each transmission on one channel (a measurement
  receiver like the meters).
* Most of `smart5` (FM watchdog, AM carrier health, meteor rate, GNSS S4 and
  multipath, sun outage, VITS): they are measurement receivers.

## Licence

GPL-3.0-or-later. New dependencies: none beyond the workspace (`rustfft`,
`num-complex`, `crossbeam-channel`, `serde`, `serde_json`, `log`: MIT or
Apache-2.0).
