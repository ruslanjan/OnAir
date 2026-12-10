# RustyAirSDR: platform plan

The modes are done (see `PORT_STATUS.md`). This plan covers the platform: the C++ code that is not a mode.

## 1. The shared hooks (done)

* `rusty-air-sdr-core`: `Receiver::flush` (end of a file source), `RetuneRequest` (a receiver or tap asks the engine to retune), `Station`
  (the shared receiver position and call sign), `Sink` (an IQ output for transmit).
* `rusty-air-sdr-engine/src/tap.rs`: `Tap`, `TapMask`, `TapEvent`, `TapCtx`, `TapId`, `DecodeInjector`. A package attaches a tap to get decodes,
  audio, IQ, spectrum, status or state, and sends engine commands through `TapCtx::send`. Decodes from other threads go back through the
  `DecodeInjector`.
* `rusty-air-sdr-sdr`: `list_devices`, `open`, `open_sink`, `DeviceInfo`.
* `rusty-air-sdr-app/src/panels/`: the `Panel` trait, `PanelCtx`, `PanelGroup`, and one file per package with `pub fn panels()`.
* The stub crates of section 3 exist and are in the workspace.

## 2. Dropped

* Android and iOS apps, Android USB file descriptors (`usb_fd*`).
* Drivers that need closed vendor SDKs or large C/C++ libraries (section 4).
* Per-mode custom ImGui screens: the generic outputs (decodes, tables, images, text, audio) show every mode.

## 3. Work packages

Each package owns its new crates and one panel file. Package names are also the panel file names.

| # | Package | C++ folders | Crates | Panel file | Scope |
|---|---|---|---|---|---|
| 1 | `store` | results, session, msgdb, presets, backup, channels, bandplan, export, sessionmodes, packs, pstore | `rusty-air-sdr-store` | `panels/store.rs` | Decode history and sessions on disk, memories and channel DB, band plans, presets, exports, backup, data packs. |
| 2 | `scan` | scan, fastscan, sweep, sched, trigger, watchlist, automation, autoparam, trunkpool, engine/scanner | `rusty-air-sdr-scan` | `panels/scan.rs` | Scanner and sweeps as taps that retune, scheduler, triggers, watchlists and alerts, automation rules. |
| 3 | `net` | net, mcp, integrations, wirecap, server/, engine/http_web, results/web_* | `rusty-air-sdr-remote` | `panels/net.rs` | Remote API and web server (`rustyairsdr-server` binary), rtl_tcp share server, feeds and uploads, MCP, MQTT, Wireshark. |
| 4 | `geo` | geo, prop, map, airports, track, station | `rusty-air-sdr-geo`, `rusty-air-sdr-prop` | `panels/geo.rs` | Map panel with decode positions and tracks, tiles, passes and Doppler, propagation, airports. |
| 5 | `audio` | audio, voice, ssbconv, transcribe, codec, voicekeys, kaalvoice, source/iq_record, source/time_machine | `rusty-air-sdr-audio`, `rusty-air-sdr-voice` | `panels/audio.rs` | Audio devices, audio and IQ recorder (taps), time machine, clean-up, voice monitor, clips, transcripts frame, codec registry, voice keys. |
| 6 | `sdr` | source (drivers, rig, rotator, mount, gain), esp32, engine/device_claims | `rusty-air-sdr-sdr`, `rusty-air-sdr-rig` | `panels/sdr.rs` | USB and network radio drivers behind `rusty_air_sdr_sdr::open`, gain helpers, rig / rotator / mount control. |
| 7 | `tools` | df, rfi, selfcal, doctor, signallab, protolab, fingerprint, autodet, radar, image, smart5, ros, railway, dsp/imgproc, dsp/wxstudio | `rusty-air-sdr-tools` | `panels/tools.rs` | Analysis tools on captured IQ: Signal Lab, Protocol Lab, reception doctor, self-calibration, RFI hunter, DF algorithms, fingerprint, standard detection, image enhance. |
| 8 | `ham` | ham, winlink, echolink, packet/aprs_board, antd, ease, badges | `rusty-air-sdr-ham` | `panels/ham.rs` | Logbook, DXCC, spots, contests, keyer, Winlink, EchoLink, APRS board, antenna designer, repeaters. |
| 9 | `tx` | tx | `rusty-air-sdr-tx` | `panels/tx.rs` | TX sessions, payloads from mode generators, DTMF, voice TX, IQ file and network sinks, measurements, safety checks. |
| 10 | `wide` | engine (secondary, channelizer, widespan, wide_*, multitv, vfo, quality, sig_ident, sig_known, transponders), dsp extras | `rusty-air-sdr-wide` | `panels/wide.rs` | More receivers from one source (an IQ tap feeds a channeliser and N receivers on their own thread; decodes go back through the `DecodeInjector`), signal identification, DSP extras. |

The packages do not depend on each other's crates, with these exceptions (use only the public API, and only when the other package is
merged): `tx` may use `rusty_air_sdr_sdr::open_sink`; `scan` may use `rusty-air-sdr-store` for hit logs; `geo` may read `rusty-air-sdr-store` tracks. Until then,
keep a small local type and report the link.

### Per-package details

**1. store.** Format: JSON lines files per day and session, and an index; choose a pure-Rust embedded database (for example `redb`) only if
a plain file is not enough. Hooks: a decode tap writes decodes on a store thread; `Station` for exports. Panels: History (search, filter,
export), Sessions, Memories (recall with `PanelCtx` tune and mode), Band plans. Tests: write and read back 100 000 decodes, retention, a
damaged file, import of the C++ memory JSON and CSV formats, band plan validation, CSV / KML / GPX output.

**2. scan.** The scanner is a tap with `SPECTRUM | STATUS | STATE`: it decides the next frequency and sends `SetCenter` / `SetOffset` /
`SetMode` through `TapCtx::send`. Sweeps: a tap that steps the centre and joins the spectrum frames. Scheduler: a thread with a clock.
Watchlists: a decode tap, alerts in the panel. Tests: a fake engine loop (call `Tap::event` with made-up events, check the commands), cron
parsing, rule expressions, lockout, dwell and hang times.

**3. net.** One crate, `rusty-air-sdr-remote`, with a library and the `rustyairsdr-server` binary (a headless engine). Prefer blocking threads and small
pure-Rust crates (`tiny_http` or `axum`; `tungstenite` for WebSocket; `rumqttc` for MQTT; `rustls` for TLS; check versions). Taps: decodes
for feeds and MQTT, IQ for the rtl_tcp share server. Tests: the API on a loopback port, feed formats against the C++ test vectors in
`tests/`, MCP JSON-RPC requests, pcapng output read back.

**4. geo.** Map panel: check if `walkers` (an egui map widget) supports egui 0.38; else draw tiles with egui. Tile cache on disk, no tile
download without the user's consent (a setting, off by default). Passes: a pure-Rust SGP4 crate (`sgp4` is already in the workspace).
Propagation: port the ITU tables as Rust consts. Tests: locators, a known ISS pass, P.533 values against the C++ test outputs, airport
search.

**5. audio.** `cpal` for devices. The recorder is a tap (audio or IQ) that writes on its own thread (SigMF for IQ through
`rusty_air_sdr_source`'s writer). The time machine is an IQ tap with a bounded ring. Tests: write and read WAV and SigMF, ring bounds, segmenter
and callsign reader on fixed text, voice key matching.

**6. sdr.** See section 4. `rusty_air_sdr_sdr::{list_devices, open, open_sink}` keep their signatures. `rusty-air-sdr-rig`: rigctld and rotctld TCP
clients, Icom CI-V and Kenwood CAT over a serial port (`serialport` crate if pure enough; else report). Tests: each protocol against a
fake device (as `rust/rusty_air_sdr_usb` does for the RTL-SDR), sample conversion, rate choice, reconnects.

**7. tools.** Each tool works on IQ that a tap captured (a bounded buffer) or on an IQ file, and shows its result in its panel. Tools that
are really receivers may also be offered as modes later (report them). Tests: each pipeline on synthetic signals with known answers (the
C++ `gen.cpp` harnesses of signallab and protolab).

**8. ham.** Logbook in ADIF (read and write), DXCC from the C++ data, a keyer that sends CW through `rusty-air-sdr-tx` later. Winlink and
EchoLink need network access: tests use local fake servers only. Tests: ADIF round trip, DXCC lookups, B2F / LZHUF against C++ vectors,
GSM 06.10 against test vectors.

**9. tx.** See section 5. Tests: payloads from each mode generator decode in the matching receiver; DTMF; the safety checks refuse
out-of-band, too long and unlicensed transmissions; IQ file sink output.

**10. wide.** A tap with IQ copies blocks into a bounded queue; a worker thread channelises and runs receivers from
`rusty_air_sdr_modes::registry`; decodes go back through the `DecodeInjector`. The panel lists the channels (frequency, mode, level, last decode).
Tests: three test signals at three offsets in one IQ stream give the decodes of all three; a full queue drops and counts; a receiver
panic removes only that channel.

## 4. Radio drivers (`sdr`)

| C++ source | Decision | Why |
|---|---|---|
| `hackrf_usb.cpp`, HackRF sources | Port over `nusb` (RX and TX) | Open USB protocol; the C++ already has a native driver. |
| `source_airspy.cpp`, `source_airspyhf.cpp` | Port over `nusb` | Open protocol; re-implement, no C library. |
| `rx888_usb.h`, `source_rx888.cpp` | Port over `nusb` | Native in C++. The FX3 firmware image is a file the user gives (licence). |
| `mirics_usb.cpp`, `mirics_regs.cpp` | Port over `nusb` | Native in C++ (MSi2500 / MSi001 clones). |
| `source_rtlsdr.cpp`, RTL variants | Done | `rusty-air-sdr-source/src/rtlusb.rs` with `rust/rusty_air_sdr_usb`; variants (Blog V4, direct sampling) as `Device` drivers. |
| `source_spyserver.cpp`, `source_sdrpp.cpp`, `openwebrx_proto.h`, `source_kiwisdr.cpp`, `source_tci.cpp`, `source_hpsdr2.cpp`, `source_hermeslite2.cpp`, `source_iqstream.cpp`, `netradio.cpp`, `nettuner.cpp` | Port | Network protocols; `rust/rusty_air_sdr_net` has the SpyServer and rtl_tcp parts. |
| `source_audio.cpp` | Port with `cpal` | Sound-card IQ. |
| `source_hamlib.cpp`, `hamlib_rig.cpp`, `rig_*`, `rotator.cpp`, `mount_*` | Replace (`rusty-air-sdr-rig`) | rigctld / rotctld network protocols and own CAT; no Hamlib C library. |
| `gain*.cpp`, `autogain*.cpp`, `agc.cpp`, `optimise.cpp`, `margin.cpp` | Port | Pure logic. |
| `bluefile.cpp`, `synth_group.cpp`, `synth_media.cpp`, `diversity_source.cpp` | Port | File format and combined sources. |
| `source_soapy.cpp` | Drop | SoapySDR is a C++ library. A SoapyRemote network client may come later. |
| `source_usrp.cpp`, `source_limesdr.cpp`, `source_bladerf.cpp`, `source_plutosdr.cpp` | Drop for now | Large C/C++ vendor libraries. PlutoSDR over the iiod network protocol may come later. |
| `source_sdrplay.cpp`, `source_signalhound.cpp`, `source_rsa.cpp`, `source_spectran.cpp`, `source_g33ddc.cpp`, `source_fobos.cpp`, `source_perseus.cpp`, `source_nrspst.cpp`, `source_rfnm.cpp`, `source_hydrasdr.cpp` | Drop | Closed vendor SDKs, or firmware with an unclear licence. |
| `source_icom.cpp`, `icom_r8600.cpp` | Later | Needs the Icom IQ USB protocol; check if it is open. |
| `usb_fd*.cpp`, `rtl_fd_shim.h`, `fd_path.h` | Drop | Android USB file descriptors. |

## 5. Transmit (`tx`)

Transmitting needs a licence. Keep every safety rule of the C++ (`ham_safety.cpp`, `tx_control.cpp`): transmit only to a dummy load or
an IQ file unless the user enables radio output; band and power limits by licence class; a station identification; a time limit; a stop
button that always works. No mode transmits by default. The `Sink` trait is the target; `rusty_air_sdr_sdr::open_sink` gives radios.

## 6. The app

* Each package adds panels only through `crates/rusty-air-sdr-app/src/panels/<package>.rs` (`pub fn panels()`). It does not edit `app.rs`,
  `panels/mod.rs`, the toolbar or the settings.
* Panel ids start with the package name (`store_history`). Settings of a panel go through `Panel` save / load (JSON text).
* A panel may use `egui`, `egui_plot` and `rfd`. It must not block: long work runs on the crate's own thread.

## 7. Order and merge

All packages can start at once. Merge order for the least conflict in `Cargo.lock`: sdr, audio, store, scan, wide, geo, tools, net, ham,
tx. The integrator runs the tests and `cargo clippy --workspace --all-targets -- -D warnings` after each merge.
