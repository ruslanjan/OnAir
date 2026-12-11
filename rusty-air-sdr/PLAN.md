# RustyAirSDR: the plan of the first slice (history)

> **This is the plan of December 2026 for the first ten modes, kept as the record of the design decisions.** It is not
> the state of the port. Sections 1, 3, 5 and 7 describe that first slice: since then the other modes, TV, the USB radio
> drivers, transmit, the scanner and the tools were added, and the workspace grew from 7 crates to the crates in
> `crates/` and `modes/`.
>
> * The state of every mode, and how far each is proven: [PORT_STATUS.md](PORT_STATUS.md). The port is experimental.
> * What is not yet checked on real signals and hardware: [../REAL_WORLD_CHECKLIST.md](../REAL_WORLD_CHECKLIST.md).
> * The plan of the parts that are not modes: [docs/PLATFORM_PLAN.md](docs/PLATFORM_PLAN.md).
> * This folder is not self-contained: the modes use the protocol crates of [`../rust/`](../rust/) (`rust/rusty_air_sdr_*`) as
>   path dependencies. That folder is a Cargo workspace of its own with its own tests (`cd rust && cargo test --workspace`).
>   A build of `rusty-air-sdr/` does not change the C++ app under `legacy/`.

Status of the first slice (2026-12-07): done, 174 tests passed at that time, clippy clean.

## 1. Scope

The C++ app is about 760,000 lines in `core/`, 215,000 lines in `app/` and 409 modes (now in `legacy/core/` and `legacy/app/`). One session cannot port all of it.
This port is a **vertical slice**: a complete, working Rust app from the radio to the screen, with a small set of modes.
The architecture lets you add more modes one at a time, with the same `Receiver` and `Generator` traits.

In the slice:

| Area | In the slice |
|---|---|
| Sources | IQ files (cu8, cs8, ci16, cf32, two-channel WAV, SigMF), rtl_tcp client, built-in test signal of each mode |
| Engine | one analysis thread, channel mixer, resampler, spectrum, receiver, audio output |
| Modes | FM broadcast (mono, stereo, RDS name), NFM, AM, USB, LSB, AIS, ADS-B, POCSAG, ACARS, APRS |
| UI | egui app: source and mode controls, spectrum, waterfall (click to tune), decode table, status bar, About screen |
| CLI | `rustyairsdr-cli`: decode an IQ file or a test signal, print JSON lines |

Not in the slice (later work at that time; see the note at the top): TV (DVB-T/T2, ATSC, ISDB-T, DAB), the other ~395 modes, USB radio drivers (HackRF, Airspy, SDRplay, ...),
transmit, map tiles, scanner, transcripts, Android and iOS.

## 2. Port as-is or replace

| Part | Decision | Why |
|---|---|---|
| Protocol layers in `rust/rusty_air_sdr_*` (AIS, ADS-B, POCSAG/FLEX, ACARS, AX.25) | **Reuse as path dependencies** | Already safe Rust with golden tests. No FFI needed. |
| Dear ImGui UI (`app/`) | **Replace** with `egui` / `eframe` 0.38 | Same immediate-mode model, so the screens map one to one. Pure Rust, typed widget IDs (ImGui ID collisions were a repeated bug). |
| ImGui plots (`app/plot.cpp`) | **Replace** with `egui_plot` 0.39 and an egui texture for the waterfall | Kept own code only for the waterfall. |
| Metal / OpenGL backend (`gfx.h`) | **Replace** with eframe `glow` backend | One backend on all desktops. |
| FFT, vDSP, own SIMD kernels | **Replace** with `rustfft` 6.4 | Auto SIMD (AVX, NEON), no per-platform code. |
| Filters, resamplers, demodulators (`core/src/dsp`) | **Port** to `rusty-air-sdr-dsp`, simplified | Small, well-known algorithms. |
| Receivers (`core/src/<mode>/*_rx.cpp`) | **Port** the algorithms, rewrite the code | The C++ mixes state, locks and UI hooks. |
| Generators (`*_gen.cpp`) | **Port** | The tests need them. |
| miniaudio | **Replace** with `cpal` 0.18 | Rust-native audio output. |
| Engine threads, ring buffer, locks | **Replace** with `crossbeam-channel` 0.5, `rtrb` 0.4 (the audio ring) and an `Arc<Snapshot>` | No shared locks between UI and engine. |
| Settings storage (`platform.h`) | **Replace** with eframe persistence (`serde`) | |
| File dialogs | **Replace** with `rfd` 0.18 | |
| CLI argument parsing | **Replace** with `clap` 4.6 | |
| librtlsdr / USB drivers | RTL-SDR: **replace** librtlsdr with `rust/rusty_air_sdr_usb` over `nusb` 0.2.9 (`rusty-air-sdr-source/src/rtlusb.rs`); others later | Tested against `rusty_air_sdr_usb`'s fake dongle only; no hardware here. |

Crate versions were checked on crates.io on 2026-12-07. Edition 2024, Rust 1.95 or later (eframe 0.38 needs 1.95).

## 3. Crates

```
rusty-air-sdr/
  crates/rusty-air-sdr-core    types and traits: ModeId (a string key), ModeInfo, GROUPS, Decode, Receiver, Generator, Source,
                       RxOutput (decodes, audio, images, text, tables), Param, RxStatus, ATTRIBUTION
  crates/rusty-air-sdr-dsp     FFT spectrum, FIR design, decimator, resampler, NCO/mixer, FM/AM/SSB demod, AGC, PLL, clock recovery
  crates/rusty-air-sdr-source  IQ file reader, SigMF, rtl_tcp client, test-signal source
  crates/rusty-air-sdr-modes   one module per mode: receiver + generator + tests, each with `pub const MODES: &[ModeDef]`;
                       `registry.rs` lists the modules (the only list of modes)
  crates/rusty-air-sdr-engine  engine thread, audio output
  crates/rusty-air-sdr-app     egui app (binary `rustyairsdr`)
  crates/rusty-air-sdr-cli     headless receiver (binary `rustyairsdr-cli`)
```

Mapping of the C++ files:

| C++ | Rust |
|---|---|
| `core/src/engine/engine*.cpp` | `rusty-air-sdr-engine/src/` |
| `core/src/source/iq_file.cpp`, `sigmf`, `rtl_tcp` | `rusty-air-sdr-source/src/` |
| `core/src/dsp/*` | `rusty-air-sdr-dsp/src/` |
| `core/src/fm/fm_rx.cpp`, `fm_gen.cpp` | `rusty-air-sdr-modes/src/fm.rs` |
| `core/src/ais/ais_rx.cpp`, `ais_phy.cpp`, `ais_gen.cpp` | `rusty-air-sdr-modes/src/ais.rs` |
| `core/src/adsb/adsb_demod.cpp`, `adsb_rx.cpp`, `adsb_gen.cpp` | `rusty-air-sdr-modes/src/adsb.rs` |
| `core/src/pager/pager_rx.cpp`, `pager_gen.cpp` | `rusty-air-sdr-modes/src/pocsag.rs` |
| `core/src/acars/acars_rx.cpp`, `acars_gen.cpp` | `rusty-air-sdr-modes/src/acars.rs` |
| `core/src/packet/packet_demod.cpp`, `packet_rx.cpp`, `packet_gen.cpp` | `rusty-air-sdr-modes/src/aprs.rs` |
| `app/main.cpp`, `ui/*`, `toolbar*.cpp`, `plots.cpp` | `rusty-air-sdr-app/src/` |

## 4. Bugs to fix by design

From the git history of `main` (fix commits of the 5.0 cycle):

1. **The UI and the receiver wait on each other** (for example "the Cospas-Sarsat telemetry poll no longer waits for the receiver").
   Fix: the engine publishes an immutable `Arc<Snapshot>`; channels are bounded and drop the oldest item. No lock is shared.
2. **ImGui ID collisions** ("CC1101 widgets get their own ImGui IDs", "language-independent ID"). Fix: egui IDs from typed `Id::new((mode, field))`, never from translated text.
3. **Unbounded queues and schedulers** ("bound the FT8 slot scheduler"). Fix: every queue has a fixed limit and a drop counter.
4. **Radio control calls that fail once lose the channel** ("try a failed control call once more"). Fix: the `Source` returns `Result`; the engine retries with back-off and shows the error.
5. **Decoders that accept impossible data** (VDL2 positions that need an impossible speed). Fix: `Decode::at` refuses out-of-range positions; receivers check CRC before output.
6. **Crashes on bad input**. Fix: no `unwrap` on input data, no panics; every receiver has a test with random, NaN and empty input.
7. **Drawing while the window is hidden or locked**. Fix: eframe repaints only on request; the app asks for a repaint only when a new snapshot exists.
8. **Pre-existing test failure** in `rust/rusty_air_sdr_mesh` (`cargo test` does not compile). Not used by this port; reported only.

## 5. Work split (parallel agents)

Phase 1: `rusty-air-sdr-dsp`; `rusty-air-sdr-source`; `rusty-air-sdr-engine` + `rusty-air-sdr-cli`; `rusty-air-sdr-app`.
Phase 2: modes in three groups: (FM, NFM, AM, SSB), (AIS, APRS), (ADS-B, POCSAG, ACARS).
Phase 3: integration, `cargo clippy`, `cargo test`, run the app headless for a screenshot.

Each mode must have: a generator, a receiver, and a test that sends the generator output with noise through the receiver and checks the decodes.

## 6. Licence

GPL-3.0-or-later with the attribution term of `ADDITIONAL-TERMS.md`. The About screen shows `rusty_air_sdr_core::ATTRIBUTION`.

## 7. Result of the first slice

* All ten modes decode their test signals through the whole engine, also from 2.4 MS/s cu8 files at an offset (`rusty-air-sdr-cli/tests/e2e_file.rs`).
* Sensitivity (from the mode tests): AIS 100 % at Eb/N0 12 dB; APRS 100 % at 10 dB CNR; ADS-B 90 % at 20 dB; POCSAG all pages at 0 dB;
  ACARS all blocks at 4 dB; RDS PS from 11 dB.
* Engine load (release, 2.4 MS/s, idle receiver): 6 to 12 % of one core.
* Not ported in these modes: RDS error correction and EBU character sets. FLEX is its own mode (`flex`); the C++ APRS row has
  no 9600 Bd. See each module's header comment.
* Modes are registered (`rusty_air_sdr_modes::registry`), so all 409 C++ modes can be ported in parallel, one module each; see README.md
  "Adding a mode" and PORT_STATUS.md.
* Next steps: a real-hardware test of the RTL-SDR USB source, other USB radios, audio-device selection, a map panel, then more modes
  (DMR, P25, TETRA, DAB) reusing the other `rust/rusty_air_sdr_*` protocol crates.
