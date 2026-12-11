# RustyAirSDR: the Rust port (rusty-air-sdr)

<img src="assets/logo-256.png" width="96" alt="The logo of RustyAirSDR">

The code of RustyAirSDR, a separate Rust fork of OnAir SDR. Bug reports: https://github.com/ruslanjan/RustyAirSDR/issues.
Discord: https://discord.gg/yHdza54BAj.

A Rust port of OnAir: radio or file in, spectrum, waterfall, decodes and sound out.
**The port is experimental.** Most modes are proven only with the test signals of the program itself, not with real
signals or independent test vectors, and no mode is assessed as equal to its C++ mode:
[PORT_STATUS.md](PORT_STATUS.md) gives the evidence level of every mode and [../REAL_WORLD_CHECKLIST.md](../REAL_WORLD_CHECKLIST.md)
what is not checked yet.

The code is in two Cargo workspaces: the program in this folder (`crates/`, `modes/`), and the protocol crates in
[`../rust/`](../rust/) (`rust/rusty_air_sdr_*`: AIS, ADS-B, ACARS, pager, AX.25, DMR, P25, TETRA ...), which the modes use as path
dependencies. Each has its own tests (see "Check"). The design decisions of the first slice are in [PLAN.md](PLAN.md).
The C++ app is in [`../legacy/`](../legacy/README.md) and is not built: a path such as `core/src/x.cpp` in the docs and comments
of this folder means `legacy/core/src/x.cpp`.

![The DMR test signal: spectrum, waterfall and the call list](docs/screenshot-dmr.png)

## Build and run

Rust 1.95 or later. On Linux you also need the ALSA, xkbcommon and GL development packages (`libasound2-dev libxkbcommon-dev libgl-dev` on Debian / Ubuntu).

```
cargo run --release -p rusty-air-sdr-app                      # the window (binary `rustyairsdr`)
cargo run --release -p rusty-air-sdr-cli -- --list-modes
cargo run --release -p rusty-air-sdr-cli -- --mode ais --test-signal --duration 10 --json
cargo run --release -p rusty-air-sdr-cli -- --mode <id> --file rec.cu8 --rate 2.4e6 --param key=value --save-images out/
cargo run --release -p rusty-air-sdr-cli -- --mode adsb --file rec.cu8 --rate 2400000
cargo run --release -p rusty-air-sdr-cli -- --mode fm --file rec.cu8 --rate 2400000 --offset 500000
cargo run --release -p rusty-air-sdr-cli -- --list-rtl
cargo run --release -p rusty-air-sdr-cli -- --mode fm --rtl-usb 0 --center 100e6 --duration 30
```

The default build has all modes. For a single-board computer there is a small build with 14 modes (FM, NFM, AM, SSB, ADS-B, AIS, APRS, POCSAG, ACARS, DMR, P25, TETRA),
and you can select the mode groups that you want. The releases have `-lite` archives for Linux, also for 32-bit ARM (armv7). See [docs/BUILD_FEATURES.md](docs/BUILD_FEATURES.md).

```
cargo build --profile small --no-default-features --features lite -p rusty-air-sdr-cli   # the programs are in target/small/
```

Sources: built-in test signal of each mode, IQ files (`.cu8 .cs8 .cs16/.ci16 .cu16 .cf32/.fc32`, two-channel WAV, SigMF), rtl_tcp and an RTL-SDR on USB (own driver, no librtlsdr; Windows: install WinUSB with Zadig).

## Android and small screens

The same program runs on Android, with a phone layout (tabs at the bottom, touch gestures on the spectrum) and USB radios
through the USB service of Android. A narrow window on the desktop gets the same layout. Build:
`rusty-air-sdr/android/build-apk.sh`. See [docs/ANDROID.md](docs/ANDROID.md).

## Modes

The first modes of the port, as an example of the layers (all modes: [PORT_STATUS.md](PORT_STATUS.md)):

| Mode | Receiver | Protocol layer |
|---|---|---|
| FM broadcast | stereo, pilot PLL, de-emphasis, RDS PI / PS / RT | own |
| NFM, AM, USB, LSB | noise squelch, AGC, 300-3000 Hz audio | own |
| AIS | two channels, GMSK burst decoder with MLSE fallback | `rust/rusty_air_sdr_proto` |
| APRS | AFSK 1200 with a bank of slicers | `rust/rusty_air_sdr_ax25` |
| ADS-B | 2 MS/s, 4 MS/s interpolated slicer, CPR tracker | `rust/rusty_air_sdr_adsb` |
| POCSAG | 512 / 1200 / 2400 Bd, both polarities, BCH | `rust/rusty_air_sdr_pager` |
| ACARS | AM-MSK 2400 Bd, strict CRC repair | `rust/rusty_air_sdr_acars` |

Each mode has a test-signal generator and tests that send it through the receiver with noise, frequency and clock offsets.
That test shows that a mode runs; it does not show that the mode reads its standard correctly (the receiver and the generator can share a mistake).
[PORT_STATUS.md](PORT_STATUS.md) lists all modes of the C++ app, which are ported and how far each is proven (`python3 tools/port_status.py` writes it).

Digital voice (TETRA, DMR, P25, NXDN, dPMR, D-STAR, Yaesu Fusion) plays through the speech codec plug-ins that you build yourself,
the same files as the C++ app uses. OnAir ships no patented codec: see [docs/CODECS.md](docs/CODECS.md).
Plugins add modes, speech codecs and signals for Identify without a new build: see [docs/PLUGINS.md](docs/PLUGINS.md).

## Adding a mode

Modes are found through a registry (`crates/rusty-air-sdr-modes/src/registry.rs`); the engine, the CLI and the app never match on a mode.
A mode is identified by `ModeId("dmr")`, a short stable key, and described by a `ModeInfo` (name, group, rates, bandwidth, audio, search words).

1. Make one folder `crates/rusty-air-sdr-modes/src/<module>/` with `mod.rs`. In it, the receiver (`impl Receiver`, its `mode()` returns the id) and,
   if possible, a generator, and
   `pub const MODES: &[ModeDef] = &[ModeDef { info: ModeInfo { id: ModeId("dmr"), group: "Two-way Radio", .. }, receiver: || Box::new(DmrRx::new()), generator: Some(|| Box::new(DmrGen::new())) }];`.
   `group` is one of `rusty_air_sdr_core::GROUPS` (the headings of `../MODES.md`).
2. Receivers report decodes, audio, images (`ImageOut`, latest per key), running text (`TextOut`) and tables (`TableOut`) through `RxOutput`;
   their own settings through `params()` / `set_param()`; `set_tuning()` gives the absolute frequency.
3. The integrator adds `pub mod <module>;` to `crates/rusty-air-sdr-modes/src/lib.rs` and `crate::<module>::MODES,` to `MODULES` in `registry.rs`.
   The registry tests then check the id is unique, the info is sane, and the generator's output goes through the receiver without a panic.
`crates/rusty-air-sdr-cli/tests/e2e_file.rs` writes each test signal into a 2.4 MS/s cu8 file at an offset and decodes it through the whole engine.

## Platform (not modes)

The plan for the rest of the app (radio drivers, store, scanner, map, network, tools, ham, transmit) is in
[docs/PLATFORM_PLAN.md](docs/PLATFORM_PLAN.md); the rules for a package agent are in [docs/PLATFORM_AGENT_BRIEF.md](docs/PLATFORM_AGENT_BRIEF.md).
The shared hooks: `Receiver::flush`, `RxOutput::retune`, `Station` (File > Station), `SourceKind::Device` (`rusty-air-sdr-sdr`), the `Sink` trait,
engine taps (`rusty_air_sdr_engine::tap`) and the decode injector, and the platform panel registry (`crates/rusty-air-sdr-app/src/panels/`).

## Check

```
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace --profile ci           # the program: crates/ and modes/ (the profile that CI uses)
(cd ../rust && cargo test --workspace)        # the protocol crates: a workspace of their own
```

`cargo test --workspace` in this folder builds the protocol crates of `../rust/` but does not run their tests: run both
commands. CI runs both on Linux, Windows and macOS and writes the count of tests of each to the summary of the run
(`../tools/test_summary.sh`), so no count is written here to go out of date. On 2026-12-10 the sources had about 3,400
test functions in this folder and about 240 in `../rust/`.

Do not run `cargo fmt --all` here: it also formats the path dependencies in `../rust`. Run `cargo fmt` in each crate folder.

A code file has at most 512 lines (count with `wc -l`). When a file gets longer, move code into submodules (`foo.rs` becomes
`foo/mod.rs` and parts such as `foo/parser.rs`, `foo/tests.rs`) and keep the public paths with `pub use`.
`python3 tools/check_line_limit.py` lists the code files in all folders of the repository (`rusty-air-sdr/`, `rust/`, `tools/` ...; not `legacy/`) that are too long and exits 1 if it finds one.

## Licence

GPL-3.0-or-later, with the attribution term of [ADDITIONAL-TERMS.md](../ADDITIONAL-TERMS.md). The About screen and the top bar show:
"Based on OnAir by Kristijonas Adomaitis - https://on-air.dev". The About screen also shows the credit for the OnAir contributors
(`rusty_air_sdr_core::CONTRIBUTORS_CREDIT`). The links of the fork (project, issues, releases) are `rusty_air_sdr_core::FORK_URL`, `ISSUES_URL` and
`RELEASES_URL`; use them for new links. Do not add links to the upstream servers.
