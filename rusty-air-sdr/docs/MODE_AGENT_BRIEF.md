# Brief for a mode-porting agent

You port a group of OnAir modes from the C++ app to Rust. The C++ app is in the same repository, in `legacy/` (not built): `legacy/core/src/<folder>/`
(receivers, generators, protocol code), `legacy/app/<folder>/` and `legacy/app/panels/` (the mode's screens),
`legacy/app/ui/mode_table.cpp` (the mode table: name, group, blurb), `legacy/core/src/engine/modes.cpp` (tuning, sample rates,
test signals), `MODES.md`, `legacy/docs/`. In this brief and in the Rust comments, `core/...` and `app/...` mean `legacy/core/...`
and `legacy/app/...`. A data file that a crate reads goes into that crate, never under `legacy/`.
The Rust port is `rusty-air-sdr/` (read `rusty-air-sdr/README.md`, `PLAN.md`, `crates/rusty-air-sdr-core/src/lib.rs` and `crates/rusty-air-sdr-dsp/README.md` first;
look at one finished mode, for example `crates/rusty-air-sdr-modes/src/pocsag/` or `src/ais/`, for the style and the tests).

## Your crate

You own exactly one crate: `rusty-air-sdr/modes/<name>/` (package `rusty-air-sdr-mode-<name>`). It exists already, empty, and it is already
registered: `crates/rusty-air-sdr-modes/src/registry.rs` lists `rusty_air_sdr_mode_<name>::MODES`. **Do not edit any file outside your crate.**
If you need a change in `rusty-air-sdr-core`, `rusty-air-sdr-dsp` or another crate, work around it inside your crate and report the change you want.

In `src/lib.rs`:

```rust
use rusty_air_sdr_core::{ModeDef, ModeId, ModeInfo};
pub const MODES: &[ModeDef] = &[ModeDef {
    info: ModeInfo { id: ModeId("dmr"), name: "DMR", group: "Two-way Radio", blurb: "...",
        default_frequency: 446.0e6, sample_rate: 48_000.0, source_rate: 2_400_000.0,
        bandwidth: 12_500.0, band_center: 0.0, audio: true, keys: "dmr tier ii motorola" },
    receiver: || Box::new(rx::DmrReceiver::new()),
    generator: Some(|| Box::new(gen::DmrGen::new())),
}];
```

* `id`: unique, `[a-z0-9_]`, short; use the suggestion in `rusty-air-sdr/PORT_STATUS.md` unless it is bad.
* `name`, `blurb`, `group`: from the C++ row in `legacy/app/ui/mode_table.cpp` (group = its heading in `MODES.md`, one of `rusty_air_sdr_core::GROUPS`).
* `sample_rate`: the receiver's input rate (the engine resamples the source to it). `source_rate` (>= sample_rate): the radio rate to ask for.
* One C++ row = one `ModeDef`. Rows that share a C++ receiver family may share a Rust receiver with a different parameter.

Also write `modes/<name>/PORTED.tsv`: one line per C++ row you ported, `<C++ row name as in mode_table.cpp><TAB><rust id>`, and
`modes/<name>/README.md`: what each mode does, test results, and a **Not ported** list (be honest).

## What to port

For each C++ row in your list: the receiver (demodulation, sync, decoding, error correction, the protocol), its test-signal generator
when the C++ has one (or write one: every mode that decodes data needs a generator so it can be tested), and what its screen shows,
as generic output:

* `RxOutput::decodes` (`Decode`: one line summary + fields + optional position), `audio` (48 kHz mono or stereo),
* `images` (`ImageOut`, the latest per key is shown: weather pictures, SSTV, waterfalls of a meter...),
* `text` (`TextOut`: running text of RTTY, CW, teletext...), `tables` (`TableOut`: a full table replaced per key: aircraft, channels, statistics),
* `status()` (`RxStatus`: lock, level, SNR, one line of text), mode settings via `params()` / `set_param()`, the frequency via `set_tuning()`.

Measurement modes (meters, analysers, finders) are receivers too: they read IQ and report tables, text and images.

Reuse, do not duplicate: `rusty-air-sdr-dsp` (FIR, resampler, mixer, FM/AM/SSB demod, PLL, Gardner clock recovery, Goertzel, AGC, biquad,
spectrum, fixed-size FFT, single-carrier front end, test noise), `rusty-air-sdr-fec` (CRC with parameters, BCH, Viterbi, Reed-Solomon; `rusty-air-sdr-fec.workspace = true`,
it also exports the modules of `rust/rusty_air_sdr_fec`), and the protocol crates that already exist in safe Rust in `rust/` (add them to your Cargo.toml with a path, for example
`rusty_air_sdr_dmr = { path = "../../../rust/rusty_air_sdr_dmr" }`): rusty_air_sdr_common, rusty_air_sdr_dmr, rusty_air_sdr_p25, rusty_air_sdr_nxdn, rusty_air_sdr_dstar, rusty_air_sdr_tetra, rusty_air_sdr_vdl2,
rusty_air_sdr_hfdl, rusty_air_sdr_mesh, rusty_air_sdr_wisun, rusty_air_sdr_uat, rusty_air_sdr_ts, rusty_air_sdr_dvbsi, rusty_air_sdr_dab, rusty_air_sdr_drm, rusty_air_sdr_fec, rusty_air_sdr_files, rusty_air_sdr_net, rusty_air_sdr_kris,
rusty_air_sdr_kaws, rusty_air_sdr_same, rusty_air_sdr_acars, rusty_air_sdr_adsb, rusty_air_sdr_ax25, rusty_air_sdr_pager, rusty_air_sdr_proto. Read their `README.md` and `lib.rs`. Never edit `rust/`.
You may add crates.io dependencies to your own Cargo.toml (check the current version on crates.io with
`curl -s -A cargo-version-check https://crates.io/api/v1/crates/<name>`; pure Rust only, no system libraries).

## Rules

* Port the behaviour, not the bugs. The C++ app is buggy: when you see a bug, fix it and note it in your README.
* Never panic or block on any input (empty, NaN, random, huge). Bounded memory. No `unsafe`. Check CRC / parity / FEC before output.
* Positions only through `Decode::at`. Decodes are one per message, not one per bit or block.
* Tests in your crate: generator (+ white noise at a stated SNR, deterministic PRNG) through receiver gives the expected decodes;
  a frequency offset and a clock-rate offset case where the mode allows; random / NaN / empty input does not panic; feeding blocks of
  1, 37 and 4096 samples gives the same decodes. Keep the whole crate's test time under about 60 s in release.
* Licence GPL-3.0-or-later; start each file with the two SPDX / Copyright lines the other files have. Keep third-party notices of any
  code the C++ took from elsewhere (see `THIRD_PARTY.md`, `REUSE.toml`).

## Checks and finish

From `rusty-air-sdr/`: `cargo test --release -p rusty-air-sdr-mode-<name>` and `cargo clippy -p rusty-air-sdr-mode-<name> --all-targets -- -D warnings`
until clean. Run `cargo fmt` inside your crate folder only (never `cargo fmt --all`: it reformats `rust/`). If you have time, also
`cargo test --release -p rusty-air-sdr-modes registry` (it runs every generator through its receiver).
Commit your crate on your branch (message ends with `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`). Do not push.
If a mode is very large, port its core first (it must decode its test signal), and list the rest under **Not ported**.
Final report, at most 250 words: ids ported, tests and SNR thresholds, what is not ported, changes you want outside your crate.
