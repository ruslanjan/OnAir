# Brief for a platform package agent

Read `PLATFORM_PLAN.md` (your package's row and details) and `MODE_AGENT_BRIEF.md` (the general rules: tests, commits, cargo use).

## Rules

1. Write all prose (README, comments, reports) in ASD-STE100 Simplified Technical English.
2. Your package owns:
   * its crates in `crates/` (the stubs already exist and are in the workspace),
   * its panel file `crates/rusty-air-sdr-app/src/panels/<package>.rs` (`pub fn panels() -> Vec<Box<dyn Panel>>`),
   * new dependency lines in `crates/rusty-air-sdr-app/Cargo.toml` and `crates/rusty-air-sdr-cli/Cargo.toml` for your crates, if you need them.
   Do not edit other files. If you need a change in `rusty-air-sdr-core`, `rusty-air-sdr-engine`, `rusty-air-sdr-app/src/app.rs`, `panels/mod.rs` or another
   package, write it in your final report under "Changes wanted outside the package".
3. Use the shared hooks: `rusty_air_sdr_engine::tap` (`Tap`, `TapMask`, `TapEvent`, `TapCtx`, `DecodeInjector`), `rusty_air_sdr_core::{RetuneRequest,
   Station, Sink}`, `Receiver::flush`, `rusty_air_sdr_sdr::{list_devices, open, open_sink}`, and the app's `Panel` / `PanelCtx` / `PanelGroup`.
   Read them before you start.
4. Never block the engine thread or the UI thread. Long work runs on your crate's own thread. Queues are bounded; drops are counted.
5. Dependencies: check the latest version with `cargo search <name>` (crates.io) before you add one. Prefer pure-Rust crates. Put the
   licence of each new non-MIT/Apache dependency in your README. No C libraries, no `unsafe` unless a driver needs it (then explain).
6. Network: tests use loopback only. Nothing downloads or uploads without a user setting that is off by default.
7. Never run `cargo fmt --all` (it reformats `../rust`). Run `cargo fmt` inside your crate folders. Never edit `../rust` or the C++ tree.
8. Use `CARGO_TARGET_DIR=/home/claude/wt-target/<package>`. The machine is shared: build and test only your crates
   (`-p <crate>`), plus `-p rusty-air-sdr-app` once at the end.
9. Tests: every crate has unit tests with known answers; protocols are tested against fakes; nothing needs hardware or the internet.
   `cargo clippy -p <crate> --all-targets -- -D warnings` must be clean.
10. Each crate has a `README.md`: what it does, the C++ folders it replaces, the tests, and a "Not ported" list.
11. Commit on your branch after each part works (include `Cargo.lock`), so a stop loses little. An earlier stopped run may have left
    work: check `git status` and `git log` first and continue from it.
12. Keep the licence: GPL-3.0-or-later headers; the About screen keeps "Based on OnAir by Kristijonas Adomaitis - https://on-air.dev".
    Code ported from third-party sources keeps its credit; name it in the README.

## Final report

Short: what works, test results, "Not ported", and "Changes wanted outside the package".
