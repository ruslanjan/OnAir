# legacy/: the upstream C++ program (porting reference)

This folder contains the code of the upstream project, OnAir SDR by Kristijonas Adomaitis and the OnAir contributors:
<https://github.com/adswill/OnAir-SDR>. RustyAirSDR is a Rust fork of that project. The program of the fork is in
[`../onair-rs/`](../onair-rs/).

- **It is not built.** No build script, CI workflow or test of the fork uses this folder. The gate
  (`tools/gate/run.sh`) makes sure that the Rust build reads no file in it.
- **It is the porting reference.** Read the C++ code here when you port a mode or a fix to Rust. Do not change it to
  fix a bug in the fork. Fix the Rust code.
- **It is not updated from upstream.** The fork mirrors upstream features in Rust and never merges upstream. Read a
  newer upstream change on the upstream repository.

## The paths

The folders keep their upstream sub-paths: `core/` is now `legacy/core/`, `app/` is now `legacy/app/`, and so on.
A comment in the Rust code such as "port of `core/src/x.cpp`" means `legacy/core/src/x.cpp`.

| Here | What it is |
|---|---|
| `core/`, `app/`, `server/`, `CMakeLists.txt`, `cmake/` | the C++ receiver library, the app, the headless server and their CMake build |
| `tests/` | the C++ tests (CTest) |
| `third_party/` | the code vendored into the C++ program (each folder keeps its own licence, see `../REUSE.toml`) |
| `android/`, `ios/`, `web/`, `relay/`, `sdk/`, `firmware/` | the mobile apps, the web apps and servers, the plug-in SDK and the ESP32 firmware |
| `packaging/`, `flake.nix`, `assets/`, `shots/` | the packages, the Nix flake, the logo and the screenshots |
| `docs/`, `ARCHITECTURE.md`, `DEVICES.md`, `scratchpad/` | the documentation of the C++ program |
| `data/`, `voice_listen/` | data files and voice samples of the C++ program |
| `tools/` | the C++ tools, the release scripts, the C++ gate (`tools/gate/run.sh`) and the linters |
| `.github-workflows/`, `.github-actions/` | the CI of the C++ program, kept for reference (GitHub does not run them from here) |

## What stayed at the root, and why

- `rust/`: the crates that `onair-rs/` uses as path dependencies.
- `tools/gen_credits.py`, `tools/credits_data.tsv`, `tools/contributors.tsv`: they write `THIRD_PARTY.md` and
  `CONTRIBUTORS.md` (and also the C++ credit tables here).
- `tools/release/check_spdx.py`, `tools/release/add_spdx.py`: the licence checks of the gate.
- `tools/codec-builder/`: the voice codec plug-in builder that the Rust app tells the user to run.
- `tools/gen_airports.py`: it writes the airport table of the Rust program.
- `MODES.md` (the list of all modes, read by `onair-rs/tools/port_status.py`) and `REAL_WORLD_CHECKLIST.md`.
- The licence files: `LICENSE`, `LICENSES/`, `ADDITIONAL-TERMS.md`, `NOTICE.md`, `THIRD_PARTY.md`, `REUSE.toml`,
  `TRADEMARKS.md`, `CONTRIBUTORS.md`.

These files moved from the C++ tree into the Rust crates that read them, so some C++ tests here do not find them:

- `data/airports/airports.tsv` is now `onair-rs/crates/onair-geo/data/airports.tsv`.
- `tests/avroad/data/demo3eot.wav` is now `onair-rs/modes/hfdl/tests/data/demo3eot.wav`.
- `tests/data/usp/` and `tests/data/mobitex/` are now in `onair-rs/modes/cubesat/tests/data/`.

## Licence

The licence does not change: GPL-3.0-or-later with the attribution term of `../ADDITIONAL-TERMS.md`, and third-party
code keeps its own licence (`../THIRD_PARTY.md`, `../REUSE.toml`).
