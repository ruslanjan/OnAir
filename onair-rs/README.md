# OnAir Rust port (onair-rs)

A self-contained Rust port of a vertical slice of OnAir: radio or file in, spectrum, waterfall, decodes and sound out.
It does not change the C++ app or the `rust/` FFI workspace. The plan and the decisions are in [PLAN.md](PLAN.md).

![FM broadcast test signal with RDS](docs/screenshot-fm.png)

## Build and run

Rust 1.95 or later. On Linux you also need the ALSA, xkbcommon and GL development packages (`libasound2-dev libxkbcommon-dev libgl-dev` on Debian / Ubuntu).

```
cargo run --release -p onair-app                      # the window (binary `onair`)
cargo run --release -p onair-cli -- --list-modes
cargo run --release -p onair-cli -- --mode ais --test-signal --duration 10 --json
cargo run --release -p onair-cli -- --mode adsb --file rec.cu8 --rate 2400000
cargo run --release -p onair-cli -- --mode fm --file rec.cu8 --rate 2400000 --offset 500000
cargo run --release -p onair-cli -- --list-rtl
cargo run --release -p onair-cli -- --mode fm --rtl-usb 0 --center 100e6 --duration 30
```

Sources: built-in test signal of each mode, IQ files (`.cu8 .cs8 .cs16/.ci16 .cu16 .cf32/.fc32`, two-channel WAV, SigMF), rtl_tcp and an RTL-SDR on USB (own driver, no librtlsdr; Windows: install WinUSB with Zadig).

## Modes

| Mode | Receiver | Protocol layer |
|---|---|---|
| FM broadcast | stereo, pilot PLL, de-emphasis, RDS PI / PS / RT | own |
| NFM, AM, USB, LSB | noise squelch, AGC, 300-3000 Hz audio | own |
| AIS | two channels, GMSK burst decoder with MLSE fallback | `rust/onair_proto` |
| APRS | AFSK 1200 with a bank of slicers | `rust/onair_ax25` |
| ADS-B | 2 MS/s, 4 MS/s interpolated slicer, CPR tracker | `rust/onair_adsb` |
| POCSAG | 512 / 1200 / 2400 Bd, both polarities, BCH | `rust/onair_pager` |
| ACARS | AM-MSK 2400 Bd, strict CRC repair | `rust/onair_acars` |

Each mode has a test-signal generator and tests that send it through the receiver with noise, frequency and clock offsets.
`crates/onair-cli/tests/e2e_file.rs` writes each test signal into a 2.4 MS/s cu8 file at an offset and decodes it through the whole engine.

## Check

```
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace --release        # 174 tests
```

Do not run `cargo fmt --all` here: it also formats the path dependencies in `../rust`. Run `cargo fmt` in each crate folder.

## Licence

GPL-3.0-or-later, with the attribution term of [ADDITIONAL-TERMS.md](../ADDITIONAL-TERMS.md). The About screen and the top bar show:
"Based on OnAir by Kristijonas Adomaitis - https://on-air.dev".
