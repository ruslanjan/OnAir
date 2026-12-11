# Build features: mode groups and the small build

The mode crates (`modes/*`, about 650 000 lines) are optional. Each mode crate is in one Cargo feature (a mode group) of `crates/rusty-air-sdr-modes`. The three programs (`rusty-air-sdr-app`, `rusty-air-sdr-cli`, `rusty-air-sdr-remote`) have the same features and pass them to `rusty-air-sdr-modes`.

- The default is `all`: all 409 modes. A build with no options is the same as before.
- `lite` is the small build for single-board computers.
- You can also select the groups that you want.

## The small build (lite)

```
cargo build --profile small --no-default-features --features lite -p rusty-air-sdr-cli
cargo build --profile small --no-default-features --features lite -p rusty-air-sdr-app -p rusty-air-sdr-cli -p rusty-air-sdr-remote
```

The programs are in `target/small/`. The `lite` build has these 14 modes:

- FM broadcast, NFM, AM, USB, LSB
- ADS-B, AIS, APRS, POCSAG, ACARS
- DMR, P25, TETRA and "Digital voice (auto)"

The `small` profile (`Cargo.toml`) is the release profile with one codegen unit and without symbols. It keeps `opt-level = 3`, because speed has priority on a small computer. Unwinding stays on, because the engine restarts a receiver that panics.

`rustyairsdr-cli --list-modes` shows the modes of the build. A small build also writes the names of the groups that it does not have.

## The mode groups

The ten modes of `rusty-air-sdr-modes` itself (FM, NFM, AM, USB, LSB, ADS-B, AIS, APRS, POCSAG, ACARS) are in each build.

| Feature | Contents | Mode crates |
|---|---|---|
| `tv` | TV: DVB-T/T2/C/C2/S/S2/SH, ATSC 1.0/3.0, ISDB-T, DTMB, CMMB, analogue TV | cmmb, atv, dvbc, dvbsh, dtmb, dvbs, isdbt, atsc3, atsc, dvbt, tvcore |
| `broadcast` | Digital broadcast radio: DAB/DAB+, DRM, HD Radio | hdr, drm, dab |
| `aircraft` | Aircraft, navaids, radar and drones: VDL2, HFDL, airband, uplinks, DJI | airband, vdl2, hfdl, uplink, dji |
| `marine` | Maritime and navigation: DSC, NAVTEX, GNSS, DGPS | marine, dgps, gnss |
| `satellite` | Satellites: weather pictures, cubesats, Iridium, BGAN, Globalstar, SARSAT | fy3, xband, fygeo, wxsat, sarsat, sd3, cubesat, globalstar, satmisc, iridium, bgan |
| `weather` | Weather, sondes and science: radiosondes, SSDV, sferics, HamSCI | sonde, ssdv, sferics, hamsci |
| `digital-voice` | DMR, P25 and TETRA | dmr |
| `two-way` | Other two-way radio: NXDN, dPMR, P25 phase 2, MPT 1327 | chanvoice, mpt1327 |
| `cellular` | Cellular and rail: GSM, LTE, TD-SCDMA, GSM-R | cell, tdscdma |
| `pagers` | FLEX and the other pagers (POCSAG is always built) | pager |
| `iot` | Smart devices, mesh and wireless networks: ISM sensors, DECT, Zigbee, LoRa, nRF24, Wi-Fi, HaLow | ism, dect, zigbee, nrf24, mesh, halow, wifi |
| `ham` | Amateur radio: FT8 and the WSJT modes, CW, PSK, RTTY, fldigi modes, D-STAR, Fusion | wsjt, fldigi, cw, ifkp, general |
| `hf` | HF utility, data and monitoring: PACTOR, ALE, CIS modes, beacons | hfutil, pactor, cishf, hfbeacon |
| `tools` | Analysers, meters and interference hunting | wb, x40a, x40b, x40c |
| `custom` | The mode builder, the plugin host and the Kris custom modes | modebuilder, kaws, kaal, plugins |

A feature is a group of crates, not a heading of the mode list. Some crates have modes below more than one heading (for example `hfdl` and the `x40` crates).

Examples:

```
cargo build --release --no-default-features --features "lite ham" -p rusty-air-sdr-app
cargo build --release --no-default-features --features "digital-voice two-way aircraft" -p rusty-air-sdr-cli
cargo build --release --no-default-features -p rusty-air-sdr-cli        # only the ten modes of rusty-air-sdr-modes
```

A mode crate can use the code of a second mode crate (for example each TV crate uses `tvcore`). Cargo then compiles the second crate, but the registry does not show its modes if its feature is off.

## Limits

- The window program (`rusty-air-sdr-app`) uses `rusty-air-sdr-mode-wsjt`, `rusty-air-sdr-mode-cw`, `rusty-air-sdr-mode-fldigi` (the TX tab and the Ham "Operate" page) and `rusty-air-sdr-mode-tvcore` (the video generator) as libraries. Thus a `lite` build of the window compiles these four crates, but it does not show their modes. The `lite` build of `rustyairsdr-cli` and `rustyairsdr-server` has only `rusty-air-sdr-mode-dmr`.
- The tests need all modes. `cargo test --workspace` uses the default features. The test dependencies of `rusty-air-sdr-engine`, `rusty-air-sdr-wide` and `rusty-air-sdr-tx` ask for `all`.
- A saved setting or a channel that names a mode that is not in the build stays in its file. The program cannot start that mode.

## 32-bit ARM (armv7)

The release (`.github/workflows/release.yml`) has archives for `armv7-unknown-linux-gnueabihf` (for example a Raspberry Pi 2, 3 or 4 with a 32-bit system): the full build and the `lite` build. The Linux archives with `-lite` in the name are the small build.

To make the armv7 build on an x86-64 or arm64 Linux computer (Debian / Ubuntu):

```
rustup target add armv7-unknown-linux-gnueabihf
sudo dpkg --add-architecture armhf
sudo apt-get update
sudo apt-get install gcc-arm-linux-gnueabihf libasound2-dev:armhf
export CARGO_TARGET_ARMV7_UNKNOWN_LINUX_GNUEABIHF_LINKER=arm-linux-gnueabihf-gcc
export CC_armv7_unknown_linux_gnueabihf=arm-linux-gnueabihf-gcc
export PKG_CONFIG_ALLOW_CROSS=1
export PKG_CONFIG_LIBDIR_armv7_unknown_linux_gnueabihf=/usr/lib/arm-linux-gnueabihf/pkgconfig
cargo build --profile small --target armv7-unknown-linux-gnueabihf --no-default-features --features lite -p rusty-air-sdr-cli
```

On an x86-64 computer with Ubuntu, the `armhf` packages come from `ports.ubuntu.com`; `tools/armhf_apt.sh` in this folder adds that source.

## Add a mode crate

`python3 tools/new_mode_crate.py --group <feature> <name>` makes the crate and adds it to the feature `<feature>` and to the registry. When you add a group, add the feature to `crates/rusty-air-sdr-modes/Cargo.toml`, to `BUILD_GROUPS` in `crates/rusty-air-sdr-modes/src/registry.rs`, to the three programs and to the table above.
