# rusty-air-sdr-sdr

Radio drivers that are not in `rusty-air-sdr-source`: USB radios over `nusb`, network radios over TCP, UDP and WebSocket, and sound-card IQ over `cpal`. The engine opens a radio with `rusty_air_sdr_sdr::open(driver, args, rate)`. The app lists the radios with `list_devices()` and the driver keys with `drivers()`.

Platform package `sdr`: see [docs/PLATFORM_PLAN.md](../../docs/PLATFORM_PLAN.md).

## Drivers

| Key | Radio | Notes |
|---|---|---|
| `hackrf` | HackRF One, Jawbreaker, rad1o | RX and TX (`open_sink`). With no gain set, a software AGC sets the LNA and VGA. |
| `airspy` | Airspy R2 and Mini | Real 12-bit samples to IQ (fs/4 shift, half-band filter). Gain modes: linearity, sensitivity, or by stage. |
| `airspyhf` | Airspy HF+ Dual, Discovery | Low-IF tuning with a software mixer. |
| `rx888` | RX888 MkII | FX3 firmware upload (the user gives `firmware=SDDC_FX3.img`), HF and VHF inputs, real 16-bit DDC. |
| `mirics` | SDRplay RSP1 (and clones, USB id 1df7:2500) and MSi2500 + MSi001 TV sticks | Bulk USB, 14/12/10/8-bit formats. On Windows the radio needs the WinUSB driver (Zadig). Not the RSP1A, RSP1B, RSP2, RSPduo or RSPdx: those need SDRplay's API (use them through `sdrpp`). |
| `spyserver` | SpyServer | IQ in 8, 16 or float format. Sequence gaps are counted. |
| `kiwisdr` | KiwiSDR | 12 kHz IQ over WebSocket. |
| `openwebrx` | OpenWebRX | Audio (IMA ADPCM) to IQ. |
| `sdrpp` | SDR++ server | Uncompressed baseband. |
| `tci` | TCI (ExpertSDR, SunSDR) | IQ over WebSocket. |
| `hermeslite2`, `hpsdr` | Hermes-Lite 2, Red Pitaya (HPSDR protocol 1) | One receiver. |
| `iqstream` | Raw or framed IQ over TCP or UDP (multicast also) | cu8, cs8, cs16, cf32, little or big endian. |
| `bluefile` | An X-Midas BLUE file (type 1000 and 2000) | Source (`path=`, `loop=on`, `freq=`) and sink (`path=`, `kind=` B, I, L, F or D, `big=on`). Not a radio: the engine paces it. |
| `audio` | A sound card | Stereo IQ, or a real IF / AF output made IQ (USB, LSB). Optional feature `audio` (default on). |

The arguments are `key=value` pairs, split by `,` or `;` (see `args.rs` and the module documentation of each driver). Examples:

- `serial=925f,rate=10M,bias=on`
- `host=kiwi.example.org,port=8073`
- `mode=real,if=12000,freq=14.074M`

Other parts:

- `gain`: gain helpers (port of `gain.cpp`, `optimise.cpp`). This includes the LNA/VGA split, signal measurement, ADC status, auto gain, gain sweep, the signal optimiser and the software AGC.
- `claims`: which receiver holds which radio (port of `device_claims.cpp`).
- `feed`: a bounded queue with drop counting, and the reader thread.
- `realiq`: real to IQ converters (fs/4 half-band; a decimating DDC).

## C++ folders replaced

- `core/src/source`: `hackrf_usb.cpp`, `source_airspy.cpp`, `source_airspyhf.cpp`, `rx888_usb.h`, `source_rx888.cpp`, `native_realddc.h`, `mirics_usb.cpp`, `mirics_regs.cpp`, `source_spyserver.cpp`, `kiwisdr_proto.h`, `source_kiwisdr.cpp`, `openwebrx_proto.h`, `source_openwebrx.cpp`, `source_sdrpp.cpp`, `source_tci.cpp`, `source_hermeslite2.cpp`, `source_iqstream.cpp`, `source_audio.cpp`, `audio_if.cpp`, `gain.cpp`, `optimise.cpp`, `bluefile.cpp`.
- `core/src/engine/device_claims.cpp`.

## Tests

`cargo test -p rusty-air-sdr-sdr`. Nothing downloads, and no radio is needed:

- Each USB driver runs against a fake device: a recorded control log and a channel that gives the sample blocks. The tests check the request order and values, the sample conversion, retune, the unplug report and the stop on drop.
- Each network protocol runs against a fake server on loopback: SpyServer, KiwiSDR, OpenWebRX, SDR++, TCI, HPSDR (UDP), and IQ stream (TCP and UDP). Some of these tests also check reconnects.
- BLUE files: a write and read back of each sample type in both byte orders, known headers, keywords, damaged headers and records.
- Pure parts: rate choice, gain tables, register maths, firmware image checks, BCD and ADPCM, the converters (tone in, tone out at the right offset).

All drivers are untested on real radios.

## Not ported

- HPSDR protocol 2 (`source_hpsdr2.cpp`) and more than one receiver on the Hermes-Lite 2.
- Airspy: the packed 12-bit transfer mode and the 10 Msps rate of the Mini.
- Airspy HF+: IQ balance correction.
- SDR++ server: changing the rate and gain through its menu (UI_ACTION).
- KiwiSDR waterfall stream. OpenWebRX waterfall.
- `autogain*.cpp` per-mode targets, `margin.cpp`, `agc.cpp`, `gain_cal.cpp`, `gain_meter.cpp`, `gain_opt.cpp`.
- Mirics isochronous transfers (only bulk on alternate setting 3 is used).
- RX888 Windows driver hints.
- Combined sources: `synth_group.cpp` (several radios joined into one wide span) and `diversity_source.cpp` (two radios aligned and combined). They need the wide-span stitcher of the engine; they fit better in the `wide` package.
- `synth_media.cpp` (pictures and sound for the test signal generator): not a radio.
- `core/src/esp32` (ESP32 Wi-Fi / nRF24 sensor link).
- Vendor-SDK radios (see the plan, section 4).

## Third-party facts

These were used as facts, not as code:

- The vendor requests and gain tables of the Airspy and Airspy HF+ come from libairspy and libairspyhf (BSD-3-Clause, Airspy).
- The KiwiSDR protocol follows kiwiclient (MIT).
- The OpenWebRX protocol follows OpenWebRX.
- The RX888 protocol follows SDDC_Driver / ExtIO_sddc (MIT).
- The Mirics register layout follows libmirisdr (GPL-2.0-or-later).

The RX888 firmware image is not shipped.
