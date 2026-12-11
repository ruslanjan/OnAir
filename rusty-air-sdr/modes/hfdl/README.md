<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->
# rusty-air-sdr-mode-hfdl: HFDL, UAT and the aviation, rail and road modes

Port of 14 C++ rows (`core/src/hfdl`, `core/src/uat`, `core/src/avroad`). No `unsafe`; NaN / Inf / huge input is zeroed; every buffer,
list and table is bounded; decodes do not depend on the block size; check sequences / FEC are verified before anything is reported.
Positions go out through `Decode::at`.

| id | C++ row | what it does |
|---|---|---|
| `hfdl` | HFDL | Every HFDL channel of the built-in station table within +-112 kHz of the tuned frequency (input 230.4 kS/s, 32 samples a symbol), or the channels set in `channels` (kHz). Per channel: mix, 3rd-order CIC, 3.4 kHz low-pass to 7200 Hz, RRC matched filter; preamble search over A1+A2 with 9 trial offsets (+-400 Hz), fine offset +-250 Hz, timing, rate from M1, then up to three decoders (DFE equaliser 25+6 taps, gain/phase tracker, known-symbols-only with a timing-drift fit) until the PDU check sequences are right. Bit layers and PDU parser from `rust/rusty_air_sdr_hfdl`, ACARS from `rust/rusty_air_sdr_acars`, positions from performance / frequency data and from ACARS text (label 16 / 12, `POS`, `/PS`). Tables: messages, aircraft (ICAO via logon confirm, registration, flight, logged on, position, track), ground stations (squitters, UTC, frame, frequencies in use), channels. |
| `uat` | UAT | 978 MHz UAT (input 2.083 MS/s = 2 samples a bit; other rates resampled): dump978's phase-difference slicer with a 3-tap prefilter, sync on both phases (<= 4 bit errors), Reed-Solomon (GF(256) 0x187, fcr 120: RS(30,18), RS(48,34), 6 x RS(92,72) interleaved, written here with erasures) and a second try with the least reliable bytes as erasures. Message layer from `rust/rusty_air_sdr_uat`; dump978's display functions (`uat_decode.c`) ported to `src/uat/display.rs` with its licence notice (GPL-2.0-or-later, Oliver Jowett). FIS-B products, DLAC text, NEXRAD global blocks (RLE and empty bitmaps), TWGO text and overlay records. Tables: aircraft (ADS-B / TIS-B), ground stations, FIS-B products, NEXRAD blocks, frames. |
| `fanet` | FANET | LoRa SF7 (868.2 MHz 250 kHz, 500 kHz above 900 MHz) through the LoRa PHY of `rusty-air-sdr-mode-mesh`; FANET types 0-4, 7, 9 (tracking, name, message, service, ground tracking, ...). |
| `ogn_tracker` | OGN tracker | Two 868.2 / 868.4 MHz channels, 100 kbit/s Manchester GFSK, 64-chip sync (also inverted spectrum), LDPC(160,208) parity and bit-flip repair (tables from OGN-Tracker / SoftRF, GPL-3), whitening, position / status packets, trackers table. |
| `gbas_vdb` | GBAS VDB | D8PSK bursts (10.5 ksymbol/s) detected on 108-118 MHz: TDMA slots used (of 8), burst length, rows every 16th burst. Burst structure only. |
| `ldacs`, `aeromacs`, `cv2x` | LDACS / AeroMACS / C-V2X (structure) | OFDM detected by cyclic-prefix correlation: symbol period, prefix, carrier offset, continuous or bursty frame structure. Nothing decoded (as in the C++). |
| `eot` | End of train (AAR EOT/HOT) | 1200 baud AFSK on FM (457.9375 / 452.9375 MHz), 17-bit sync, BCH(63,45) with 2-bit correction, unit id, pressure, motion, marker light, battery, arm status; HOT when tuned near 452.9375 MHz. |
| `ermes` | ERMES paging | 6.25 kbit/s 4-FSK, preamble and sync, (30,18) cyclic code with 2-bit correction, 9x30 interleaving, system info (country, operator, area, cycle, batch, time), addresses, numeric and alphanumeric messages. |
| `dsrc_toll` | DSRC road toll (EN 12253) | 5.8 GHz ASK, FM0, HDLC flags / bit stuffing / FCS: beacon broadcasts and private link frames. |
| `its_g5` | 802.11p V2X (ITS-G5, DSRC) | 10 MHz 802.11 OFDM (BPSK and QPSK rates), FCS, LLC/SNAP: WSMP SAE J2735 BSM and ETSI GeoNetworking / BTP CAM, DENM, SPATEM, MAPEM, IVIM, CPM, VAM summaries (UPER readers), positions. |
| `marine_radar`, `weather_radar` | Marine / Weather radar (detect) | Pulse detection: PRF (single / dual), pulse width, rotation period, beamwidth; weather radar sweeps, elevation steps and volume scans. |

## Tests (`cargo test --release -p rusty-air-sdr-mode-hfdl`: 45 tests, about 40 s on 2 cores)

Deterministic xorshift Gaussian noise (`util::Noise`). SNR = signal power over noise in the stated band (HFDL: Es/N0 of a 0 dB burst).

* **HFDL**: PSK maps; bit layers round trip at all 8 rates; PDU builders through the parser (squitter frequencies, logon, performance data
  position, ACARS with CRC, registration, flight, `POS` position, broken FCS rejected); every rate decodes; every rate at +-200 Hz and at
  +-100 ppm clock with +-150 Hz (offset measured within 3 Hz); noise: 600 bit/s at 7 dB, 300 at 4 dB, 1200 at 11 dB, 1800 at 16 dB,
  600 at 10 dB +180 Hz, 300x2 at 10 dB -180 Hz, 1200 at 13 dB, 1800x2 at 15 dB (the C++ thresholds); weak: 600 bit/s at 4 dB and 300 at
  2 dB 6 of 6, 600 at 0 dB >= 2 of 6 (the fallback decoders); static two paths (1 ms -3 dB, 2.5 ms -1 dB) at 20 dB; CCIR good fading
  (0.5 ms, 0.1 Hz) at 25 dB >= 3 of 4 per rate; 70 s of traffic on three channels at 25 dB: every burst decoded, none bad, logons,
  positions, ACARS, 4 rates, ground station table; 20 s of noise on all channels: nothing; blocks of 1 / 37 / 4096 give the same decodes;
  the generator decodes; random PDUs never panic.
* **UAT**: RS codes correct random errors + erasures up to capacity, DO-282 test vector corrected (6 byte errors); built frames round
  trip through `rusty_air_sdr_uat` and dump978's display text; DLAC; NEXRAD RLE / placement / empty bitmaps; TWGO text and overlay records;
  demonstration scene (3 aircraft incl. TIS-B, METAR, NEXRAD) gives 7 decodes and the tables; 2.083 / 2.0 / 2.4 / 4 MS/s with +-50 kHz
  and +-50 ppm; input at 1e-3 of full scale at 20 dB; threshold in 1.3 MHz: 12 dB >= 57 of 60, 8 dB >= 30 of 60 with erasures at least
  as many as without (scan: 6 dB 8/60, 8 dB 50/60, 10 dB 60/60), uplink at 14 dB; noise alone (hard and soft) nothing; block sizes 1 / 37 / 4096 equal.
* **EOT**: BCH 2-bit repair; fields for several pressures / types; +-4 kHz carrier with +-200 ppm; 12 dB in 12.5 kHz (5 seeds);
  4 frames back to back; noise nothing; the PyEOT recording `tests/data/demo3eot.wav` (FM-modulated) >= 3 frames (skipped if absent).
* **ERMES**: code vectors, 2-bit correction; batch with 3 messages and the network facts at 0 / -1500 Hz +50 ppm / +1200 Hz -50 ppm;
  20 dB in 25 kHz; noise nothing.
* **OGN**: packet format, LDPC repair of 1-4 bits; channels +-100 kHz, offsets -20 / +15 kHz, +-40 ppm; another centre; inverted spectrum;
  14 dB in 200 kHz; two trackers on both channels at once; noise nothing.
* **FANET**: types 1, 2, 3, 4 and errors; +-30 kHz with +-30 ppm; the 500 kHz zone; -4 dB in 250 kHz; noise nothing.
* **Radar**: marine 2.5 s rotation, 1000 Hz PRF, beamwidth 1.2-5 deg, weak main lobe; weather dual PRF, rotation, volume scans; sweep series.
* **OFDM structure**: LDACS, AeroMACS (bursty), C-V2X at 25 dB and at 5 dB with 2 kHz offset (offset within 200 Hz); noise nothing; wrong numerology nothing.
* **GBAS**: 3 of 8 slots and "10 500" at 20 dB; 8 of 8 at 15 dB; noise nothing.
* **DSRC**: FCS, beacon + private frame at 25 dB with 0 / 50 kHz offset; 18 dB; 50 % modulation depth; noise nothing.
* **802.11p**: J2735 BSM example fields, CAM round trip, random bytes; BSM + CAM, QPSK and BPSK, 0 / 40 kHz offset; QPSK at 8 dB; noise nothing.
* All modes: generator through receiver; NaN / Inf / 1e30 / empty / noise / DC input never panics; ERMES, EOT and OGN equal at blocks 1 / 37 / 4096.

Also passes `cargo test --release -p rusty-air-sdr-modes registry` and `cargo clippy -p rusty-air-sdr-mode-hfdl --all-targets -- -D warnings`.

## Not ported

* **HFDL**: frequency hopping / learning / propagation (`hfdl_hop`, `hfdl_learn`, `hfdl_live`, `hfdl_prop`: the learned frequency plan,
  live system tables, propagation predictions); the shared decimator and FFT channeliser for wide captures (only channels within the
  230.4 kHz window around the tuned frequency are received; whole-band reception of 2-22 MHz is not possible); the configurable baseband
  filter; FANS-1/A ADS-C and CPDLC decoding of ACARS text and the ACARS text interpreter fallback for positions; system table (HFNPDU D0)
  reassembly; the "why a burst failed" counters, automation events, saved results, distance / bearing from a reference; multi-threaded channels.
* **UAT**: raw frame log file, saved results, range / bearing from a reference position, drawing of FIS-B overlays and NEXRAD on a map
  (overlays and blocks are decoded and listed as text / table rows).
* **avroad**: saved results; the C++ per-variant UI (headline layouts) is reduced to the `rows` and `facts` tables. 802.11p 16-QAM and
  64-QAM rates are not decoded. GBAS, LDACS, AeroMACS, C-V2X: structure only (as in the C++).

## Fixed against the C++

* UAT: after a frame the sync shift register is cleared (the C++ kept the old sync bits, so a frame boundary depended on where a block
  ended); a failed long-frame RS attempt no longer leaves its changes in the bytes tried as a basic frame.
* HFDL test signal: ACARS downlinks carry the message number and flight id the parser expects (the C++ texts made the parser read
  "#DFB REQ W" as the message number and flight), and the position report is `POSN..W..` that the position parser reads (the C++ wrote
  `POS N51 W30`, which nothing parsed).
* Duplicate suppression (EOT, OGN) counts samples, not wall time, so decodes do not depend on the block size.
* OFDM structure detector: the running correlation sums are recomputed after every evaluation (float drift over long captures).

## Third-party notices

* `src/uat/display.rs`: port of dump978 `uat_decode.c` display functions, Copyright 2015 Oliver Jowett, GPL-2.0-or-later (notice kept in the file).
* UAT Reed-Solomon parameters as dump978 passes them to Phil Karn's libfec (the decoder here is new code).
* `src/avroad/ogn_ldpc.rs`: LDPC tables of OGN-Tracker / SoftRF (GPL-3.0).
* EOT: protocol facts from PyEOT; the test recording `tests/data/demo3eot.wav` is PyEOT's.
* HFDL: facts from ARINC 635 / ICAO Doc 9741 as dumphfdl (szpajder, GPL) implements them, read for reference, not copied.

Based on OnAir by Kristijonas Adomaitis - https://on-air.dev
