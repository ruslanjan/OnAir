<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->

# rusty-air-sdr-mode-sd3

The SatDump tier 3 links, QO-100, the experimental PSK demodulator and the LoRa satellites, ported from `core/src/sd3/`
(`sd3_demod.h`, `sd3_proto.cpp`, `sd3_rx.cpp`, `sd3_gen.cpp`, `sd3_links.*`), `core/src/qo100/`, `core/src/pskdsp/` and
`core/src/lorasat/`. Link parameters and formats from SatDump (GPL-3.0, Copyright Aang23 and contributors).

Based on OnAir by Kristijonas Adomaitis - https://on-air.dev

## Modes

| id | C++ row | input | What it reports |
|---|---|---|---|
| `geoscan` | Geoscan | 48 kHz | GMSK 9600 bursts, PN9, CRC; six satellites (choice `link`) |
| `lucky_7` | Lucky-7 | 48 kHz | 4800 Bd FSK bursts (sync on every sample), Si4462 whitening, CRC, frame kind |
| `spino` | Spino | 48 kHz | variable-length frames, CRC |
| `erminaz` | Erminaz | 48 kHz | CCSDS concatenated frames |
| `goes_gvar` | GOES GVAR | 6 MHz | GVAR blocks (descrambled), the visible channel and the four IR channels as pictures |
| `goes_cda` | GOES CDA | 250 kHz | the three CDA telemetry links (BPSK, PM), AOS frames, VCIDs |
| `goes_mdl` | GOES MDL | 1 MHz | MDL frames |
| `gk_2a_cdas` | GK-2A CDAS | 8 MHz | CCSDS frames, VCID table |
| `s_band_ccsds` | S-band CCSDS | 10 MHz | the 46-link S-band table (BPSK / QPSK / OQPSK / PM / FSK, Viterbi, RS, randomiser); link by choice or by frequency |
| `goes_grb` | GOES GRB | 16 MHz | DVB-S2 QPSK 9/10, CADUs, VCIDs 5/6, packets with CRC-32, ABI picture blocks (JPEG 2000) on per-APID canvases, GLM / SUVI / metadata payloads named |
| `gk_2a_uhrit` | GK-2A UHRIT | 30 MHz | DVB-S2 8PSK 2/3 with pilots, CADU CRC-16, packets, xRIT files named from their annotation |
| `qo_100` | QO-100 | 10 MHz | CW beacon lock and LNB error / drift, narrowband signals checked against the band plan, USB listening (48 kHz audio), DATV carriers |
| `psk_demodulator_experimental` | PSK demodulator (experimental) | 250 kHz | blind rate / order / shape / carrier analysis, Doppler-following demodulation, differential decoding, G3RUH / CCSDS, sync-word frames |
| `lora_satellites` | LoRa satellites | 1 MHz | LoRa frames of the satellite presets with Doppler and Doppler-rate hypotheses |

* `links.rs`, `demod.rs`, `rs.rs`, `proto.rs`, `rx.rs`, `tx.rs`: the table links (one receiver, one profile per row). RRC, Gardner timing,
  Costas / PLL, FFT carrier acquisition, NRZ-M, differential QPSK, four-way QPSK ambiguity, coded-sync search over 8 ambiguities x 2
  slips plus Viterbi, CCSDS RS E=16 / E=8 (dual basis, shortened), randomiser before or after RS.
* `s2.rs`: GRB and UHRIT on the DVB-S2 receiver of `rusty-air-sdr-mode-dvbs` (BBFRAME data fields, byte sync search for the 2048-byte CADUs);
  `j2kenc.rs` is the C++ lossless JPEG 2000 encoder (test signal only); decoding uses `hayro-jpeg2000` (Apache-2.0 OR MIT).
* `qo100.rs`: beacon search, fine estimates, the gated alpha-beta tracker, spectra, signals, band plan, SSB, DATV, the test signal.
* `pskd.rs`, `pskrx.rs`: the PSK DSP (channel finder, channeliser, analyser, demodulator, bit decoder, generator) and the receiver.
* `lorasat.rs`: the LoRa satellite receiver on the `rusty-air-sdr-mode-mesh` PHY.

## Tests

`cargo test --release -p rusty-air-sdr-mode-sd3`: 30 tests, about 8 s. SNR is Es/N0 in the symbol rate unless said otherwise.

| Test | Conditions | Result |
|---|---|---|
| Geoscan | 16 dB, +1200 Hz, 80 ppm | frames |
| Lucky-7 | 16 dB, +800 Hz, 50 ppm | frames |
| Spino | 16 dB, -600 Hz, -60 ppm | frames |
| Erminaz | 16 dB, +1500 Hz, 60 ppm | frames |
| CDA 40k BPSK / CDA-N PM | 9 dB, +2 kHz, 40 ppm / 12 dB, 6 s | frames |
| MDL | 12 dB, +5 kHz, 50 ppm | frames |
| CDAS | 9 dB, +20 kHz, 30 ppm | frames, VCID table |
| S-band default link | 9 dB, +50 kHz, 30 ppm | frames |
| S-band coded links (Jason-3, UVSQ-Sat OQPSK, Hinode, Falcon 9, TIMED, CHEOPS, Crew Dragon, CloudSat) | 9 dB (FSK links 16 dB), 1 % of the rate off, 30 ppm | frames on each |
| GVAR | 12 dB, +10 kHz, 20 ppm, 1.6 s | pictures |
| GRB (a 1 Msym/s copy at 2 Msps) | 8 dB, +30 kHz, 30 ppm, 1.5 s | > 100 CADUs, picture blocks and metadata, the canvas pixels equal the sent pattern |
| UHRIT (1 Msym/s copy) | 10 dB, -40 kHz, -30 ppm, 1 s | > 60 CADUs, >= 10 xRIT files, names right |
| JPEG 2000 round trip | 64 x 16, 12 bit | pixels within 1 |
| QO-100 beacon lock | LNB +23 kHz drifting 2 Hz/s, beacons about 52 dB-Hz C/N0; LO 9750 and 10600 (inverted) | locked in 5 s, error within 15 Hz (seen: 1.5 Hz), test carrier within 60 Hz, PSK beacon, SSB tones |
| QO-100 whole downlink | 10 Msps, 3 s | DATV beacon (10 dB) and the 333 ksym/s carrier (8 dB): centre, symbol rate, IF |
| QO-100 listen and dropout | beacons off for 4 s | USB audio tones 5 x over the gaps, held state, lost event, relock within 20 Hz |
| PSK orders | BPSK 1200 at 10 dB, QPSK 9600 + CCSDS at 12 dB, 8PSK 4800 at 18 dB, BPSK 2400 NRZ-M + G3RUH at 10 dB, OQPSK 4800 at 16 dB; offsets +1.5 to -20 kHz, 50 ppm | order, rate within 1 %, carrier, frames equal to the payloads sent |
| PSK Doppler / zoom / noise | BPSK 4800 with 150 Hz/s at 16 dB; BPSK 300 Bd at +4 kHz in the 200 kHz span; noise alone | lock and frames; no lock on noise |
| PSK analyser (unit) | BPSK / QPSK / 8PSK at 25 dB, +700 Hz | rate, order, carrier |
| LoRa satellites | 0 dB SNR, a pass at t = 200 s (about 8.6 kHz Doppler) and near TCA (about -130 Hz/s) | frames, Doppler within 150 Hz |
| Block sizes | 1, 37 and 4096 samples: Geoscan, UHRIT, QO-100, PSK | the same decodes |
| Bad input | every mode: empty, NaN / infinite, huge noise, every parameter, NaN tuning, reset | no panic |

`cargo test --release -p rusty-air-sdr-modes registry` passes (generators into their receivers, bad input).

## Not ported

* Saving to disk (the C++ writer thread): CADU dumps, GRB metadata files, UHRIT xRIT files and GVAR pictures are reported, not written.
* GRB: the product picker (`setProduct`); every canvas is published as its own image instead. Compression types other than JPEG 2000
  (not used on GRB). GLM / SUVI payloads are named and counted, not decoded.
* UHRIT: the xRIT image contents (compressed image data) are not decoded; files are listed by name and size.
* `setBlocking` (wait for the DVB-S2 decoder on recordings): the Rust DVB-S2 receiver decodes in line.
* QO-100: the narrowband auto decoder (FT8 / FT4 / JS8 / PSK31 / CW / RTTY / SSTV slots and the signal identifier), the signal tracker
  classes, the SSB conversation manager (conversations, auto listen, squelch per conversation, recording to WAV, speech to text), the
  remembered-LNB store (`LnbMemory`; the remembered error is the `seed_error_hz` setting), the 8 kHz sound-card path (the audio goes out
  at 48 kHz in `RxOutput`). DATV carriers are measured by a smaller detector than `specx::detect` (plateau, -3 dB width as the symbol
  rate, flatness).
* PSK demodulator: saving the bits to a file, the eye diagram and constellation displays, the |x|^2 / power-law spectrum displays;
  the dial offset of the radio (`tuneOffsetHz`) is the engine's channel offset in Rust.
* LoRa satellites: the C++ cfoTrack loop is replaced (see below).

## C++ bugs fixed and changes

* MDL: the inversion of a negated frame inverted the sync word too; it now leaves the sync word as found.
* Signal time (samples fed) instead of the wall clock everywhere, so results do not depend on the block size or the machine speed.
* GVAR pictures are reduced to 1309 columns; high-rate links throttle decodes to 20 per second of signal (cubesat frames never).
* GRB and UHRIT input rates are 16 and 30 Msps (the C++ 12 and 20 Msps are under the Rust DVB-S2 receiver's 1.755 x symbol rate).
* QO-100 and PSK work in chunks that end at their publication / analysis times, so every block size gives the same decodes.
* LoRa satellites: a bank of Doppler-rate ramp hypotheses per channel (with duplicate removal) instead of cfoTrack, which the mesh PHY
  has no hook for; it decodes at 0 dB through the fastest part of a pass.

## Changes wanted outside the crate

* `THIRD_PARTY.md` / `REUSE.toml`: `hayro-jpeg2000` 0.6 (Apache-2.0 OR MIT) is a new dependency (crate-level in `Cargo.toml`; it could
  move to the workspace dependencies).
* `PORT_STATUS.md`: the 14 rows can be marked done.
