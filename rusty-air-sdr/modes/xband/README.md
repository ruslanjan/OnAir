<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) Kristijonas Adomaitis - https://on-air.dev -->
# rusty-air-sdr-mode-xband

High-rate weather and earth-observation satellite downlinks. These modes are ported from the C++ `core/src/xband`.
The C++ follows SatDump (GPL-3.0, Aang23 and contributors) for the formats and parameters. The CCSDS helpers are
copied from `modes/wxsat` (`src/ccsds.rs`, `src/util.rs`). The copy adds Rice without byte-aligned RSI, a frame-confirm
option on the deframer, and an i16 Viterbi.

## Modes

| id | modulation, symbol rate | FEC | input rate | output |
|---|---|---|---|---|
| `jpss_hrd_npp_noaa_20` | QPSK 15 M | conv. r1/2, NRZ-M | 25 M | VIIRS M/I/DNB channels, true / natural / fire / SST views |
| `jpss_hrd_noaa_21` | OQPSK 25 M | conv. r1/2 | 40 M | as above |
| `eos_db_aqua_aura` | OQPSK 7.5 M, NRZ-M per rail | none | 15 M | MODIS 36 channels, composites |
| `eos_db_terra` | BPSK 13.125 M | conv. r1/2 | 45 M | MODIS |
| `metop_x_band_dump` | QPSK 35 M (inverted) | none | 45 M | AVHRR channels, calibrated temperature, composites |
| `metop_sg_ddb` | QPSK 93.3 M | conv. r1/2 | 140 M | METimage channels |
| `landsat_8_9_x_band` | OQPSK 220.4 M | LDPC (**not decoded**) | 300 M | TIRS from CADUs (`push_cadu`) |
| `landsat_8_9_s_band` | OQPSK 1.067 M | conv. r1/2 | 6 M | frame statistics |
| `proba_s_band_dump` | BPSK 2 M, TM frames | conv. r1/2 | 4 M | Proba-V VEGETATION |
| `proba_v_x_band_dump` | OQPSK 35 M | conv. r1/2 | 45 M | VEGETATION (uncompressed packets only) |
| `gcom_w1` | OQPSK 10 M | conv. r1/2 | 20 M | AMSR2 channels |
| `gcom_c1` | OQPSK 69.4 M | none | 90 M | frame statistics |
| `stereo_high_rate` | BPSK 1.44 M | turbo (**not decoded**) | 3 M | frame statistics from CADUs |
| `oceansat_2_db` | QPSK 21.2 M, own framing, PN | none | 35 M | OCM 8 bands |
| `oceansat_3_l_band`, `saral_l_band` | QPSK 1 M / 0.4 M | conv. r1/2 | 3 M | frame statistics |
| `oceansat_3_x_band_dump`, `saral_x_band_dump` | QPSK 80 M / 16 M | none / conv. | 120 M / 25 M | frame statistics |
| `kanopus_v` | QPSK 61.44 M, own framing | none | 90 M | PSS / MSS pictures |
| `dmsp_rtd` | BPSK 1.024 M, own framing | none | 2 M | OLS visible / IR |

Every mode has these outputs:

- Tables `xb_link` (lock, CFO, frames good and bad, RS corrected), `xb_vcid` and `xb_apid`, every 0.25 s of signal.
- A `xb_constellation` image, and the instrument planes (`xb_ch_<name>`) and products, every 1 s of signal.
- One decode for each new (spacecraft, VCID) pair, at most 256.

The receiver has these parts:

- FFT power-law carrier acquisition, gated on noise.
- RRC filter, Costas loop and Gardner timing loop.
- A search over every phase and IQ ambiguity, with replay of the stored symbols. A hypothesis is kept only once a CADU passes RS.
- Soft Viterbi, the ASM deframer, derandomising, and RS with E=8 or E=16 and interleave.
- AOS or TM demux, then M_PDU packet reassembly.

`XbandRx::push_cadu` feeds CADUs that are already decoded, for example from a `.cadu` file.

Memory is bounded:

- All the planes of a mode share a budget of 96 MB and scroll, keeping only the latest lines.
- APID, VCID and decode lists are capped.
- AVHRR calibration lines are capped.
- Timeouts count signal time, not wall time.

## Tests (`cargo test --release -p rusty-air-sdr-mode-xband`, about 12 s with threads, about 25 s on one)

The tests use one parameterised generator (`signal::XbandGen`) for every link. It produces the instrument packets,
M_PDU, AOS/TM frames, RS, randomiser, convolutional code and NRZ-M, and then shapes the signal with RRC. It adds CFO,
clock ppm, carrier phase, the ambiguity and white Gaussian noise. SNR is Es/N0.

- `every_link_over_the_air`: each of the 20 links decodes at least 2 RS-good frames at 20 dB with a 5 kHz offset.
- Instruments: VIIRS, MODIS (36 bands), AVHRR (with temperatures and maps), AMSR2, TIRS, VEGETATION and METimage.
  The pixels are checked against the generator. OCM, Kanopus PMSS and DMSP OLS are also checked over the air.
- `every_ambiguity_and_offsets`:
  - Saral L-band decodes at all 8 ambiguities at 12 dB.
  - The OQPSK and BPSK links decode with rotations.
  - Saral decodes at -8 kHz and +20 ppm, NPP at 50 kHz and -15 ppm, and MetOp at 30 kHz and +25 ppm.
- `snr_thresholds`:
  - Saral L-band (conv.) at 5 dB gives at least 8 frames (16 seen).
  - MetOp dump (uncoded QPSK) at 12 dB gives at least 10 frames (231 seen).
- Block sizes 1, 37 and 4096 give the same frames.
- Noise, NaN, empty input and short CADUs: no frames, no panic.
- `rusty-air-sdr-modes registry` passes (the whole registry test takes about 38 s; Landsat X runs at 300 Msps).

## Fixes against the C++

- The C++ test generator applied the OQPSK ambiguity to the symbols before shaping, which a real carrier cannot do.
  Here it is a rotation of the shaped signal, and the receiver finds every rotation and Q inversion.
- The C++ grew its image buffers and AVHRR calibration without limit. Here they are bounded.
- Timeouts and the reacquire after lock loss count samples, not wall time.
- The deframer can ask for a confirming second sync (Oceansat-2) before it locks.

## Not ported

- **LDPC decoding** of Landsat 8/9 X-band IQ. TIRS works only through `push_cadu`. Over the air, the test generator
  sends uncoded CADUs.
- **Turbo decoding and ICER** for STEREO. Over the air the test is uncoded, as with Landsat X. No pictures.
- CCSDS 122 (compressed) VEGETATION images for Proba-V X-band. Only uncompressed packets make pictures.
- ATMS for JPSS. MODIS night and thermal calibration. MODIS and VIIRS pixels are raw counts, not calibrated.
- Products (composites, SST, fire) exist only for VIIRS, MODIS and AVHRR. The other instruments give channels only.
- TIRS rows 2 and 3 (only row 1 is kept).
- The GIF animation loop, `.cadu` and image file writing, and the C++ file runner (use `push_cadu` instead).
- Instrument images show only the latest lines that fit the memory budget, not a whole pass.
