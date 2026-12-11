<!--
SPDX-License-Identifier: GPL-3.0-or-later
Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
-->

# rusty-air-sdr-mode-fygeo

Geostationary weather satellites on L band: FengYun-4 and FengYun-2 (China), Elektro-L (Russia) and GK-2A (Korea).
This is a port of `core/src/fygeo`, `core/src/elektro`, `core/src/gk2a` and the shared GOES / CCSDS code of the C++ app.
Based on OnAir by Kristijonas Adomaitis - https://on-air.dev

## Modes

| id | what it does |
|---|---|
| `fy_4_lrit` | FY-4A (DVB-S2 QPSK 2/5, 90 ksym/s) or FY-4B (QPSK 8/9, 120 ksym/s), picked with the `satellite` setting. The DVB-S2 demodulator, LDPC and BCH come from `rusty-air-sdr-mode-dvbs`. CADUs are taken out of the TS (40 byte header + 1024 byte CADU), then VCDU, M_PDU, CP_PDU and xRIT files with the FY-4 header dialect. AGRI JPEG 2000 segments are put together per channel / region / time. Text files go to `text`. Encrypted files (key header ≠ 0) are kept and listed as they came, as the C++ does. |
| `fy_4a_hrit_ii_iii` | The same chain for FY-4A HRIT (QPSK 5/6, 1 Msym/s). |
| `fy_2_s_vissr` | BPSK 660 ksym/s with NRZ-M. A PN follower syncs on the 10000-bit preamble, then the frame is descrambled and unpacked into its lines. Five pictures (4 IR + VIS at half resolution) are built from them. |
| `elektro_l` | The xRIT chain (BPSK, Viterbi, RS, CCSDS) at the Elektro-L HRIT / LRIT symbol rates, plus GGAK. Settings: craft (N3/N4/N5) and link. |
| `gk_2a_lrit` | BPSK xRIT with the GK-2A header dialect. Pictures are JPEG 2000 segments. Encrypted segments are DES-ECB decrypted with a KMA key file that the user supplies (`key_file`: a path, or inline `idx: 16 hex` lines; the text and the binary formats are both read). Until a key is loaded, encrypted segments wait in a bounded queue. |
| `gk_2a_hrit` | The same chain over QPSK, 3 Msym/s. |

JPEG 2000 decoding uses `hayro-jpeg2000` 0.6 (Apache-2.0 OR MIT, pure Rust, `forbid(unsafe_code)`, used without SIMD). It runs inside `catch_unwind` with a pixel cap. The test generators use a port of the C++ lossless encoder (`j2k.rs`). No real KMA key is bundled. `gk2a::TEST_KEY` is only the C++ test-signal key, and only the generator uses it.

## Tests

`cargo test --release -p rusty-air-sdr-mode-fygeo`: 37 tests, about 25 s. In every test the generator's signal goes through the receiver with deterministic noise, and the pictures must come out bit-exact.

- FY-4A LRIT at Es/N0 1.5 dB, +2 kHz, +20 ppm.
- FY-4B LRIT at 8 dB, −1.5 kHz, −20 ppm.
- FY-4A HRIT at 7 dB, +10 kHz, +30 ppm.
- GK-2A LRIT at 7 dB, +3 kHz, +40 ppm.
- GK-2A HRIT at 9 dB, +20 kHz, −20 ppm.
- GK-2A encrypted pictures wait for the key, then decode once it is loaded, in both key formats.
- Elektro HRIT 665k at 6 dB, +15 kHz, +30 ppm.
- Elektro LRIT 128k at 8 dB, −2 kHz, −40 ppm.
- GGAK at 10 dB.
- S-VISSR: exact lines at 14 dB, +12 kHz, +30 ppm; at 7 dB, −8 kHz, −30 ppm the line BER is under 1 %.
- Blocks of 1, 37 and 4096 samples give the same decodes (FY-4, GK-2A, Elektro, GGAK, S-VISSR).
- Random, NaN, empty input and damaged files do not panic.

These SNRs are the tested points, not measured thresholds.

## Not ported

- Elektro-L link 6 (HRIT 1.15 Msym/s OQPSK).
- Decryption of encrypted FY-4 files. The C++ cannot decrypt them either; they are kept and listed.
- Writing results to disk (`saveResults` in the C++). Products stay in memory and go out as `ImageOut` / `TextOut` / `Decode`.
- The C++ panel graphs: SNR / error / rate history and the constellation plot. Status, the link table and the hints are ported.
- FY-4 navigation (header 2) is parsed but not used. There is no map overlay.

## C++ bugs fixed

- GK-2A: the C++ added repeated segments to a picture that never completed (for example, encrypted channels with no key), so one product grew without end. Now a segment number seen again starts a new picture. FY-4 does the same by rows.
- The undelivered raw-file queue (at most 64), the products (at most 60) and the picture pixels (120 M) are bounded.
