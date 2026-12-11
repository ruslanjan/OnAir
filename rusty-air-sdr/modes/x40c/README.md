<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->

# rusty-air-sdr-mode-x40c

These are nineteen measurement modes ported from `core/src/x40/x40_*.cpp`. Eleven are in the family "Meters" and eight in
"Interference Hunting". The decoder frame in `src/common.rs` comes from x40a: a `Decoder` plus a `Sink` of rows, and
telemetry made of a headline and facts.

Every mode publishes these outputs every 0.25 s:

- `TableOut` "<id>-facts", with the status and the facts.
- `TableOut` "<id>-events", with the newest 200 rows.
- Each row is also written to the text channel "events".

Modes that have a plot also publish:

- `TableOut` "<id>-plot<n>", with the columns curve, x and y.
- An `ImageOut` with the same key: a 480x220 line chart, sent every 4th report.

Input is cleaned before use: NaN becomes 0, values are clamped, and blocks are cut. All buffers and lists are bounded.
Nothing uses `unsafe`. `src/tracks.rs` is the peak tracker that intermod, spur_finder and birdie share; it keeps at most
240 snapshots and 2000 tracks.

`PORTED.tsv` maps each C++ row name to its Rust id.

## Modes

| id | Rate | What it reports |
|---|---|---|
| sinad | 48 k | FM SINAD with a 1 kHz notch (also SNR and THD), tone deviation, carrier offset. Logs the 12 dB SINAD crossing |
| fsk_analyser | 250 k | FSK level count (2/4), shift, centre, baud rate, modulation index, MSK/GMSK/GFSK guess, level spacing |
| yfactor | 250 k | Y factor from noise-source on/off steps, noise figure for ENR 5/6/15 dB and for a user ENR table (param "enr") |
| cw_keying | 48 k | Speed in wpm, weight (dot:dash and gaps), character and word gaps, rise and fall times, clicks, chirp, carrier offset |
| noise_floor | 2 M | Floor of 16 sub-bands logged over time. Logs rises and falls per sub-band and whole-band gain steps |
| nfm_dev | 48 k | Peak and RMS deviation, offset, CTCSS tone (standard table) with its deviation, over-deviation |
| afsk_tuner | 48 k | Mark and space tones of each burst, their twist, deviation, the closest standard pair (Bell 202 / V.23 / 300 Bd) |
| tx_stability | 48 k | Per key-up: start offset, warm-up step and settling time, drift in Hz/min, final offset |
| papr | 1 M | PAPR, crest factor, CCDF at 1/0.1/0.01/0.001 %, a guess (Gaussian, constant envelope, clipped, impulsive), CCDF plot |
| occ_bw | 1 M | 99 % power bandwidth, -26 dB and x dB bandwidths, centre, SNR, adjacent-band power, spectrum plot |
| glitch | 2 M | Stream faults: dropped samples, repeated blocks, zero runs, DC/constant blocks, sudden level steps |
| plnoise | 250 k | Impulse noise synchronised to the mains (100/120 Hz or half-wave 50/60 Hz), rate, phase stability, pattern gone |
| occupancy | 2 M | Channel occupancy: per-channel duty cycle, transmissions with start, length and level, duty-cycle plot |
| intermod | 2 M | Carriers whose level fades follow 2f1-f2 / 2f2-f1 / f1+f2 / f1-f2 of two others (product found or not provable) |
| spur_finder | 2 M | Images, harmonics, spurs and DC/LO leak related to a strong carrier, with image rejection |
| hop_analyser | 2 M | Frequency-hopping signal: hop rate, dwell time, channel count, spacing, span |
| birdie | 2 M | Carriers present in 90 % of the last minute: level and its spread, drift Hz/min, scatter, bare or modulated |
| burst_finder | 2 M | Short bursts: frequency, width, length, level; repeating sources with period and jitter |
| spec_kurt | 2 M | Spectral kurtosis per bin: pulsed or impulsive RFI among Gaussian noise, with an SK plot |

## Tests

`cargo test --release -p rusty-air-sdr-mode-x40c` runs 62 tests in a few seconds. Every mode has three or four tests:

- A generated signal with its parameters, checked against what the mode reports.
- A negative case, such as noise only or a steady carrier.
- `blocks_and_robust`: blocks of 1, 37 and 4096 samples give the same events. At the production rate the test also feeds
  an empty block, NaN and infinity, values of 1e30, and a reset. None of these may panic.

Most tests run below the production rate to save time. The tests use these SNRs (CNR is the carrier-to-noise ratio):

- sinad: 40 dB, and a low-CNR case at 0 dB in 48 kHz that must be logged as under 12 dB SINAD.
- fsk_analyser: CNR 25 to 35 dB in 250 kHz, for 2-FSK, MSK, GFSK (BT 0.5) and 4-FSK.
- cw_keying: 25 to 30 dB.
- nfm_dev: 30 dB.
- afsk_tuner: 20 to 30 dB.
- tx_stability: 25 dB.
- occ_bw: 25 dB in band; the reported SNR is checked to ±1.5 dB.
- occupancy: 12 to 15 dB.
- hop_analyser: 20 dB in a bin.
- burst_finder: 22 to 25 dB.
- intermod: a product about 20 dB under 50 dB carriers.
- spur_finder: 30 dB image rejection.
- birdie: carriers 20 to 35 dB over the noise of a bin, with drift checked to ±5 Hz/min.
- yfactor: a 6 dB noise step (ENR 15 dB gives NF 10.3 dB).
- noise_floor: a 6 dB rise.
- The others use their own generated noise and impulses.

## Changes from the C++

- **cw_keying**: the character and word gap statistics in the C++ were inside a comment, so they were never computed. They
  are now. Marks only start once the noise floor is known, because the C++ could stick in a mark at start-up.
- **fsk_analyser**: the "levels equally spaced" check compared against 3.0 instead of a tolerance of 0.12. Lines are now
  judged against the local background instead of the global maximum, because the C++ missed 4-FSK.
- **occ_bw**: the noise floor came from the median divided by 0.693. That is right for a single periodogram, not for
  averaged spectra. It now uses (1 - 1/(9K))^3.
- **spec_kurt**: the same 0.693 bias fix.
- **burst_finder**: wide bursts broke into fragments. Gaps of 6 dB or more are now bridged, and an open burst takes in
  every group inside its extent.
- **occ_bw** and **tx_stability**: time is counted from frames, because the C++ clock advanced 0.5 s per 1 s evaluation.
- Collections the C++ let grow without limit are now capped: plnoise impulses, the tracker's tracks, and reported carriers.

## Not ported

- The noise-source configuration dialog (`NoiseSourceConfig`). Its ENR table is the text param "enr" instead, as
  `MHz:dB` pairs.
- Click-to-tune from a row. The offset is stored as the row field "offset_hz", but nothing acts on it.
- The C++ `obwHz` telemetry field that occ_bw set, which `general_auto.cpp` and `sig_ident.cpp` read. Here the bandwidth
  is only in the facts table and rows.
- Several C++ modes drew custom widgets. Here only papr, occ_bw, noise_floor, occupancy and spec_kurt have a plot table
  and image; the other modes report facts and rows only.
