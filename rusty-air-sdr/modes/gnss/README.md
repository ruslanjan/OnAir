<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->

# rusty-air-sdr-mode-gnss

The GNSS mode of OnAir, ported from `core/src/gnss` (C++ row "GNSS"). This port is a GPS L1 C/A receiver from
the antenna samples to a position fix. It was written for the Rust port's receiver contract, following the
C++ design (the C++ is also the source of the parity tables, the Klobuchar and troposphere models and the
generator's orbit arrangement). It is not a line-by-line translation.

Based on OnAir by Kristijonas Adomaitis - https://on-air.dev (GPL-3.0-or-later).

## Mode

| id | C++ row | What it does |
|---|---|---|
| `gnss` | GNSS | GPS L1 C/A at 1575.42 MHz, 2.048 MS/s input (the radio runs at 2.4 MS/s and the engine resamples). |

The chain:

* **Acquisition** (`acq.rs`): parallel code-phase search with the FFT. At 2.048 MS/s one code period is 2048
  samples and one bin is 1 kHz, so a Doppler of k kHz is a shift of the input spectrum. A second spectrum mixed
  down by 500 Hz gives the half-kHz bins. Four 1 ms periods are summed without phase, over ±10 kHz (a setting),
  and the threshold is peak / grid mean ≥ 7.5. The Doppler and the code phase are interpolated. One PRN is searched
  every 4 ms on a fresh 4 ms block. After a full sweep with four or more satellites tracked, the next sweep waits 5 s.
* **Tracking** (`track.rs`): up to 12 channels. Early, prompt and late correlators at ±0.5 chip, over one code
  period at a time. The carrier loop uses an FLL for 120 ms, then FLL-aided Costas PLL loops (20 Hz, then 15 Hz).
  The code loop is a second-order DLL (4, 2, then 1 Hz) aided by the carrier. C/N0 comes from the prompt power
  against the input noise power. A channel is dropped below 27 dB-Hz.
* **Data**: bit sync from a histogram of the sign changes, then 20 ms bits. Frame sync looks for the preamble in
  either polarity, with the TLM and HOW parity and a valid subframe ID and TOW. Then every subframe needs all ten
  words to pass parity (IS-GPS-200 Table 20-XIV). Subframes 1 to 3 build the ephemeris when the IODC and the IODEs
  agree. Subframe 4 page 18 gives the Klobuchar ionosphere and the UTC parameters.
* **Measurements and fix** (`solve.rs`): once a second (on the sample count), each channel's transmit time is the
  subframe's TOW plus the whole code periods since then plus the code phase. The fix is iterative least squares in
  ECEF with the receiver clock. It applies the satellite clock (with the relativistic term and TGD), the earth's
  rotation during the signal's travel, Saastamoinen troposphere, Klobuchar ionosphere (once page 18 is decoded)
  and a 5° elevation mask (a setting). One gross outlier is removed when more than five satellites are used. Then
  it computes PDOP and HDOP, and the velocity and clock drift from the Dopplers. The receiver clock is steered to
  GPS time after each fix.
* **Outputs**: a `Fix` decode with `Decode::at(lat, lon)` and height, satellites, DOP, speed, clock drift, GPS
  week / TOW and UTC, every 10 s (a setting). There is one decode per satellite for each new ephemeris. The
  `gnss_sats` table (PRN, state, Doppler, C/N0, elevation, azimuth, ephemeris, in fix, residual) and the
  `gnss_sky` sky plot image (by azimuth and elevation, coloured by C/N0, with PRN numbers) are updated every
  second. The status shows the fix.

**Generator** (`sim.rs`): a sky of up to 9 GPS satellites seen from Vilnius (54.6872 N, 25.2797 E, 140 m). They
come from a 24-satellite constellation with random orbits, keeping those above 10°. Each satellite has its own
quantised ephemeris and the full LNAV message: subframes 1-3, subframe 4 page 18, and dummy pages otherwise. The
signal carries the orbit's delay and Doppler, the satellite clock, the troposphere and the Klobuchar ionosphere.
C/N0 is 41-47 dB-Hz by elevation, in white noise. The orbit is computed by the generator's own arrangement of the
IS-GPS-200 model, not by the receiver's code. The first sample is 3 s before a subframe 1, so a fix comes after
about 22 s. The radio frequency error and the sample clock error can be set.

## Tests (`cargo test --release -p rusty-air-sdr-mode-gnss`, about 10 s)

* `position_fix`: 24 s of the test signal (8 satellites, 41.4 to 45.9 dB-Hz). Every satellite is acquired and no
  false one; each ephemeris matches; C/N0 is within 3 dB (measured 0.4 to 0.6 dB low). The fix is within 30 m
  (measured 2.4 m with PDOP 3.8) and the speed is under 1 m/s. There is one ephemeris decode per satellite and one
  fix decode with the position and the right UTC date. The table and the sky plot are checked.
* `frequency_and_clock_offset`: a radio 3 kHz off and a sample clock 2 ppm fast, 28.5 s with a different sky.
  Page 18 is decoded, the fix is within 30 m (measured 6 m), and the clock drift shows the -571 m/s of 3 kHz.
* `block_sizes_give_the_same_output`: blocks of 1, 37 and 4096 samples give the same decodes, table and status.
* `bad_input_does_not_panic`: empty, random, NaN, infinite and huge input, settings and reset.
* Unit tests: C/A codes against the first 10 chips of IS-GPS-200 Table 3-I. Subframe 1-3 and page 18 round trips
  through the parity encoder and decoder (a flipped bit is refused). Coordinates and troposphere.

Speed (release, one core of a 2.3 GHz Xeon): the receiver takes 0.05 s per second of signal with 8 channels
(about 20 times real time at 2.048 MS/s). Searching takes about a quarter of real time while it runs. The
generator takes 0.09 s per second.

## Not ported

* Galileo E1 (BOC(1,1), I/NAV), GLONASS L1 (FDMA, its strings and ephemeris integration), BeiDou B1I (D1/D2) and
  the "All systems" 50 MS/s tune. The 2.048 MS/s front end cuts Galileo's BOC lobes; these need a wider front end
  (the C++ uses 4 to 50 MS/s).
* SBAS and QZSS on L1 C/A (the codes are the same family; SBAS has its own mode `sbas` in the C++).
* The almanac (subframes 4 and 5) and almanac-aided search order, the position hint and the frequency hint.
* The position / velocity Kalman filter, carrier (Hatch) smoothing, NeQuick G, RTCM 3 / NTRIP, RINEX output,
  the interference detector (`gnss_interf.cpp`; a separate row) and the clock comparison with the computer.
* Week-number rollover uses a reference week from the computer's clock (setting `week`). Leap seconds come from
  page 18 (18 s until then).
* The simulator's multipath, jammer, moving receiver and DC offset options.

## Changes wanted outside this crate

None.
