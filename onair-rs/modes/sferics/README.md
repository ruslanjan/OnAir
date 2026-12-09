<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->
# onair-mode-sferics

Ports of C++ `core/src/sferics`, `core/src/iono`, `core/src/astro`, `core/src/mscatter`.

## Modes

### `sferics_lightning` — Sferics (lightning)
Smoothed power (25 us, at least 16 samples), noise floor from the median of 1 ms block means over 4 s, a threshold
(default 10 dB) over it, impulse start / peak / width; pulses closer than 0.5 ms are one strike, strikes within 0.5 s
one flash. A 100 / 120 Hz impulse train is recognised and left out (0.5 s commit delay). Impulses longer than 5 ms
are rejected. Outputs: one decode per strike, a stats table, a strike table, a 60 minute bar chart, a storm trend
(approaching / receding).

Tests: 30 dB storm, all strikes found within 1 ms, no false strike; 10 - 18 dB strikes with a 12.3 kHz offset: 90 % of
those >= 13.5 dB found (the 32 us smoothing takes about 3 dB off a 40 us sferic), no false strike; noise only: none;
50 and 60 Hz mains trains ignored with strikes still found; blocks of 1 / 37 / 4096 give the same strikes; NaN / huge input.

### `lightning_position_network` — Lightning position (network)
One station: the sferic leading-edge timer (half of the peak, interpolated, with its 1-sigma error, peak, width, rise,
mean frequency), the sample clock disciplined against the ranked time sources (GPS hardware time, GNSS, common view,
PTP / NTP / system clock; weighted fit with a +-50 ppm prior, outlier refusal and restart), the MSK common-view timer
for a VLF / LF reference (16 built-in stations) with a double notch on its carrier ahead of the sferic timer. Each
sferic is one decode (sample time, UTC, error, features, clock); tables: this station, the timing sources, recent sferics.
Server side as pure code (`ltpos::core::ServerCore`): packets with HMAC-SHA256 and the replay guard, common-view
alignment, the matcher, the robust TDOA solver (Gauss-Newton with Huber weights, outlier drop, chi-square test, 95 %
error ellipse, ionosphere hop model), WGS-84 Vincenty geodesics, the strike distance alarm.

Tests: 30 dB: every strike timed within 3 us of its true half-peak edge, no false one; 20 dB with a 40 ppm clock error
and 3 kHz carrier offset: every strike >= 18 dB over the noise timed to 3 us; blocks of 1 / 37 / 4096 identical;
NaN / huge / junk packets. Solver: exact times give the strike within 50 m, a 200 us outlier is dropped. Vincenty's
test line to 1 cm. Packets round-trip, a wrong key or a flipped bit fails, a replay is refused. A simulated network of 6
GPS-timed stations (clock errors -25 .. +40 ppm) through render, timing, packets and the server: 3 strikes located
within 1.5 km, strike times within 15 us. MSK reference at 31 dB in 200 Hz with -17 ppm and 1.2 Hz offset: boundaries
mean < 3 us, scatter < 5 us (C++ test asks < 4 us; measured 4.05), carrier offset found to 0.1 Hz.

### `ionospheric_sounders` — Ionospheric sounders
Chirp sounders of 100 / 125 / 150 / 200 / 500 kHz/s: a ~3 ms Hann FFT detector whose peaks vote for a sweep start per
rate (10 ms cells), sweeps promoted when they keep collecting hits, whole-second starts when locked, sounders with
rate, period, offset, next start, missed sweeps; expected sweeps opened from the period. Every sweep is dechirped
(boxcar decimation, 256-point FFT over 20 kHz of sweep) into a per-sounder ionogram (600 columns of 50 kHz x 200
delay rows of 50 us). One decode per sweep heard; tables: sounders, timeline; image: the shown sounder's ionogram
(swept columns only); `dsp::ionogram_csv` for CSV. Mode rate 2 Msps, default 2 MHz (the test sweeps of 0 - 2.85 and
0 - 9.5 MHz are both in the window there; the C++ default was 10 MHz at 20 Msps).

Tests (500 ksps, 2 MHz): the two test sounders at -10 dB per sample (C++ test signal): both found with their rate,
period (30 / 20 s) and offset (2 / 7 s), every sweep at its exact second, ionogram echo rows exactly at 1.6 / 2.4 and
1.8 / 2.9 ms; at -16 dB with a 1.5 kHz carrier offset: both sounders, periods and offsets; noise only: nothing;
blocks 1 / 37 / 4096 identical; NaN / huge input, retune to NaN and 29.9 MHz.

### `radio_astronomy` — Radio astronomy
Hann-windowed power spectra (1024 .. 16384 bins) averaged over the integration time; each finished integration is
processed: DC spike bridged, on / median - 1 or (on - off) / off with a stored reference, a polynomial baseline
(degree 0 .. 9) fitted outside the line window (-150 .. +150 km/s) and the band edges, smoothing, the peak and the
centroid of its upper half as the radial velocity (radio convention, topocentric) of H I or an OH line. One decode per
integration (velocity, frequency, % over the baseline, S/N when >= 5 sigma), a table, the spectrum plot and a
drift-scan waterfall (one row per integration); `AstroRx::csv` / `dsp::from_csv` for the CSV.

Tests: the C++ test line (-20 dB per bin, 20 km/s FWHM at -42 km/s on a sloped band) in 16 s at 2.5 Msps: found
within 3 km/s, S/N >= 5, height 1 % +- 0.35; -13 dB with the radio 50 kHz off the rest frequency: within 3 km/s;
off-source reference stored then on - off without a baseline fit: within 3 km/s, CSV round trip; noise only: no line;
blocks 1 / 37 / 4096 give identical spectra; NaN / huge input.
