<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->
# rusty-air-sdr-mode-sferics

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

### `meteor_scatter` — Meteor scatter
48 ksps in (any rate >= 3 kHz works), a CIC front to the 12 kHz work rate (3 .. 48 kHz), a 1024 .. 8192-bin
spectrogram, the beacon line (GRAVES 143.050 MHz or any CW beacon) found and followed, a per-bin background and an
echo tracker next to the line: each ping gives its start, duration, peak over the background, Doppler, drift and
underdense / overdense type (one decode each); broadband bursts are rejected. Tables of the state, the newest pings
and the meteor showers around today; images of the pings per hour (24 h) and day (30 d) and an echo waterfall
(+-500 Hz around the beacon); `MscatterRx::csv` for the CSV log. The generator gives the beacon, echoes (10 ms rise,
exponential decay, flat top for overdense), noise and optional bursts, with its list of pings.

Tests (the C++ scenarios): at 240 ksps, the beacon 40 dB over the noise in 100 Hz moved 37.5 Hz, four pings of 18 .. 30 dB
(one overdense) and 40 ms bursts: all four found (start -0.35 / +0.25 s, Doppler +-9 Hz, peak -7 / +4 dB, duration
0.6x .. 1.8x + 0.4 s, type), beacon SNR 52.3 +- 3.5 dB, >= 2 bursts rejected; 48 ksps with the beacon at 30 dB and
1234 Hz below the centre: 18 and 26 dB pings found; random default signal for 60 s: >= 80 % of pings; 150 s of noise
and beacon: no pings; no beacon: nothing; beacon at -3200 Hz; 2 Msps; blocks 1 / 37 / 4096 identical; NaN / huge
input; counts per hour / day, shower calendar, CSV line.

## Not ported
- Lightning position: the UDP transport (sending packets, station / server roles, the server running inside the
  receiver; `ServerCore`, the packets and the HMAC are ported and tested as pure code), the hardware GPS time board and
  GNSS marks from the engine (`add_mark` exists for them). No HTTP service is involved, so there is no ureq client.
- Ionospheric sounders: ionogram scaling (iono_scale.cpp: traces, foF2, MUF, known-sounder identification), the
  observation log fed by other modes (iono_obs) and saving / loading results.
- Radio astronomy: frequency switching (needs the receiver to retune the radio), the H-line toolkit (Y-factor
  calibration, LSR correction, sky position / sidereal time, Gaussian fits, LV map, FITS export) and EME.
- Meteor scatter: GRAVES satellite echo matching (line tracker with TLEs) and writing the CSV log file (the lines are
  built by `MscatterRx::csv` / `dsp::csv_line`).
