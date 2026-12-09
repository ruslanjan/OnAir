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
