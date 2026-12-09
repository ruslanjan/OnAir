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
