<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->

# Test data

| File | Source | Used by |
|---|---|---|
| `tetra_392775_72k_dc.cs8` | The first 1.0 s of a real recording made with OnAir (`onair_tetra_392.775MHz_2Msps_20261205-174020.cs8`, 2 Msps cs8, centre 392.775 MHz). It is resampled to 72 kHz (FFT, the band ±36 kHz kept), scaled to a peak of 100 and stored as interleaved signed 8-bit IQ. The radio's DC spike is kept: the TETRA carrier (MCC 401, MNC 11, colour code 43) is on it. | `src/tetra/tests.rs`, `real_recording_with_dc` |
