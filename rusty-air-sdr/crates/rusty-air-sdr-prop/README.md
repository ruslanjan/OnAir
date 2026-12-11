# rusty-air-sdr-prop

Radio propagation maths for RustyAirSDR. All the functions are pure maths and
have no I/O. They run on the calling thread. A full HF chart (24 hours x 10
bands) takes some milliseconds, thus call it from a worker thread.

Platform package `geo` (see [docs/PLATFORM_PLAN.md](../../docs/PLATFORM_PLAN.md)).

## Modules

| Module | What it does |
|---|---|
| `hf` | HF sky-wave circuits after ITU-R P.533-14: CCIR foF2 and M(3000)F2 maps (P.1239-4), the epoch-1960 field model for the modified dip, foE, decile factors, E and F2 modes to 9000 km, the long-path method above 7000 km, the 7000-9000 km interpolation, P.372 noise, SNR deciles, circuit reliability, MUF/OWF/HPF. `chart` gives an hour x frequency map with the MUF and LUF. |
| `basics` | Free-space loss, kTB, man-made, galactic and atmospheric noise (P.372), noise-figure cascade, field strength, radio horizon, plane earth and two-ray, knife edge, smooth-earth diffraction, troposcatter, clutter (P.2108), rain, gas, polarisation and ground-wave loss, great-circle geometry. |
| `itu` | P.835 reference atmosphere, P.453 refractivity, P.676-13 line-by-line gas attenuation and slant path, P.838-3 rain coefficients, P.530 and P.618-14 rain attenuation, P.618 scintillation and the section 2.5 sum. |
| `sat` | Earth-space look angles to a fixed satellite, range rate and Doppler of a circular orbit, and a full downlink budget (gas, rain, scintillation, sky noise, G/T, C/N0, C/N, clear-sky C/N, margin). |
| `mode_snr` | The decode thresholds of the RustyAirSDR modes, as measured by the RustyAirSDR sensitivity sweep, for white noise, combined impairments and TU6 fading. |

The ITU tables are `const` arrays in `src/tables.rs`. That file was made
from the C++ `.inc` files with a converter script; do not edit it by hand.

## C++ folders replaced

- `core/src/prop`: `hf_p533.cpp`, `itu_atmos.cpp`, `sat_link.cpp`,
  `mode_snr.cpp`, the physics part of `prop.cpp`, and the tables
  `ccir_maps.inc`, `dgrf1960.inc`, `p1239_deciles.inc`, `p676_lines.inc`.

## Tests

`cargo test -p rusty-air-sdr-prop` (17 tests). The test values come from the C++
tests `tests/prop/test_prop_hf.cpp`, `test_prop_sat.cpp` and the ITU
validation sheets:

- foF2 and M(3000)F2 at six places against an independent evaluation of
  the CCIR coefficients (0.01 MHz).
- The 3000 km MUF against foF2 x M(3000)F2, textbook band behaviour (20 m by
  day, 80 m at night, D-layer absorption, the skip zone), the long-path
  method and the continuity of the 7000-9000 km interpolation, the chart.
- P.676 and P.838/P.618 values from the ITU validation sheets.
- GEO look angles, LEO range rate and Doppler, a Ku-band TV downlink budget.
- The mode threshold table.

## Credits and data

- CCIR (Oslo 1966) foF2 and M(3000)F2 coefficients from the `ccirNN.asc`
  files of the IRI distribution, as given in ITU-R P.1239.
- DGRF 1960 field coefficients (IAGA, IGRF series).
- ITU-R recommendations P.533, P.1239, P.372, P.676, P.835, P.453, P.838,
  P.618, P.530, P.2108.

Dependencies: `serde` (MIT or Apache-2.0).

## Not ported

- `p1812.cpp`, `prop_terrain.cpp`: P.1812 point-to-area paths over terrain
  (no terrain data source in the Rust tree yet).
- `prop_scenario.cpp`: saved scenarios.
- From `prop.cpp`: antenna patterns (`AntennaPattern`,
  `parseAntennaPattern`), the old simple hop HF model (P.533 replaces it),
  and the combined `evaluate`, `evaluateAt`, `findRange`, `computeGrid`
  model switch and coverage grid.
- The cable and antenna presets of the C++ propagation tool.

Based on OnAir by Kristijonas Adomaitis - https://on-air.dev
