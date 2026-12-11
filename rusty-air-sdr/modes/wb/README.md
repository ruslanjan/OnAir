<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->

# rusty-air-sdr-mode-wb

The measurement modes of the C++ app's "Receivers & Analysers" group, ported from `core/src/specx`,
`core/src/specan` (with `app/specan/specan_markers.h`) and `core/src/wb`. They decode nothing: they show
pictures (`ImageOut`), tables (`TableOut`), status and settings (`params`).

| C++ row | id | Rate | What it does |
|---|---|---|---|
| Spectrum explorer | `spectrum_explorer` | 10 Msps | Averaged spectrum and waterfall, a tilted noise floor fit, band occupancy, the list of signals over the floor (centre, -3 dB and 99 % width, channel power, peak, SNR, symbol rate and roll-off of flat-topped carriers), and an optional measurement region. |
| Spectrum analyser | `spectrum_analyser` | 10 Msps | Sweeps of the band at a chosen RBW (FFT size picked as in `specan_res.h`) and VBW (FFT frames averaged per sweep = RBW / VBW), live / peak-hold / averaged traces, the LO spur at DC removed, markers A and B that snap to the nearest peak (5 bins) with their delta, channel power and 99 % occupied bandwidth of a channel, the band allocation label of the centre. |
| Signal workbench | `signal_workbench` | 2 Msps | Takes a capture (0.25 s by default) and takes it apart: spectrum, floor, peaks, -3 / -20 dB / 99 % widths, SNR, power over time and bursts, symbol rate (cyclostationary lines of three features), a modulation guess, then demodulates the band (ASK/OOK, 2-FSK, 4-FSK, MSK, GMSK, BPSK, QPSK, 8PSK, 16-QAM) with constellation, eye, frequency offset, deviation, symbol SNR and the first bits. Then the next capture. |

Shared code: `common.rs` (windows, FFT, Welch, RRC taps, filters, interpolation, band extraction with
`rusty_air_sdr_dsp::Mixer` + `Resampler`, PRNG), `frames.rs` (streaming FFT frames, at most 4 Msps through the
FFT as in the C++ explorer), `measure.rs` (the explorer's measurement maths, used by all three), `plot.rs`
(traces, waterfall, constellation and eye pictures; no text, the scale is in the title).

## Tests (`cargo test --release -p rusty-air-sdr-mode-wb`, about 7 s)

- **Explorer** (1 Msps): the test signal (RRC QPSK at fs/16, roll-off 0.35, at -0.2 fs, -20 dBFS, and a CW
  carrier at +0.15 fs, -30.5 dBFS) at 20 dB SNR: exactly 2 signals; QPSK centre within 1 % of Rs, -3 dB width
  within 5 % of Rs, flat top, symbol rate within 5 %, 99 % width within 5 % of the theoretical 1.17 Rs, channel
  power within 1 dB; CW peak within 2 bins and 1 dB. Noise only: no signal, floor within 1 dB. Region power within 1 dB.
- **Measurement maths**: RRC carriers with roll-off 0.20 / 0.25 / 0.35 at 40 dB: -3 dB width within 3 % of Rs,
  -26 dB within 5 % of Rs (1 + ro), roll-off picked right, SNR within 2.5 dB, power within 0.5 dB, 99 % width
  within 4 % of theory; a tilted floor within 0.5 dB.
- **Analyser** (2 Msps, 25 dB scene): markers on the two carriers within one bin and 0.3 / -1.6 dB (Hann
  scalloping), delta within 2 bins and 1.6 dB, channel power of the noise-like carrier within 0.5 dB, its 99 %
  width within 5 %; the DC spur removed (and present, at its -40 dBFS, with the removal off); peak hold >= live.
- **Workbench** (250 ksps, 0.4 s captures, carrier offsets of 5 to 40 kHz), Es/N0 per kind: 2-FSK 4800 Bd 18 dB,
  4-FSK 4800 Bd 22 dB, MSK 9600 Bd 18 dB, OOK 2400 Bd 20 dB, BPSK 9600 Bd 15 dB, QPSK 9600 Bd 18 dB,
  8PSK 9600 Bd 22 dB, 16-QAM 9600 Bd 25 dB: the modulation is guessed right, the symbol rate within 1 %, the
  centre within 0.1 Rs, bit errors under 0.5 % (16-QAM: symbol SNR over 18 dB). A 200 ppm clock offset is
  followed: bits right and the rate within 1 Bd of 9601.9 (measured over the second half of the capture). QPSK 20 kBd at 20 dB: 99 % width
  within 6 %, -3 dB within 10 %, SNR within 2 dB. A burst of 0.5 s between noise: start within 5 ms, length within
  15 ms. Symbol-rate estimator alone (no band filter, 37 dB Es/N0 = 25 dB over the band as in the C++ test):
  2-FSK, 4-FSK, GMSK, OOK, BPSK, QPSK, 8PSK, 16-QAM within 2 %. Demodulators alone at 16 samples a symbol:
  BER < 0.2 % for 2-FSK / MSK / OOK at 15 dB, BPSK at 12 dB, QPSK at 15 dB, 4-FSK / 8PSK at 20 dB.
- All three: feeding blocks of 1, 37 and 4096 samples gives the same result; NaN, infinity, huge, empty and
  random input do not panic; settings are checked.

## Changes from the C++ (bugs fixed, behaviour changed)

- The workbench is a live mode: it analyses the latest capture of the input instead of a file.
- Workbench 99 % bandwidth, centre and SNR: the C++ took 99 % of all the power over a percentile floor,
  which the noise's own scatter spreads over the whole band at low SNR. Here they come from the strongest
  signal found by the explorer's detection, with nearby regions of the same signal (FSK tones, FM lines)
  joined; the SNR is the spectral top over the floor (about Es / N0 of a root-raised-cosine carrier).
- Workbench bursts: the C++ joined the bursts alone for the symbol rate and the demodulation, which cut the
  off symbols out of an on-off keyed signal. Here bursts closer than 32 symbols are joined with what lies between.
- FSK / ASK discriminators get the band only (1.2 times the 99 % width) first: a discriminator in the full
  extraction band clicks at low SNR.
- The modulation guess is new (the C++ used its signal identifier, not ported): constant envelope against the
  noise's own envelope spread, FSK levels and index, OOK levels, x^2 / x^4 / x^8 lines measured against their
  neighbourhood, C42 for QPSK against 16-QAM.
- 16-QAM is new in the generator and the demodulator (decision-directed carrier loop after 4th-power acquisition).
- The generator's SNR is Es / N0 (C++: over the whole sample rate).
- The analyser has no sweep over a range (no retuning in this API): it analyses the band it is given, at
  10 Msps instead of the HackRF's 20 Msps native sweep. The explorer stays at the C++'s 10 Msps.

## Not ported

- Analyser: the HackRF native sweep (`SaSweepTap`) and the stepped sweep across 1 - 6000 MHz with stitching
  (needs retuning from a receiver), CSV export, the persistence display, presets; the dish tools in
  `core/src/specan` (burst monitor of a watched frequency, geostationary look angles, LEO Doppler detection,
  LNB calibration, rotator scan).
- Explorer: sweeps / panorama, LNB and converter offsets, bookmarks, frequency text parsing, the signal
  identifier and the scan proposals (`scan_propose.cpp`, `app/specx/specx_ident.cpp`, `general_auto_ui.cpp`).
- Workbench: file loading (WAV / MP3 / IQ formats, `wb_source.cpp`; the engine's file source does this),
  real (audio) input and the Hilbert path, AM / FM / SSB / CW audio demodulation and AFSK, the bits tools
  (`wb_bits.cpp`: views, pattern search, bit operations, export), CSV / file export (`wb_export.cpp`), the
  waveform and spectrogram views with cursors (`wb_view.cpp`), the signal identifier.
