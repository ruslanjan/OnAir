<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->
# rusty-air-sdr-mode-ifkp

IFKP (Incremental Frequency Keying Plus, the fldigi keyboard mode), port of `core/src/ifkp` and the IFKP side of
`core/src/fsq` (`kbd33.cpp`, `kbd33_station.cpp`, `kbd33_gen.cpp`). Group "Amateur - Text Modes".

| id | what it does |
|----|--------------|
| `ifkp` | 33 tones 11.719 Hz apart (387 Hz band); the data is the step from the previous tone; base-29 / base-32 varicode. Speeds 0.5 / 1.0 / 2.0 (1.95 / 3.9 / 7.8 baud) found automatically (or set with the `speed` setting). Finds the band, the tone grid, the speed and the symbol timing itself; AFC on the phase turn of the winning tone and an early / late symbol clock. Running text on the `IFKP` text channel; one `Decode` per finished line (text, speed, tone grid, SNR, callsigns found in it); the status line shows speed, grid, AFC, quality and the calls heard. |

Input: 12 kHz complex baseband with the dial (suppressed carrier) at 0 Hz and the upper-sideband audio at positive
frequencies (100 .. 3900 Hz searched), as the other HF text modes; it is resampled to the 8 kHz the modem runs at.
The modem (`src/kbd33.rs`) is the FSQ modem of `rusty-air-sdr-mode-cw` (`fsq/kbd33.rs`) with the IFKP spacing, speeds,
varicode (symbol 28 = space, symbol 0 = idle, 28 + 30 = new line) and idle character; the helpers (`Rng`, FFT, noise,
test harness, callsign finder) come from `rusty-air-sdr-mode-cw`.

The generator is the C++ test station: "cq cq de LY2ABC ifkp test k" at speed 1.0, 1500 Hz, 8 dB in the 387 Hz band,
repeated after a 2 s pause.

## Tests (`cargo test --release -p rusty-air-sdr-mode-ifkp`: 6 tests, about 0.5 s)

Deterministic SplitMix64 noise; SNR = tone power over the noise in the 387 Hz band of the 33 tones.

* Test station at speed 1.0, **3 dB**: the whole line decoded, callsign LY2ABC and speed 1.0 reported.
* Speed 2.0 at 2213.7 Hz and speed 0.5 at 811.3 Hz (off the tone grid), each with **100 ppm** clock error and
  **2 Hz/min** drift, 10 dB: found by itself, line decoded, the right speed reported.
* Measured threshold (whole line exact, 3 seeds): every speed 3/3 at 0 dB, 0/3 at -2 dB (that is -9 dB in 3 kHz).
* Blocks of 1, 37 and 4096 samples give the same text and decodes; random, NaN, infinite, huge and empty input does not
  panic; 30 s of noise gives no decode. Varicode round trip (with a new line); the speed setting refuses bad values.

## Not ported

* Listen (the audio of the signal), volume / mute, the My Call setting (FSQ only in the C++ as well).
* The waterfall spectrum and tone-use bars of the C++ screen (`takeSpectrum`, `toneUse`, `occupied`): only the status
  line and the text.
* The generator's fading, echo and several-signals options (one signal, white noise, clock error and drift only).
* The transmitter (`TxSession`): receive only.
* Not checked against a real IFKP transmitter or recording (neither was the C++).

## Changed from the C++

* The C++ ran the band search on each `feed()` call; here the stream is cut into fixed 512-sample pieces, so the output
  does not depend on the caller's block size (as in the FSQ port).
* A line goes out as a `Decode` (the C++ kept IFKP lines only in its screen text).

## Third-party

The tone spacing, symbol lengths, the 33-tone differential keying rule and the varicode tables follow fldigi's IFKP
modem (W1HKJ, Dave Freese and fldigi contributors, GPL-3.0-or-later), as in the C++ (see THIRD_PARTY.md, "fldigi (FSQ
and IFKP modems)"). The receiver and the generator are RustyAirSDR code.
