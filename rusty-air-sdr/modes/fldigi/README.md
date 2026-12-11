<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->
# rusty-air-sdr-mode-fldigi

The HF digital modes of the C++ `core/src/hfdig` folder (the fldigi family), in safe Rust. Every receiver takes complex
baseband at **12 kHz** with the dial (suppressed carrier) frequency at 0 Hz and decodes the upper sideband. The text and picture
modes turn it into 8 kHz audio first (`common::UsbFront`: 12 -> 8 kHz, the complex 200 .. 3800 Hz band-pass of `hfdig_usb.h`), as
the C++ does; HamDRM works on the 12 kHz baseband directly. Every mode has a generator (the C++ test transmitter).

| id | C++ row | what it does | output |
|----|---------|--------------|--------|
| `rtty` | RTTY | Baudot RTTY, 45.45 / 50 / 75 / 100 bd, shifts 85 .. 850 Hz, reverse, unshift-on-space; finds mark / space itself | running text (`rx`), one decode per line |
| `olivia` | Olivia | Olivia MFSK with Walsh-Hadamard blocks, 4 .. 64 tones, 125 .. 2000 Hz | text, callsign decodes |
| `contestia` | Contestia | Olivia with 6-bit characters | text, callsign decodes |
| `mfsk` | MFSK | MFSK4 .. MFSK128 with the K=7 code and interleaver, and the pictures of MFSK16/32/64/128 (Shortwave Radiogram) | text, picture (`mfsk-pic-N`, partial while receiving, decode when done) |
| `thor` | THOR | IFK+ with FEC, THOR 4 .. 100 | text |
| `dominoex` | DominoEX | IFK+, DominoEX 4 .. 22 | text |
| `hellschreiber` | Hellschreiber | Feld Hell, Slow Hell, Hell 80, HellX5 | the received columns as a picture (`hell`), redrawn every 0.5 s |
| `sstv` | SSTV | Robot 36 / 72, Martin M1 / M2, Scottie S1 / S2 / DX, PD50 / 90 / 120 / 180, Wraase SC2-180, Robot 8 / 12 / 24 / 36 B&W: VIS start or start from the sync pulses alone, slant fit, picture noise filter | picture (`sstv-N`, partial about once a second), one decode per picture (mode, VIS, lines, slant, offset) |
| `hamdrm` | HamDRM | HamDRM / EasyPal style digital SSTV: DRM robustness mode A / B / C timing ("A", "B", "E"), 2.3 / 2.5 kHz, 4- / 16- / 64-QAM; frame information with CRC-8, DRM multilevel coding, data groups with CRC-16, files collected over repeats | one decode per file (name, callsign, MIME, size, transmissions); JPEG files also as a picture (`hamdrm-N`); progress lines on the `log` text channel |
| `freedv` | FreeDV | FreeDV 1600: FDMDV modem (16 DQPSK carriers + pilot), Golay (23,12), Codec 2 1300, the varicode text channel | speech as 48 kHz mono audio; the text channel as running text (`text`) and one decode per text line |

## Tests (release, the whole crate about 2.5 s on 8 threads; deterministic noise, SNR = signal power over the noise in 3 kHz)

* RTTY: clean; 45.45 bd / 170 Hz at **-3 dB**; 75 bd / 850 Hz reversed, +75 Hz, 200 ppm clock, 10 dB; noise alone gives < 10 characters.
* Olivia 32/1000: **-8 dB** with +40 Hz and 100 ppm; Contestia 8/250: -5 dB at -300 Hz.
* MFSK16: text and a 32x24 picture at +30 Hz (mean pixel error < 25); **-10 dB** with 150 ppm; MFSK32 and MFSK22 at 0 dB.
* THOR 16: **-8 dB** at +25 Hz and 100 ppm; THOR 100 at 5 dB; THOR 11 at 0 dB. DominoEX 11: **-5 dB** at -60 Hz, 100 ppm; DominoEX 16 at 3 dB.
* Hellschreiber: Feld Hell at 0 dB, Hell 80 at 10 dB, HellX5 clean (rows with ink against blank rows of the last line).
* SSTV: Robot 36 with VIS at 10 dB (mean error 12 of 255 per channel, VIS 8 reported, > 20 partial pictures, one decode); Robot 12 B&W
  **without VIS**, +60 Hz and **300 ppm**, 15 dB; Martin M1 at -40 Hz, 100 ppm, 12 dB. Measured: Robot 36 error 12 at 10 dB, 22 at
  5 dB, 43 at 3 dB, no picture at 0 dB (the FM threshold).
* HamDRM: mode B 16-QAM at 15 dB, the test JPEG (1484 bytes) byte exact and shown; mode A 4-QAM high protection with a third of the
  segments left out of the first transmission, +37 Hz and **100 ppm**, 8 dB: the repeat fills them in; mode E 64-QAM at 22 dB, -20 Hz.
  Thresholds measured: 4-QAM 3 dB, 16-QAM 12 dB, 64-QAM 18 dB.
* FreeDV 1600: text "ONAIR TEST" and > 8 s of speech at **6 dB**; +55 Hz and **150 ppm** at 8 dB (offset estimate within 5 Hz).
  Measured: text and speech from 2 dB (Golay bit error rate 1.2 % at 2 dB, 0.2 % at 4 dB); no sync at 0 dB.
* Every mode: blocks of 1, 37 and 4096 samples give the same decodes; empty, NaN, infinite, 1e30 and random input do not panic;
  30 s of noise gives no decode. Unit tests: Viterbi and interleaver round trips, DRM CRC / PRBS / multilevel code with noise,
  Golay corrects 3 errors, varicode round trip, Codec 2 decodes any bits.

## Bugs of the C++ fixed here

* Hellschreiber receiver: the column phase started at 2 while the blank window was at 12, so the received columns were drawn out of
  step with the text (letters cut and moved); it starts at 0 now.
* HamDRM: after losing a signal the search started again at the start of the buffer, found the frame it had just decoded and decoded
  it again, for ever (an endless loop once a transmission ended inside the buffer). The search now goes on from where the signal
  was lost.
* HamDRM: a data group could ask for up to 65536 body segments per file (unbounded memory); limited to 4096.
* SSTV: modes with the same line time (Robot 12 B&W and Robot 24 B&W) started from the sync pulses always took the first in the
  table; now the one whose sync pulse length matches.

Hardening (not C++ bugs that were seen, but needed for the rules here): HamDRM and FreeDV replace non-finite or huge input by
silence before their filters, and every estimator that can see a NaN falls back to a neutral value.

## Not ported

* RTTY: the automatic analysis of an unknown RTTY signal (`rttyAutoAnalyse`: baud / shift search); baud and shift are settings.
* Keyboard modes: RSID, the "Auto" choice of the variant (the variant is a setting), Olivia / Contestia edge tones, the user's
  TrueType font for Hellschreiber (the built-in Latin-1, Cyrillic and Greek glyphs are there).
* SSTV: manual start / stop, re-decoding a recorded picture with other settings, saving pictures (the host gets `ImageOut`).
* HamDRM: the decoder is the C++ one, which is the OnAir HamDRM layout (DRM-style frame, its own frame information and data groups),
  not the bit-exact EasyPal / QSSTV format; PNG and GIF files are reported but not drawn (only JPEG is decoded to a picture);
  the file history across restarts.
* FreeDV: **700D and 700E** (OFDM with LDPC and Codec 2 700C: the `codec2` crate has no 700C, and the OFDM / LDPC modem was not
  ported), the 2020 modes, the FreeDV transmitter from live speech, the test frame (BER) mode, and the choice of mode (only 1600).
* The C++ FreeDV was never run against a real library; this port was tested only against its own transmitter, as were all
  modes here (no off-air recordings in the repository).

## Third-party code

* `src/freedv/fdmdv.rs`, `src/freedv/mod.rs` (Golay, varicode, the 1600 frame) are ports of codec2 1.2.0 (David Rowe, LGPL-2.1,
  `third_party/codec2`), used under the GPL as LGPL 2.1 section 3 allows; `src/freedv/tables.rs` is codec2's tables with its LGPL
  notice (the varicode table is the PSK31 varicode of Peter Martinez G3PLX, table by Clint Turner KA7OEI).
* `codec2` crate 0.3.1 (Codec 2 in pure Rust by Matt Weeks after David Rowe, LGPL-2.1-only AND MIT) for the 1300 vocoder;
  `jpeg-decoder` 0.3.2 (MIT OR Apache-2.0) for HamDRM pictures; `rustfft`.
* The keyboard modems follow fldigi (GPL-3.0, W1HKJ and contributors; Olivia by Pawel Jalocha SP9VRC) as the C++ did; the tables
  in `src/kbd/tables.rs` are generated from the C++ tables.
* `src/hamdrm/fec.rs` follows ETSI ES 201 980 (DRM) through the C++ `core/src/drm`.

Based on OnAir by Kristijonas Adomaitis - https://on-air.dev
