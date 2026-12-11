<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->

# rusty-air-sdr-mode-atv: analogue television

Port of the C++ `core/src/atv`, `core/src/fpv`, `core/src/mac` and
`core/src/muse`. Every mode has a generator (the built-in test signal) and a
receiver. Pictures go out as `ImageOut` key `video` (at most 960 px wide, at
most about 10 pictures a second). Sound goes out as `AudioBlock` at 48 kHz.
Teletext and closed captions are decoded with `tvcore`.

| C++ row | id | rate | what it does |
|---|---|---|---|
| Analog TV | `analog_tv` | 10 Msps | Finds the vision carrier and the sound spacing (M, B/G, I, D/K, L) by FFT. Demodulates the VSB carrier with a complex Nyquist filter and a carrier PLL (positive and negative modulation). Line and field sync, then PAL, NTSC or SECAM colour, chosen automatically by a trial state machine. Sound: FM mono, AM (L), A2 / Zweikanalton stereo or dual, NICAM-728 stereo or dual. Also decodes WSS, teletext (pages as text, `Teletext P100: ...`) and EIA-608 captions. |
| FPV video (analog) | `fpv_video_analog` | 20 Msps | FM video of analogue drone links: discriminator with phase unwrapping, PAL or NTSC picture with sync high or low, 6.0 / 6.5 MHz FM sound subcarriers. Channel table for bands A, B, E, F, R, L and 1.2 GHz, and a channel scan from a 1024-point FFT. |
| MAC | `mac` | 20 Msps | D2-MAC and D-MAC packet over FM: line and frame sync, the line-625 SDF/RDF, packets with Golay(23,12), service information (channel name, network, country), conditional access (EuroCrypt detected), 4:3 / 16:9, and companded 32 kHz digital sound (mono, resampled to 48 kHz). The picture is time-compressed Y and line-sequential U/V. |
| MUSE | `muse` | 32 Msps | Japanese Hi-Vision (1125 lines, 16:9) on FM. Discriminator, 9.8 MHz low-pass and receive root-raised-cosine. Line sync on the HD sync edges with an alpha-beta loop, frame anchor on rows 1 and 2, level fit on the 16/128/239 references, and the Hamming-coded control signal. Then the museld non-linearity, de-emphasis and inverse gamma, diamond-filtered luma, line-sequential chroma and the SMPTE 240M matrix, at 1122 x 1032 shown at 960 x 540. AFC from the level fit. Picture only. |

## Tests (`cargo test --release -p rusty-air-sdr-mode-atv`: 28 tests, about 15 s)

CNR is the carrier to noise in the stated bandwidth (8 MHz for analogue TV,
16 MHz for FPV, 27 MHz for MAC, 20 MHz for MUSE). "Bar error" is the mean
RGB error on the colour bars, on a 0..255 scale.

* **Analog TV**
  * PAL B/G with NICAM and teletext at CNR 30: bar error < 6, SNR > 20 dB, NICAM stereo tones, teletext page 100 decoded.
  * NTSC M with captions and FM sound at CNR 30: bar error < 8, caption text decoded.
  * SECAM L (positive modulation, AM sound) at CNR 35: bar error < 8.
  * PAL D/K with A2 stereo, 150 kHz carrier offset and a 40 ppm clock error.
  * System I locks at CNR 20 (bar error < 20).
  * Composite decoder for every colour system; VBI, NICAM and A2 round trips; a flat VSB chain.
  * Block sizes 1, 37 and 4096 give the same decodes.
  * Random noise, NaN, infinity and empty blocks do not panic.
* **FPV**
  * PAL at CNR 20 with a 300 kHz offset: bar error < 10, 1 kHz tone on 6.5 MHz, channel decoded as `A4 / R5`.
  * NTSC with sync high and 6.0 MHz sound at CNR 25.
  * Channel plan.
  * Block sizes and bad input.
* **MAC**
  * D2-MAC at CNR 20 with a 250 kHz offset: bar error < 8, channel and network names, line 625 data, the 1 kHz tone.
  * D-MAC scrambled: the scrambling and EuroCrypt are detected and the sound is not played.
  * Code round trips (Golay, BCH, Hamming, CRC, SI).
  * Block sizes and bad input.
* **MUSE**
  * At CNR 40 over 7 frames (the generator's loop wraps six times): luma PSNR 51 dB (needs 28), no missed lines, no bad frames, control signal decoded.
  * At CNR 20 with a 400 kHz offset and a 50 ppm clock error: luma PSNR 32 dB (needs 26), AFC within 60 kHz.
  * Control-signal Hamming round trip with errors.
  * Block sizes 1, 37 and 4096 give the same frames.
  * After noise, NaN, huge values and empty blocks, the receiver still locks.

`cargo clippy -p rusty-air-sdr-mode-atv --all-targets -- -D warnings` is clean.

## Not ported

* **Analog TV**
  * Systems A, E and L′ (band I SECAM L).
  * VPS (line 16) and the SECAM identification "bottles".
  * The C++ capture-file recording and still snapshots.
  * Teletext is shown as page text only (no full page graphics or navigation UI).
* **FPV**: recording and snapshots.
* **MAC**
  * B-MAC and C-MAC.
  * Stereo, linear (non-companded) and second-language sound.
  * Teletext carried in MAC packets.
  * Descrambling (scrambled pictures are detected, not decoded).
* **MUSE**
  * Sound (the DANCE / `muse_audio.cpp` decoder) is not ported: the mode is picture only.
  * The four-field still-picture path (every frame is decoded as if moving, as in the C++).
  * The 62.5 Msps real-RF input of the C++ demodulator (the engine feeds complex IQ).

## C++ bugs fixed

* **MUSE test signal seam:** `MuseSynth` cut one frame period from the middle of a three-frame FM render. The period was rounded to whole samples and the FM phase did not match at the cut, so every loop had a phase step and a timing slip. The Rust generator interpolates and modulates as a stream: the symbol clock and the FM phase run on with no seam.
* **MUSE false lock:** the C++ sync left Track only after 64 missed lines in a row. On noise, or on the wrong edge, picture edges kept it "locked" for ever. Now a leaky miss/re-anchor rate above 30 % sends it back to acquisition.
* **MUSE bounds:** frames queue at most 4 deep, and the sample store is capped.
* **MUSE carrier offset:** the C++ needed the offset set from outside. Now an AFC reads it from the level fit, skipping the frame demodulated before each change.
* **Unbounded MAC map:** the C++ map of sound packet candidates grew without limit. It is now capped at 64 entries.
* **EIA-608 captions:** the C++ read the bits at a fixed time after the sync. The decoder now finds the start bits (searching ±1.5 µs around the nominal time) and reads each bit as a mean over its middle half.
* **NICAM false lock:** the C++ could stay on a wrong bit phase. A lock that misses the frame alignment word 4 times in a row is now dropped, and that bit phase is avoided when the decoder locks again.
* **No panics:** every receiver drops NaN and infinite input, and accepts empty and 1-sample blocks.

Parts of the MUSE code are adapted from museld, GPL-3.0-or-later, Copyright 2024-2026 Staffan Ulfberg.

Based on OnAir by Kristijonas Adomaitis - https://on-air.dev
