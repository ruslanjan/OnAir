# rusty-air-sdr-mode-cishf

CIS (Russian) HF data modes and the FSK part of STANAG 4481, receive only. Port of `core/src/cishf` and
`core/src/hfutil/hfu_4481.cpp`. Written from public descriptions only (sigidwiki, Wavecom notes, SHOC mode sheets); the
CIS 36-50 frame layout follows the notes in the Rivet decoder (Ian Wraith, GPL-3.0-or-later, `CIS3650.java`), read as a
description by the C++: no code taken.

The CIS receivers read complex baseband at **12 kHz**, the dial (suppressed carrier) at 0 Hz, the upper sideband at +f Hz.
STANAG 4481 reads **24 kHz**. Every receiver shows a parameter table (`params` or `channels`), its running text on the
`rx` channel and its events / messages as decodes. Generators: the C++ test signals, looped with a gap, 30 dB SNR.

| id | C++ row | what it does |
|---|---|---|
| `cis_bee` | CIS-36-50 / 50-50 (BEE) | 2-FSK, shift and polarity found; demodulators at 36, 50, 75, 100 and 150 Bd at once. The 44-bit start word (21 ones), the 70-bit session key sent twice, the 3:4 characters as hex, the end of message (0x77 x 3), follow-on messages. One decode per message (start word, key, characters as hex, 3:4 failures). Nothing is decrypted. Settings: forced speed and shift. |
| `cis_14` | CIS-14 | 2-FSK 96 Bd; the 14-bit frame found from its period (two constant state bits); every frame's state bits, two 5-bit words and parity bits shown raw (the parity rule is not published, so not checked). Settings: forced speed and shift. |
| `cis_12_ms5` | CIS-12 (MS5) | The 3300 Hz pilot and its offset, the 12 carriers 700 - 2900 Hz at 120 Bd, the symbol clock, DBPSK / DQPSK, and the raw phase step of every carrier per symbol. |
| `cis_36_mfsk` | CIS-36 (MFSK) | Identification: tone count, 40 Hz spacing, 10 / 20 / 40 Bd, the double gaps of the control tones. |
| `cis_ofdm_hdr` | CIS OFDM HDR | Identification: band, useful symbol and guard from the cyclic-prefix correlation, symbol rate, carriers, carrier PSK order; names CIS-45 (40 or 33.3 Bd), CIS-60, CIS-93. |
| `cis_128` | CIS-128 | Identification as above: about 128 carriers at about 21 Bd (the 6 kHz form is named if it fits). |
| `cis_3000` | CIS-3000 | Identification: the symbol-rate line and the 8-PSK carrier line of a single carrier at 3000 Bd. |
| `stanag_4481_fsk` | STANAG 4481 FSK | Single channel (+-425 Hz, the pair found anywhere 300 - 3300 Hz) or up to 16 sub-carriers at 255 + 170 n Hz (+-42.5 Hz). Per channel: speed (45.45, 50, 75, 100 Bd) and ITA2 start-stop text, or "sync" (encrypted) with its speed and bit count. |

## Tests (`cargo test --release -p rusty-air-sdr-mode-cishf`, about 7 s)

Generator + white noise (SNR in 3 kHz) through the receiver, deterministic noise:

* BEE: a 40-character message read exactly (key, every character, end of message) at 10 dB with +37 Hz / +60 ppm, at
  100 Bd traffic with -55 Hz / -40 ppm, and down to **-4 dB** (at -6 dB about one character in 40 fails the 3:4 check).
  Polarity is checked.
* CIS-14: at least 120 frames in a row read exactly at 10 dB, -42 Hz, +80 ppm; 100 in a row at **0 dB**.
* CIS-12: over 90 % of the 400 symbols' phase steps right (all 12 carriers) at 15 dB DQPSK (+23 Hz, +50 ppm), 10 dB
  DBPSK (-31 Hz, -50 ppm); over 80 % at **12 dB** DQPSK. Below that the PSK order is not settled and the steps show `?`.
* CIS-36: identified at 10, 20 and 40 Bd with +-50 Hz / +-50 ppm, speed right; down to **0 dB**.
* OFDM HDR: the four variants named at 15 dB with offsets; CIS-93 down to **3 dB**.
* CIS-128: named at 15 dB (+26 Hz, -40 ppm), down to **7 dB**; an HDR signal is not named CIS-128.
* CIS-3000: named at 20 dB (-38 Hz, +50 ppm), down to **15 dB**; CIS-12 is not named CIS-3000.
* STANAG 4481: the 3-channel test signal (text on 3 and 11, a 75 Bd synchronous stream on 7) at 20 dB, text down to
  **2 dB**; single channel at 50 / 75 / 100 Bd with offsets and +50 ppm, text down to **0 dB**.
* Input blocks of 1, 37 and 4096 samples give the same text and decodes (BEE, CIS-14, CIS-12, CIS-36, OFDM, CIS-3000,
  STANAG 4481). Empty, NaN, huge, constant input and bad settings do not panic.

## Changes from the C++ (bugs fixed)

* FSK front: the mixing phase was computed as `w * t`, so every re-estimate of the centre or shift jumped the phase and
  could flip a bit; it is now a phase accumulator.
* The decoders' decisions depended on the input block size (the spectrum search ran once per call, the CIS-12 symbol
  clock was re-timed every 24 *calls*, the identifiers' spectrum held samples past the analysed block). The input is now
  cut at the spectrum frames / analysis blocks, and the CIS-12 clock is re-timed every 24 symbols.
* BEE: the polarity label was swapped ("1 = higher tone" when the 1 bits were on the lower one).
* BEE: after an end of message, idle reversals and noise were shown as "follow-on messages"; such a message without a
  start sequence that does not end with an end of message is no longer reported as a decode (its text is still shown).
* CIS-36: the tone peak search read outside its histogram (index -4) near the low edge.
* CIS-12: the carriers needed 40 x the noise in 100 Hz (about 13 dB SNR); now 8 x (the comb test still keeps flat OFDM out).
* Identifiers: the occupied-band threshold is 3 x the median noise bin, not 6 (OFDM HDR worked from about 9 dB, now 3 dB).

## Not ported

* No CIS frame formats beyond what the C++ reads: BEE traffic is encrypted (shown as hex), CIS-14 parity / state codes,
  CIS-12 frames, CIS-36 / OFDM / CIS-128 / CIS-3000 content are not published: identification or physical layer only.
* The C++ engine test signal's `modeOpt` variants (CIS-50-50, DBPSK, CIS-36 rate, HDR variant) are reachable only from
  `rx::test_burst(kind, variant)`; the engine generator uses variant 0.
* The CIS-128 6 kHz form is not tested (it does not fit the 12 kHz stream well, as in the C++).
* STANAG 4481: frequency diversity (twinned channels n and n + 8) is not combined; the PSK part is STANAG 4285
  (`rusty-air-sdr-mode-hfutil`).
* Only simulated signals have been tested, as in the C++.
