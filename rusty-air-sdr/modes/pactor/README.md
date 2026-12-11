<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->

# rusty-air-sdr-mode-pactor

HF data modes ported from the C++ app: PACTOR-I (`core/src/pactor`), Robust Packet (`core/src/rpr`), STANAG 4539,
3G-ALE and Link 11 CLEW (`core/src/hfutil/hfu_hdr.cpp`, `hfu_ale3g.cpp`, `hfu_ale3gbw.cpp`, `hfu_link11.cpp`).
Every receiver takes complex baseband with the dial (suppressed carrier) at 0 Hz and reads the upper sideband. All
are receive only; the generators only make test signals in memory. Shared helpers come from `rusty-air-sdr-mode-hfutil`
(looping test generator, Viterbi K = 7, STANAG 5066 parser) and `rusty-air-sdr-mode-fldigi` (12 kHz to 8 kHz USB front).

| id | C++ row | input | what it does |
|---|---|---|---|
| `pactor_i` | PACTOR-I (experimental) | 12 kHz | 100 / 200 Bd FSK pair found automatically, both stations of an ARQ link, CRC-16 packets, CS1..CS4, connect calls, changeovers, QRT, ASCII and Huffman text, repeats, memory ARQ, unproto / FEC. A decode per new packet; frames and stations tables. |
| `rpr` | Robust Packet (RPR, needs a user test) | 12 kHz | 8 OFDM carriers 60 Hz apart, 50 Bd D-BPSK / D-QPSK: the comb, the bursts, the symbol clock, the speed level and the differential symbols (still coded). A decode per burst. |
| `stanag_4539` | STANAG 4539 | 24 kHz | MIL-STD-188-110C App. C, 3200..12800 bit/s: preamble / reinserted preamble acquisition, rate and interleaver from D0..D2, frequency search on the probe channel, 16-tap channel from every mini-probe, MMSE decision-feedback equaliser, deinterleaver, tail-biting Viterbi, EOM, STANAG 5066 D_PDUs. A decode per message and per D_PDU. |
| `3g_ale` | 3G-ALE | 24 kHz | BW0 (LE_Call, LE_Handshake, LE_Notification, LE_Broadcast), BW1 (TM, HDL_ACK, HDL_EOM), BW2 (HDL_DATA), BW3 (LDL_DATA, both code halves combined), BW4 (LDL_ACK); HDL / LDL datagram reassembly. A decode per PDU with a good CRC. |
| `link_11_clew` | Link 11 CLEW | 24 kHz | Message detector: Doppler / sync preamble, frame rate (13.33 / 22 ms), Doppler offset, number of frames, the raw quarter-turn phase changes of the 15 data tones. A decode per message (no data: the mapping is not public). |

## Tests (`cargo test --release -p rusty-air-sdr-mode-pactor`, about 11 s)

SNR is signal over noise in 3 kHz where the signal is on (deterministic PRNG). Every mode also has: blocks of 1, 37
and 4096 samples give the same decodes; empty, NaN, huge, constant and noise input do not panic and noise gives no
decode.

* PACTOR-I: the ARQ script (connect, 200 Bd text, Huffman text sent twice and shown once, changeover, QRT) at 6 dB,
  and at 3 dB with +40 Hz / +100 ppm and -60 Hz / -100 ppm (it still decodes at 0 dB); the FEC script at 10 dB.
* RPR: level 2 at 10 dB (>= 99 % of the symbols right) and 6 dB +25 Hz +80 ppm (>= 95 %), level 1 at 3 dB -30 Hz
  -80 ppm (>= 97 %); every burst reported once.
* STANAG 4539: 3200 bit/s / 9 frames at 11 dB, 4800/3 at 18 dB +75 Hz, 6400/1 at 24 dB +12 Hz -40 ppm, 8000/3 at
  28 dB -30 Hz +40 ppm, 9600/9 at 28 dB -75 Hz, 12800 at 35 dB; a 1 ms echo at -6 dB and -3 dB through the
  equaliser; 9600 / 72 frames and a 3200 bit/s message across the reinserted preamble; a STANAG 5066 D_PDU.
* 3G-ALE: the C++ test sequence (3 BW0 PDUs, TM_REQUEST, TM_CONFIRM, a 64-byte LDL packet, LDL_ACK, TM_TERM) at
  10 dB, and at 3 dB with +35 Hz +50 ppm and -60 Hz -50 ppm; an HDL datagram of 3 BW2 packets at 20 dB +20 Hz +10 ppm.
* Link 11: 2 x 60 frames, all phase changes right when clean; fast frames at 10 dB (+30 Hz +50 ppm) and 9 dB
  (+40 Hz), slow frames at 9 dB (-40 Hz -50 ppm), at most 40..60 of 900 phase changes wrong. Detection needs about
  9 dB (the preamble detector of the C++).

## Bugs of the C++ fixed

* Link 11: the constellation offset was `arg / 4` as it came, so a 45 degree constellation read as -45 degrees about
  half of the time and every quarter-turn number came out one too high; it is now taken in [-22.5, 67.5) degrees.
* Link 11: the sample buffer kept a whole message from its reference frame on (up to 10 M samples); it now keeps
  from the current frame.
* RPR: a burst still running at the end of the analysed audio was reported (shortened) and then never again; it
  now waits for the next analysis. The analysis runs in the receiver call every 4 s instead of a worker thread.
* PACTOR-I: Huffman text kept its padding as trailing spaces in the decode.
* 3G-ALE: datagram reassembly is bounded (4096 packets); STANAG 4539: the frequency correction is clamped and a
  lock is bounded in length.

## Not ported

* STANAG 4539: the one-tap (no equaliser) receive path of the C++ (`setEqualizer(false)`): the equaliser is always
  on. No setting to change it.
* 3G-ALE BW2 (HDL): one forward transmission carries a quarter of the rate 1/4 code, so it is in effect uncoded
  8-PSK and needs about 20 dB; combining the four transmissions is not done (nor in the C++), and there is no symbol
  timing tracking inside a BW2 burst (clock errors over about 20 ppm lose the later packets). BW3 with 256 and
  512 bytes is not decodable with the interleaver parameters as printed in table C-XVI (as in the C++).
* Robust Packet: the coding, interleaver, scrambler and packet layer are not public: no AX.25 frames (as in the C++).
* Link 11: no bits, words or addresses (not public); SLEW is not covered.
* PACTOR-I: the status-byte layout, CRC conventions and the Huffman table beyond the printed examples are
  assumptions (as in the C++); the listen tap (audio) and the band presets of the C++ screen are not ported.
* The C++ screens' plots (spectra, constellations, level history) are not ported; tables and decodes carry the data.

## Changes wanted outside this crate

None needed. `rusty-air-sdr-mode-hfutil::common::testutil` is `#[cfg(test)]`, so this crate has its own copy in
`src/testutil.rs`; making it a public `test-util` feature would remove the copy.
