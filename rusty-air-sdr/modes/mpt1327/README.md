<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->

# rusty-air-sdr-mode-mpt1327

Trunking and direct-mode modes of the "Two-way Radio" group. Ported from `core/src/{mpt1327, ltr, tetradmo, opensky}`.
Receive only. No voice is decoded and nothing is decrypted.

Path dependency: `rusty-air-sdr-mode-dmr` (its `tetra::phy`: the TETRA training sequences, channel coding, Viterbi, CRC,
scrambling and the pi/4-DQPSK modulator), which TETRA DMO shares with TMO.

Based on OnAir by Kristijonas Adomaitis - https://on-air.dev

## Modes

| id | Input | What it does |
|---|---|---|
| `mpt1327_trunking` | 24 kHz | MPT 1327 control channel: 1200 bit/s FFSK on FM, demodulated as MSK around 1500 Hz; codeword framing on SYNC (either polarity), or tolerant framing on good check bits (setting `sync`: standard / tolerant / auto). The (63,48) code + parity with single-bit repair. One decode per address codeword (GTC, Aloha, ACK, AHY, MARK, MAINT, CLEAR, MOVE, BCAST, HEAD, SAM ...) with called / caller address, channel, system identity; a channel table. With `control_channel` and `spacing_hz` set, GTC channels get their frequency. |
| `ltr_trunking` | 24 kHz | LTR subaudible 300 bit/s words: FM, 150 Hz low-pass, 2400 Hz integrate-and-dump at every phase, the 9-bit sync in both polarities, an eye check, the 7 check bits and the field ranges. One decode per word (area, go-to, home, ID, free, talkgroup A-HH-GGG, idle / busy / callsign / token); a repeater table. |
| `tetra_dmo` | 72 kHz | TETRA Direct Mode: DSB found by differential correlation on its 38-bit training (no carrier recovery; the rotation gives the CFO), SCH/S and SCH/H decoded; the slot clock then reads the DNBs (SCH/F, STCH, traffic). Decodes of DM-SETUP, DM-OCCUPIED, DM-TX CEASED ... (repeats within 2 s folded) and one decode per call (source, destination, MNI, group / individual, clear / air-interface / end-to-end encrypted, traffic bursts, duration); a call table. |
| `opensky_identifier` | 96 kHz | Measures one 1.37 s block at a time: symbol rate (line in the spectrum of squared discriminator transitions), frequency levels, deviation, 90 % width, TDMA period and duty; says whether the shape matches OpenSky (9600 baud, four levels). One decode when the verdict changes; a measurement table. |

## Tests (`cargo test --release -p rusty-air-sdr-mode-mpt1327`, about 2 s)

Every mode: generator + white noise (deterministic PRNG) through the receiver, a frequency-offset and a clock-offset case,
blocks of 1, 37 and 4096 samples giving the same decodes, random / NaN / huge / empty input without panic or false decodes.

* MPT1327: check code (all single and double errors detected, single errors repaired), the CCSC against Appendix 3 of the
  standard, address field round trips, FFSK audio both polarities, bit-error repair, tolerant framing on a foreign sync
  word. Generator (8 messages per loop, 1.5 kHz deviation): every loop decoded with nothing false at 8 dB SNR in 12.5 kHz
  with +800 Hz; 12 dB with -900 Hz and +150 ppm; 14 dB with +300 Hz and -150 ppm. Fails at 5 dB.
* LTR: word round trip and check bits. Generator (6 words, 600 Hz data deviation under a 1 kHz voice tone at 1.5 kHz):
  all talkgroups at 6 dB in 12.5 kHz with +700 Hz and inverted data; 10 dB with -900 Hz and +200 ppm; 12 dB, +400 Hz, -200 ppm.
* TETRA DMO: SCH/S, SCH/H and DMAC-DATA round trips. Generator (clear group call with 40 traffic bursts, then an
  end-to-end encrypted individual call with 20): both calls with exact burst counts, one DM-SETUP decode per call, at 10 dB
  Es/N0 (18 kHz) with +600 Hz (passes at 8, fails at 6); 14 dB with -900 Hz and +20 ppm.
* OpenSky: the OpenSky shape recognised with its 30 ms TDMA period at 16 dB in 25 kHz with +900 Hz, and with -700 Hz and
  +100 ppm (fails at 12 dB); P25-like (4800 baud 4-level), EDACS-like (9600 baud 2-level) and 3600 baud shapes not
  called OpenSky; noise not called OpenSky.

## Changes from the C++ (bugs fixed, behaviour)

* MPT1327: the all-ones word is a valid codeword; the C++ took a constant carrier after a sync as a message. Now refused.
  The DC (carrier offset) tracker settles in 0.5 s instead of 2 s. The receiver takes 24 kHz complex directly (the engine
  resamples), so the C++ linear-interpolation resampler and the wide-capture slice filter are not needed.
* LTR: identical consecutive words within 2 s give one decode (a repeater sends each word continuously); all are counted.
* TETRA DMO: the DSB hunt starts after 1024 samples instead of 8192, so a call at the start of a capture is not missed.
  Repeated DSB messages within 2 s give one decode.
* OpenSky: one decode when the verdict changes instead of a new result per block (the table is updated per block).

## Not ported

* MPT1327 single-radio trunking (following the GTC traffic channels inside a wide capture as FM slices, their audio, WAV/JSON
  recording, the listen-to-talkgroup choice) and the 4.0 "weak signal path" (spectral AFC + 5.5 kHz narrow filter); the
  receiver has a fixed 5 kHz channel filter instead. The whole-span multi-carrier decoding of the engine.
* LTR: the FM front end's carrier follow-up (AFC) of the C++; offsets up to about +-1 kHz work without it.
* TETRA DMO: speech (the user-installed TETRA codec): traffic bursts are counted per call, not decoded. DM-REP / DM-GATE
  specifics beyond the comm type and repeater address field; the voice sink.
* Telemetry-only fields of the C++ screens (wall-clock row times, carrier ids of the whole-span view).
