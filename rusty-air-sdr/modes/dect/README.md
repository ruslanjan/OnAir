<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->

# rusty-air-sdr-mode-dect

DECT cordless phones: the C++ folder `core/src/dect` (`dect_rx.cpp`, `dect_gen.cpp`, `dect_proto.h`, `dect_tel.h`) and
what `app/dect/dect_ui.cpp` shows. Receive only.

## DECT cordless phones — `dect_cordless_phones`

One DECT carrier at a time (as in the C++): the radio is tuned to a carrier (default 1897.344 MHz, carrier 0 of the
European band) and the engine delivers it centred at 4.608 Msps (4 samples per bit; `DectReceiver::with_rate` takes any
rate of 4.608 Msps or more through the C++ low-pass and linear-interpolation resampler).

* Front end: 650 kHz Hamming-windowed low-pass, FM discriminator, 4-sample boxcar.
* Bursts: the power over 32 bits rises 6x above a slowly tracked noise floor; the end of the S-field is searched within
  +-80 samples of the estimate, at every alignment ordered by the eye opening, for both sync words (base 0xAAAAE98A,
  handset 0x55551675; at most 3 wrong S-field bits), slicing at the midpoint of the sync levels (this also gives the
  carrier offset).
* A-field: TA / Q1 / BA / Q2, the 40-bit tail and the R-CRC (x^16+x^10+x^8+x^7+x^3+1), plain or complemented. Nothing
  is reported without a good CRC; a sync with a bad CRC is counted as a bad block.
* Base stations come from Nt tails (RFPI: E bit, access rights class, and for class A the manufacturer code EMC, fixed
  part number FPN and RPN). Qt and other base tails are given to the base whose Nt bursts sit at the same phase of the
  10 ms frame (within 150 us). The slots a base uses are counted from its first burst.
* Output: one `Decode` per distinct A-field (direction, tail type, tail, base station), repeated at most every 10 s (the
  beacons repeat 100 times a second); tables `bases` (RFPI, class, EMC, FPN, level, slots, bursts, Nt / Qt counts, last
  system information, last heard), `log` (the 300 newest bursts) and `channel` (carrier and band from the tuning,
  counters, carrier offset, SNR), replaced every 0.25 s of signal; status with lock, level, SNR and the summary line.

Test signal (port of `dect_gen.cpp`): two base stations (slot 0, and slot 5 at -4.4 dB) sending Nt on even and Qt on odd
frames, each answered by a handset 12 slots later at -3 dB; BT 0.5 GFSK, +-288 kHz; noise at an SNR counted in the bit
rate (1.152 MHz).

Tests (`cargo test --release`, about 2 s): clean signal (both RFPIs, their slots, Qt attribution, handset bursts, exact
decode list); 13 dB with 0, +50 and -50 kHz carrier offsets and +-100 ppm sample clock offsets: at least 95 % of the
beacons (all of them in practice; the sweep in `tests.rs` decodes every beacon down to 12 dB); 10 dB with +30 kHz: at
least 85 %; complemented CRC and wrong CRC; noise only gives nothing; blocks of 1, 37 and 4096 samples agree; 5 Msps
input; NaN / huge / random / constant input and reset; CRC, RFPI and band plan known answers.

### C++ bugs fixed

* A candidate was decoded once `NEED` samples had arrived, but its later alignments need `SEARCH` more: which alignments
  were tried depended on the block size (with small blocks most bursts were lost). It now waits for all of them.
* The RFPI split was one bit off (class read from bits 37-35, EMC from 34-19); EN 300 175-6 puts the E bit at bit 39, the
  class at 38-36, EMC at 35-20, FPN at 19-3 and RPN at 2-0.
* With 60 base stations the newest one was dropped to make room; now the one heard longest ago is.
* The frame phases of base stations were never forgotten and survived a reset; they now live with the base entry and a
  reset clears them.
* Input larger than 1e6 in magnitude is treated like NaN (it overflowed the power sums).

## Not ported

* The band scan (the C++ screen retunes the radio through the carriers of a band, 1.5 s each): a receiver cannot retune
  the radio here; tune the carriers by hand. The band and carrier number are still shown from the tuning.
* Wall-clock times in the burst log (the log shows the signal time; each `Decode` has its wall-clock time).
* No B-field, voice (G.726) or decryption: the C++ decodes none of it, and calls are encrypted.
* The test signal's handset sends four fixed Ct tails in turn instead of a random one each frame (to keep the decode list
  readable); the C++ generator's options "one base" and "noise only" are `GenCfg` fields, not receiver settings.
