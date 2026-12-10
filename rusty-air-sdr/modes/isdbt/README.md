<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->

# rusty-air-sdr-mode-isdbt: ISDB-T, ISDB-TSB and ISDB-S (BS)

The Japanese / South American digital TV receivers of OnAir, ported from `core/src/isdbt/` (ISDB-T and the TSB parts)
and `core/src/isdbs/` of the C++ app. The decoded transport streams go to the TV front end of `rusty-air-sdr-mode-tvcore`
(services, programme guide, player, recording). tvcore has no ARIB text, so this crate has its own ARIB STD-B24
8-unit text converter (`src/arib.rs`) for the service names of the SDT.

| id | name | what it does |
|---|---|---|
| `isdb_t` | ISDB-T | ISDB-T (ARIB STD-B31, also ISDB-Tb / SBTVD): 13 segments, layers A / B / C. Input 512/63 Msps (the IFFT rate of a 6 MHz channel). |
| `isdb_tsb` | ISDB-TSB | ISDB-TSB (ARIB STD-B29): one or three centre segments (430 kHz or 1.3 MHz). Input 2.048 Msps. |
| `isdb_s_bs` | ISDB-S (BS) | ISDB-S (ARIB STD-B20) BS transponders: 28.86 Msym/s, TC8PSK / QPSK / BPSK slots, up to 8 transport streams. Input 48 Msps (any rate of 39 Msps or more works). Clear streams only. |

Parameters: ISDB-T / TSB `layers` (all / A / B / C: the layers that go to the TV front end); TSB also `tsb_segments`
(auto / 1 / 3); ISDB-S `stream` (auto = the stream with most packets, or the relative stream number 0..7). Plus the
front end's own settings. Decodes: one "Signal: ..." per new set of signal parameters (ISDB-T: mode, guard, partial
reception, each layer's segments / modulation / rate / interleaving / bit rate; ISDB-S: the streams with their TS id,
modulation, slots and bit rate, the chosen one marked `*`), then the front end's service decodes with ARIB names.

Test signals: ISDB-T mode 3, GI 1/8, layer A one segment QPSK 2/3 I=2 (null packets), layer B twelve segments 64-QAM
3/4 I=1 with the tvcore test multiplex. ISDB-TSB three segments, A one segment QPSK 2/3, B two segments 16-QAM 1/2
with the test multiplex. ISDB-S as the C++ synthetic source: TC8PSK 2/3 in 36 slots (TS 0x4010, test multiplex),
QPSK 3/4 in 8 slots (0x4011) and BPSK 1/2 in 4 slots (0x4012), both null packets.

## What is in it

* ISDB-T / TSB: modes 1-3, all four guards, partial reception, DQPSK / QPSK / 16-QAM / 64-QAM, rates 1/2..7/8, all four
  time interleaving lengths. Acquisition from the cyclic prefix over the modes
  and guards, integer carrier offset from the continual pilots / TMCC, TMCC (184,102) difference cyclic code with soft
  correction. Common phase and slope tracking, scattered pilot channel estimate
  (cubic in time, adaptive smoothing from noise and Doppler, then frequency), DQPSK differential detection, frequency
  and time de-interleaving, bit de-interleaving, both delay-adjustment models (whole frame or two symbols; the
  receiver switches model on failures), K=7 Viterbi (own, vectorisable, parallel chunks with rayon), Forney
  de-interleaver, energy dispersal, RS(204,188), layers merged into one TS in time order. Symbol clock tracking
  with a 2048-phase sinc resampler (pass-through until the first correction). TSB: auto finds one segment first and
  moves to three when the TMCC says so.
* ISDB-S: own front end (root raised cosine matched filter, Gardner timing with cubic interpolation, gain control),
  then the C++ receiver: coarse carrier from the 8th power (also the two folded neighbours, so +-5 MHz is found,
  the C++ stops at +-1.8 MHz), frame sync on the coded W1 / W2 header words, fine carrier from the squared bursts
  and the header Viterbi, phase from W1, W2 / W3 and the 192 bursts per frame, Es/N0 from the burst moments, the
  header Viterbi (TMCC bits, super-frame start), TMCC RS(64,48) applied two super-frames later, Viterbi of the
  chosen stream's slots only (TC8PSK's uncoded bit decided after), de-interleaving across the super-frame, energy
  dispersal, RS(204,188). Frames of a super-frame decoded in parallel.
* Generators: ISDB-T / TSB modulator (any parameters, warm-up frames so the delays are full), ISDB-S modulator (any
  stream layout, RRC pulses at any rate, Es/N0, carrier and clock offsets).
* ARIB STD-B24 8-unit text: G0..G3 designations, locking / single shifts, kanji (JIS X 0208 via EUC-JP), hiragana,
  katakana, JIS X 0201 katakana, alphanumerics, C1 controls skipped; SDT parser for the service / provider names.

## Tests (`cargo test --release -p rusty-air-sdr-mode-isdbt`, about 35 s on 4 busy cores)

Every test is generator -> white noise (deterministic PRNG) -> receiver, and checks the packets bit-exact against
what was sent, per layer / stream, in order with nothing wrong after the first good one. SNR is over the full
sample bandwidth (ISDB-T: 8.13 MHz; the in-band C/N is 1.6 dB higher); ISDB-S figures are Es/N0.

| test | signal | conditions |
|---|---|---|
| `mode3_partial_64qam_clean` | mode 3 GI 1/8, A QPSK, B 64-QAM 3/4 | 30 dB |
| `mode3_offsets_cfo_plus_clock` | same | 24 dB, +31.3 kHz, +5 ppm |
| `mode2_three_layers_dqpsk_negative_offsets` | mode 2, A DQPSK, B 16-QAM, C 64-QAM | 20 dB, -12.3 kHz, -4 ppm, blocks of 37 |
| `mode1_gi4_qpsk_low_snr` | mode 1 GI 1/4 QPSK 1/2 | 5 dB, +2 kHz |
| `bit_delay_two_symbols_model_and_8mhz` | two-symbol delay model, 8 MHz channel | 20 dB |
| `tsb_one_segment` | TSB 1 segment | 12 dB, +1.5 kHz, +3 ppm |
| `tsb_three_segments_with_dqpsk` | TSB 3 segments | 20 dB, -2.5 kHz |
| `block_sizes_give_the_same_packets` | TSB 1 segment 16-QAM | 18 dB, blocks of 1 / 37 / 4096 identical |
| `one_seg_receiver_takes_layer_a_out_of_isdbt` | 13-segment signal to the TSB receiver at 2.048 Msps | 20 dB |
| `tc8psk_noise_positive_offsets_other_rate` | ISDB-S, TC8PSK stream | Es/N0 10 dB, +1.5 MHz, +20 ppm, 50 Msps |
| `tc8psk_noise_negative_offsets_block_37` | ISDB-S | 11 dB, -3 MHz, -30 ppm, blocks of 37 |
| `qpsk34_stream_selected` / `bpsk12_stream_selected` | ISDB-S other streams | 6.5 dB / 4 dB |
| `block_sizes_give_the_same_packets` (isdbs) | ISDB-S | 12 dB, blocks of 1 / 37 / 4096 identical |
| `*_test_signal_gives_services` | each mode through `Receiver` | services "RustyAirSDR One / Two" with names, locked |
| `junk_does_not_panic` | random, NaN, inf, huge, empty, bad settings, too-low rate | no panic, nothing decoded |

Thresholds (`snr_sweep`, ignored tests; lowest SNR with every packet right over the test length):

| ISDB-T layer (12 segments, mode 3, I=2) | SNR (8.13 MHz) |
|---|---|
| QPSK 1/2 | 1 dB |
| QPSK 2/3 | 3 dB |
| DQPSK 1/2 | 4.5 dB |
| 16-QAM 1/2 | 6.5 dB |
| 16-QAM 3/4 | 10 dB |
| 64-QAM 3/4 | 15.5 dB |
| 64-QAM 7/8 | 18 dB |

| ISDB-S stream | Es/N0 |
|---|---|
| TC8PSK 2/3 | 7.5 dB |
| QPSK 3/4 | 5.5 dB |
| BPSK 1/2 | 1.5 dB (frame sync is the limit) |

Speed: ISDB-T 13 segments 64-QAM about real time on 4 cores; ISDB-S about 10x slower than real time at 57.7 Msps
on a loaded 4-core machine (matched filter and Viterbi; fine for recordings, not for live 48 Msps input).

## Not ported

* ISDB-T at 7 / 8 MHz channels through the mode: the library (`IsdbtRx::new(rate, bw_mhz, ..)`) does them, the
  mode's input rate is fixed at the 6 MHz rate.
* The C++ automatic channel width / offset guess from the spectrum and the mirrored-spectrum detection.
* Narrowing of the FFT window search to the measured delay spread, and erasure of carriers hit by interference.
* Displays and telemetry: constellations, impulse response, per-carrier SNR, the C++ worker thread and GPU paths.
* ISDB-S: the C++ uses the DVB-S front end (its own AGC, timing and carrier loops); this port has its own simpler one.
  Scrambled (B-CAS / ACAS) streams come out scrambled. Stream selection is by relative number, not TS id. The TMCC
  extension, EWS and uplink fields are decoded but only EWS is shown.
* ARIB text: gaiji, DRCS, mosaics, colour / size controls and macro sets are not rendered (a geta mark or nothing);
  EIT text is left to tvcore (not ARIB-converted).

## C++ differences

* ISDB-S carrier search: the 8th power folds every 3.6 MHz; the C++ tries only the fold it finds (and a grid to
  +-1.94 MHz), this port also tries the two neighbours (tested at -3 MHz).
* ISDB-S frames of a super-frame are decoded in parallel; the Viterbi keeps its decision memory per thread.
