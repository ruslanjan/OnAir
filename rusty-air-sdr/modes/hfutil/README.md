# rusty-air-sdr-mode-hfutil

HF utility modems, teleprinters, ALE and PACTOR, ported from `core/src/hfutil`, `core/src/ale` and `core/src/pactorhf`.
All modes are receive only. Every mode has a test-signal generator ported from the C++ one. The tests feed its output,
with white noise from a seeded generator, into the receiver. SNRs are given in 3 kHz.

| id | C++ row | input rate | what it does |
|---|---|---|---|
| `mil_std_188_110_serial` | MIL-STD-188-110 serial | 24 kHz | 2400 Bd 8-PSK on 1800 Hz, 75 to 4800 bit/s. It reads speed and interleaver from the preamble, uses the probes and a fractionally spaced DFE, then deinterleaves and decodes with Viterbi (K=7). It shows text and the end-of-message, and checks the CRCs of STANAG 5066 D_PDUs. |
| `stanag_4285` | STANAG 4285 | 24 kHz | 2400 Bd frames of 256 symbols (80 sync, probes), 75 to 3600 bit/s. Coded profiles are found automatically. Uncoded profiles are chosen with the `profile` parameter. It reads STANAG 5066 D_PDUs. |
| `arq_e` | ARQ-E | 24 kHz | 7-unit ITA2-P with an inverted character every 4 or 8 characters. Speed, shift, alignment and cycle are found automatically. |
| `arq_n` | ARQ-N | 24 kHz | ARQ-E without the inverted characters. |
| `autospec` | AUTOSPEC | 24 kHz | 10-bit Bauer code on ITA2, with single errors corrected. |
| `spread` | SPREAD | 24 kHz | The Bauer code spread over 11, 21 or 51 bits. The depth is found automatically. |
| `g_tor` | G-TOR | 24 kHz | 100, 200 and 300 Bd frames with Golay coding and CRC. Each good frame is a decode with its fields. |
| `efr_teleswitch` | EFR teleswitch | 24 kHz | 200 Bd FSK DIN 19244 telegrams with message number, addresses and checksum. Only telegrams with a good checksum are shown. |
| `piccolo_mk_vi` | Piccolo Mk VI | 24 kHz | 6-tone MFSK: ITA2 sent as tone pairs. |
| `coquelet_8` | Coquelet-8 | 24 kHz | 8-tone MFSK: ITA2 sent as tone pairs. The tone length (37.5, 50 or 75 ms) is found automatically. |
| `hf_ale` | HF ALE | 12 kHz | 2G ALE (MIL-STD-188-141): 8-FSK, Golay, triple redundancy. It decodes calls (individual, net, group, all-call, sounding), AMD and the response / acknowledgement logic, and follows the tuning error. Output: one decode per call, the word log, and a stations table. |
| `pactor_ii` | PACTOR-II | 12 kHz | Physical layer only: two D-PSK carriers 200 Hz apart. It reports the symbol clock, the phase steps, the PSK order, the frame period and the constant part of the frame. |
| `pactor_iii` | PACTOR-III | 12 kHz | Physical layer only: 2 to 18 D-PSK carriers on 480 + 120 n Hz. It reports the carrier set, the speed level, the symbols and the frame. |
| `pactor_iv` | PACTOR-IV | 12 kHz | Physical layer only: one 1800 Bd carrier. It reports detection, centre frequency and a constellation estimate. |

The 24 kHz rows take complex baseband with the dial at 0 Hz and the audio above it. ALE and PACTOR take 12 kHz and use
the upper-sideband front end of `rusty-air-sdr-mode-fldigi`. The work runs at fixed decimated sample counts, so the output does
not depend on the block size.

## Test results (`cargo test --release -p rusty-air-sdr-mode-hfutil`)

30 tests pass. The crate takes about 35 s.

| mode | test case | lowest SNR that passes (measured, 3 kHz) |
|---|---|---|
| ARQ-E, ARQ-N (96 Bd, 400 Hz) | 0 dB, 22 s, with 0 / +70 Hz +60 ppm / -70 Hz -60 ppm | -3 dB |
| AUTOSPEC, SPREAD (68.5 Bd) | -3 dB, same offsets | -3 dB |
| Piccolo Mk VI, Coquelet-8 | -3 dB, same offsets | -3 dB |
| EFR (200 Bd) | 3 dB, 12 s | 3 dB |
| G-TOR (300 Bd, 170 Hz shift) | 15 dB | about 12 dB |
| HF ALE | 0 dB and 6 dB at +150 Hz +80 ppm / -250 Hz -80 ppm | 0 dB |
| MIL-110 2400 / 600 / 75 bit/s | 10 / 3 / 0 dB, with 0 / +40 Hz +30 ppm / -40 Hz -30 ppm | 10 / 0 / 0 dB |
| STANAG 4285 2400 / 600 / 75 bit/s | 10 / 3 / 0 dB, same offsets | 10 / 0 / -3 dB |
| PACTOR-II | 6 dB, 20 s, with 0 / +35 Hz +60 ppm / -35 Hz -60 ppm: carriers, order, frame of 362 symbols | 6 dB (3 dB: 2 of 3) |
| PACTOR-III level 3 / 1 / 6 | 6 / 3 / 9 dB, same offsets | 6 / 3 / 9 dB |
| PACTOR-IV | 12 dB: detection plus the QPSK constellation estimate | 12 dB |

Other tests:

- MIL-110 at 4800, 1200 (long interleave), 300 and 150 bit/s, and STANAG 4285 at 1200 (long) and 300 bit/s, all at 15 dB.
- STANAG 4285 uncoded, with the profile forced.
- STANAG 5066 D_PDUs through MIL-110.
- PACTOR-III levels 2, 5 and 6.
- Block sizes 1, 37 and 4096 give the same output (FSK, serial, ALE, PACTOR).
- Noise gives no messages.
- Empty, random, NaN, infinite and huge input does not panic.

PACTOR thresholds cover the full result: the frame structure, or the constellation for PACTOR-IV. Detection alone works
lower. PACTOR SNRs are for the whole signal. A PACTOR-III signal with 18 carriers at 9 dB therefore has each carrier
below 0 dB in 3 kHz.

## Changes from the C++ (bugs fixed)

- **ARQ-E / ARQ-N alignment.** A word read one element late also passes the parity check whenever the next word is
  traffic, and the C++ took the first best hypothesis, which garbled the text. Now, among near-best hypotheses, the one
  with the most traffic words wins.
- **FSK clock tracking.** The FSK slicer has a Gardner-style clock tracker, so offsets of ±60 ppm decode.
- **EFR checksums.** Telegrams with a bad checksum are counted, not shown.
- **Serial preamble.** The search waits for the whole preamble instead of failing on a partial buffer. The C++ could
  lock to mode 1 then.
- **Serial phase.** The carrier phase now follows the buffer trim; the C++ had a phase jump there.
- **Serial text after the end of message.** The end-of-message pattern and the bits after it no longer leak into the
  text. A 32-bit hold buffer keeps them out, also for later cycles in the same block, which happened at STANAG 4285
  1200L.
- **Serial equaliser and 75 bit/s.** The equaliser resets when it goes non-finite. 75 bit/s soft values are scaled to
  the noise.
- **PACTOR-IV timing.** The symbol timing is measured per 1 s block. The C++ used one phase for 10 s, and a 60 ppm
  clock offset then smeared the constellation into "QAM".
- **PACTOR-III level 1.** The receiver also tries the PACTOR-III-only search when the open search finds nothing. The
  C++ open search never takes level 1 (two carriers 120 Hz apart).
- **PACTOR analysis schedule.** The analysis runs inside `process` (there are no threads) on the last 20 s every 8 s
  of input. The C++ uses 40 s every 4 s on a worker thread. One analysis costs about 0.5 s in release.
- **PACTOR generator noise.** The noise is set in 3 kHz instead of 2.5 kHz, so SNRs match the other modes.

## Not ported

- **PACTOR-II / III / IV text.** The channel coding is proprietary, as in the C++: only the physical layer is decoded.
  The PACTOR-IV chirp and spread levels 1 to 4 and its frame format are not available. The PACTOR level-history plot
  and the constellation points are kept in `Analysis` but are not drawn.
- **STANAG 4285 running-transmission lock** (joining a transmission without its start pattern): ported but not tested.
- **ALE.** Not ported: the LQA memory and scoring, listening audio, saving and loading results, and automation (scan
  lists, linking). Times are input-relative seconds, not wall clock.
- **G-TOR Huffman frames** stay as hex (as the C++).
- **ARQ-E / ARQ-N control characters** are counted, not named (as the C++).
- **Semagyr / Versacom EFR content** stays as hex (as the C++).
- No real recordings were available. Every test uses simulated signals, as the C++ did.
