# rusty-air-sdr-mode-pager

OnAir modes: pagers (POCSAG is in `crates/rusty-air-sdr-modes/src/pocsag`). Port of `core/src/pager` (FLEX part), `core/src/multitone` and
`core/src/mobitex`. Licence GPL-3.0-or-later.

## Modes

| id | C++ row | input | what it does |
|---|---|---|---|
| `flex` | FLEX | 48 kHz | FLEX 1600/2, 3200/2, 3200/4, 6400/4: sync 1 marker search (either polarity), speed from sync code A, FIW (BCH + checksum), sync 2 centre/amplitude, 2- or 4-level slicing, 1/2/4 phases de-interleaved, Chase soft repair of code words, phase decoding (`rust/rusty_air_sdr_pager::flex`): alphanumeric, numeric, short numeric, tone, secure, binary pages, short and long addresses. One decode per page (speed, capcode, type, text, cycle, frame, phase, repaired bits, damaged). |
| `multitone_paging` | Multitone Paging | 48 kHz | Detector, not a decoder (the format is not public). Per transmission: duration, SNR, FM deviation, spectral lines, steady tones, a repeating pattern, and for FSK / audio FFSK the baud rate, the bits (hex), Manchester, how many 32-bit words pass the POCSAG BCH(31,21) check (best alignment and run), the POCSAG sync word, the 0x605A word and what follows it, repetition and framing. One decode per transmission; tables of transmissions, tones heard and FSK bursts. Everything labelled unverified. |
| `mobitex` | MOBITEX | 64 kHz | 8 kbit/s: channel filter, discriminator summed over a symbol (8 samples) minus its slow mean, eight frame hunters (one per symbol phase): preamble, 16-bit sync, Hamming(12,8) header (base, control, block count), 240-bit interleaved blocks with Hamming(12,8) and CRC-16 X.25. Sync words learned after 3 good frames. One decode per frame; a table of recent frames. |

Each has a test-signal generator ported from the C++ (`signal.rs`).

## Tests (`cargo test --release -p rusty-air-sdr-mode-pager`, about 1.5 s)

Deterministic noise (xorshift + Box-Muller), SNR = carrier power over the noise in the stated band.

* FLEX (SNR in 25 kHz): all four speeds clean, every page exactly once, in order; 1600/2 and 3200/2 at 6 dB with +-1.2 kHz and +-150 ppm
  (one case with inverted FM); 3200/4 and 6400/4 at 8 dB with +-800 Hz and +-100 ppm (one inverted). Measured: every page passes
  down to 0 dB (1600/2), 4 dB (3200/2, 3200/4), 4 dB with 2 of 30 lost (6400/4). Pure noise at -10 dB: no page.
* Multitone (SNR in 20 kHz): tone sequence (three tones within 3 Hz) and 1200 baud FSK burst (baud 1200, 11 of 11 BCH words in a run)
  at 15 dB with 0 / +1.5 kHz / -1.5 kHz, 0 / +-300 ppm and inverted data; audio FFSK at 20 dB (0x605A found twice).
* MOBITEX (SNR in 8 kHz): clean, sync learned; 12 dB with +800 Hz / +100 ppm and -600 Hz / -100 ppm: every frame with both blocks' CRC
  good. -5 dB: nothing.
* Each mode: blocks of 1, 37 and 4096 samples give the same decodes; empty, NaN, huge, random and constant input do not panic.

## Changes from the C++ (bugs fixed)

* MOBITEX: the C++ sliced the discriminator at 0 Hz, so a few hundred Hz of tuning error broke decoding; the slow mean is now taken off.
  The eight hunters found the same frame several times and the C++ listed every copy; now only the copy with most good blocks is
  reported. The sync word has no FEC: once learned, a sync within 2 bits of a learned one is reported as that one. Candidate frames are
  bounded (48 at once).
* MOBITEX test signal: the C++ fixed a 20 kHz tuning offset into it; here the signal is centred (the engine tunes) and the tests add
  frequency and clock errors.

## Not ported

* FLEX: the multi-copy combining of repeated phases (`pager_combine.cpp`), the coarse AFC for carriers more than about 2 kHz off (the
  engine tunes; the receiver copes with about +-2 kHz), the "smart insight" / medical analysis and places (`pager_intel.cpp`), the
  frequency finder over a wide span (`pager_find.cpp`), five-tone selective calls inside the pager receiver, the second 7 kHz pipeline,
  result save / load. Fragmented alphanumeric messages are not joined (as in the C++).
* FLEX and POCSAG share one receiver in the C++ ("Pagers"); here FLEX is its own mode and POCSAG stays in `rusty-air-sdr-modes`.
* Multitone: result save / load; test-signal content 4 (POCSAG bits inside the Multitone signal).
* MOBITEX: no symbol timing recovery beyond the eight fixed phases (as in the C++); the long-term level history graph.
