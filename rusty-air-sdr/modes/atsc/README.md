<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->

# rusty-air-sdr-mode-atsc

ATSC 1.0 (A/53, 8-VSB) terrestrial television. Ported from `core/src/atsc` (`atsc.cpp`, `atsc_rx.cpp`,
`atsc_gen.cpp`, `atsc_mh.cpp`) and the ATSC panels of `app/panels/analysis_tabs.cpp`.

| C++ row | id | What it does |
|---|---|---|
| ATSC | `atsc` | Receives one 6 MHz 8-VSB channel, centred on 0 Hz, at 10.762238 Msps. This is one sample per symbol; the receiver resamples to two per symbol itself. Any rate of 6.5 Msps or more works through `AtscReceiver::new(rate)`. The transport stream goes to the TV front end of `rusty-air-sdr-mode-tvcore`: services from the PSIP virtual channel table, the guide (PSIP EIT), audio, captions and recording. |

## Receiver

The receiver (`demod.rs`, `eq.rs`, `fec.rs`) works in these steps:

1. **Pilot search.** It finds the pilot line in an averaged spectrum of the whole band, including a mirrored spectrum
   (I and Q swapped). A channel that is not centred is then mixed to the centre. The search is repeated while
   nothing locks.
2. **Matched filter.** A root-raised-cosine polyphase filter (128 phases) resamples to 2 samples per symbol.
3. **Pilot carrier loop.** A wide loop acquires, then a narrow loop (0.0035, later 0.0015) tracks. A weak pilot
   narrows the loop further. The pull-in range is ±60 kHz around the frequency the search found.
4. **DC and gain** are tracked.
5. **Segment sync.** The receiver correlates over 12 segments at every sample position and checks the peak against
   the median.
6. **Symbol clock.** An early-late loop runs on the four segment sync symbols, with an interpolator of 16 taps and
   64 phases. The loop is narrowed geometrically over the first 300 segments.
7. **Field sync** is detected with PN511 and PN63, which also give the field polarity.
8. **Equaliser,** solved per field by least squares:
   - **Plain feed-forward:** 128 taps, 24 after the cursor, trained on the field sync and the 312 segment syncs.
   - **Decision feedback:** 89 feed-forward taps (48 after the cursor) and 128 feedback taps. It is trained on the
     field sync and on the trellis-decoded symbols of the previous field once two fields decoded cleanly. It is
     solved afresh every fourth field while the channel stays clean.
   - **Fallbacks:** if the plain fit is poor, a decision feedback equaliser is trained on the sync alone. If a field
     loses more than 10 % of its segments, the receiver tries up to three rounds of a decision feedback equaliser
     trained on the field's own decisions, then the plain equaliser. The best try is kept.
   - The decision-directed gain correction and the SNR measured on the decoded path come from the C++.
9. **Trellis decoding:** a Viterbi decoder for the 12 interleaved encoders, side by side.
10. **De-interleaving:** the convolutional byte de-interleaver (52 branches).
11. **Reed-Solomon (207,187)** from `rust/rusty_air_sdr_fec`.
12. **De-randomising,** then 188-byte TS packets.
13. **Output.** Only packets that passed Reed-Solomon go to the front end. A failed packet calls `mark_loss()`.
14. **ATSC-M/H.** The receiver detects ATSC-M/H Groups (118-packet runs in 156-packet slots) and reports whether they
    are present and their share of the slots.

Outputs:

- Everything the TV front end gives: one `Decode` per service ("Service 1: ONAIR-1 (TV)"), the `services`, `epg` and
  `pids` tables, audio and captions.
- A table `atsc` (once a second): pilot, segment and field sync, carrier offset, clock offset, SNR on the sync and on
  the data, equaliser kind, fields, Reed-Solomon counts, segment error rate, lock losses and M/H.
- An image `atsc_levels`: the histogram of the equalised levels, with the 8 ideal levels marked.
- An image `atsc_taps`: the equaliser response.
- The status shows the lock stage, the data SNR and the front end's service summary.
- The settings are the front end's.

## Generator

The generator is in `modulator.rs`:

- **Transport stream.** The tvcore test multiplex runs at the ATSC payload rate (19.39 Mbit/s). Its DVB tables (SDT,
  NIT, EIT, TDT) are dropped. PSIP takes the place of null packets: MGT, TVCT (ONAIR-1 is 7.1 TV and ONAIR-2 is 7.2
  radio), STT, and EIT-0 with three hour-long programmes per channel.
- **Coding.** Randomiser, RS(207,187), byte interleaver and 12-way trellis encoder. The field syncs alternate in
  polarity.
- **Modulation.** Channel-centred 8-VSB with the pilot (+1.25), shaped by the root-raised-cosine pulse (β = 0.1152) at
  2 samples per symbol.
- **Channel.** Echoes (delay, gain and phase; pre-echoes too), carrier offset, and white noise. The SNR is the data
  power over the noise in 5.38 MHz, as in the C++.
- **Resampling.** A windowed sinc resampler produces any rate from 1 Msps to 21.5 Msps, with an optional clock offset
  in ppm.

## Tests

Run `cargo test --release -p rusty-air-sdr-mode-atsc`: 11 tests in about 20 s (one more is `#[ignore]`d, a parameter sweep).
Each generator test checks that every packet that passed Reed-Solomon is bit-exact with the packet sent at its place.

- **Clean signal:** 0.6 s gives 6812 packets, none bad, both services, and lock.
- **White noise at 15.0 dB** (the 8-VSB threshold, about 15 dB): both services. At most 1 % of the packets in the
  second half are bad; the measured result is 0. In the sweep, the steady state is free of errors at 15.0 dB, about
  1 % of the segments fail at 14.5 dB, and the first 4–5 fields fail more while the decision feedback equaliser has
  not yet been trained. At 16 dB and above, the steady state is clean.
- **Multipath** at 25 dB: a post-echo at −3 dB, 10 µs (108 symbols, beyond the reach of the plain equaliser), plus a
  pre-echo at −10 dB, −2 µs. Both services are found. At most 1 % of the packets in the second half are bad; the
  measured result is 19 of 4030, because the data SNR left after equalisation is about 16 dB. In the sweep, single
  echoes decode without errors: −6 dB at 3 µs, −6 dB at 5 µs, −3 dB at 10 µs, and −10 dB at −2 µs.
- **Carrier offset −150 kHz and clock +30 ppm** at 25 dB: both are measured within 100 Hz and 3 ppm. The second half
  is free of errors.
- **I and Q swapped:** detected, and the services are found.
- **Block sizes 1, 37 and 4096:** the same services and the same packets.
- **Junk input:** empty, NaN, infinite, huge and random input, a rate that is too low or NaN, and bad settings.
  Nothing panics and nothing locks.
- **Another rate:** generator and receiver at 8 Msps.
- **Unit tests:** a field round trip (encoder to decoder over 4 fields, bit-exact), the level quantiser, and the M/H
  detector.

## C++ bugs fixed / changes

- **Lock loss on a strong echo.** The symbol clock switched from the wide loop to the narrow one in a single step after
  300 segments. With a strong echo the wide integrator was left several ppm off, and the clock drifted by most of a
  sample over a field. The equaliser, trained at the field start, then failed towards its end, and the segment sync
  was lost. The gains now narrow geometrically over the 300 segments.
- **Segment lock lost while fields still decode.** A run of poor segment sync patterns (common under a strong echo)
  lost the segment lock even while the field syncs still came on time. Now it does not while the field sync holds.
  Separately, after 9 missed field syncs in a row the field lock is given up and searched for again (the C++ only
  counted them).
- **Training on undecodable fields.** A field counted as "clean" for training the next field's decision feedback
  equaliser even when most of its segments failed Reed-Solomon. Now at most a quarter may fail.
- **Pre-echo reach.** The decision feedback equaliser has 48 future taps instead of 24, so a −10 dB pre-echo at 2 µs
  combined with a strong post-echo is equalised.
- **Self-trained retry.** The C++ ran one round of the decision feedback equaliser trained on the field's own
  decisions. Here up to three rounds run, each starting from the better result so far.

## Not ported

- **Speed.**
  - The field worker thread. Everything runs in `process()`.
  - The SIMD kernels (AVX2, SSE2 and NEON).
  - The two-thread matched filter.
  - The shedding of optional work when behind.

  The demodulator is plain Rust. On the test machine it handles about 1/3 of real time at 10.76 Msps, so a live 6 MHz
  channel will drop samples on slow machines.
- **Far-echo cancellers.** The pre-echo canceller (an earlier path stronger than, or beyond the reach of, the future
  taps, up to 330 symbols) and the post-echo canceller (paths 118–480 symbols late) are not ported. Echoes beyond 128
  symbols late or 48 symbols early are not equalised.
- **Tracking equaliser.** The per-segment LMS tracking equaliser for moving echoes (A/74 R.1 / R2, up to 5 Hz) is not
  ported.
- **Reuse after a gap.** After a short fade, the C++ reused the last taps. Here the decoder and the equaliser restart.
- **ATSC-M/H services.** Only their presence is detected, not the services themselves (as in the C++).
- **The C++ level tap and the debug environment variables.**
- **Screen layout.** The four-panel ATSC screen of the C++ app is given as a table and two pictures. The "symbol levels
  in sequence" scatter plot is not drawn.

## Changes wanted outside this crate

None needed. A shared `Gaussian noise` helper in `rusty-air-sdr-dsp` for the generators would avoid each mode writing its own.
