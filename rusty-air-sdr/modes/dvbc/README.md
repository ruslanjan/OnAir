<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->

# rusty-air-sdr-mode-dvbc: DVB-C and DVB-C2

The cable TV receivers of OnAir, ported from the C++ app's DVB-C and DVB-C2 modes. The decoded transport stream goes
to the TV front end of `rusty-air-sdr-mode-tvcore` (services, programme guide, player, recording, UDP), which makes the
service decodes and tables. The LDPC / BCH / T2 tables and the DVB-T RS / outer interleaver / energy dispersal are
reused from `rusty-air-sdr-mode-dvbt` (and the S2 9/10, 8/9 parity tables copied from `rusty-air-sdr-mode-dvbs`).

| id | name | what it does |
|---|---|---|
| `dvb_c` | DVB-C | EN 300 429 / J.83 annex A and C: 16, 32, 64, 128, 256-QAM, symbol rate measured or set. |
| `dvb_c2` | DVB-C2 | EN 302 769: 4K OFDM, GI 1/64 or 1/128, L1 part 1 and 2, data slices Type 1 and 2, PLPs, 16 to 4096-QAM, 16K and 64K LDPC + BCH, TS payloads. |

### DVB-C (`dvb_c`)

Input 10 Msps complex. Parameters: `symbol_rate` (Msym/s, 0 = measure), `qam` (auto or one order), `annex`
(A: roll-off 0.15, C: 0.13), plus the front end's own. Decodes: one "Signal: DVB-C 64-QAM 6.952 Msym/s" per new
setting, then the front end's. Images: constellation and spectrum every 0.5 s.

Chain: symbol-rate measurement from the squared-envelope spectral line, RRC polyphase interpolator with a Gardner
timing loop, 28-tap T/2 equaliser (CMA, then decision-directed LMS), 4th-power carrier estimate and pull-in, phase
smoother, QAM order and spectral inversion found by trying them against the TS sync bytes, differential quadrant
decoding, Forney deinterleaver (I = 12), RS(204,188), energy dispersal. Resync after bad sync bytes, loss after
repeated failures.

### DVB-C2 (`dvb_c2`)

Input 64/7 Msps complex (the 8 MHz raster's rate; the 7.61 MHz C2 signal around the tuned frequency). Parameters:
`slice` and `plp` (-1: the first data slice / the first PLP of it), plus the front end's. When the application gives
the tuned frequency (`set_tuning`), the absolute carrier index is predicted from it; otherwise it is searched over the
whole preamble pilot sequence. Decodes: one "Signal: DVB-C2 GI 1/64, data slice 1 (Type 1) PLP 1 256-QAM 5/6" (fields:
network id, C2 system id, start frequency, slice and notch counts, window centre), then the front end's. Table
`dvbc2_plps` lists every data slice / PLP from L1 part 2. Image: the data-cell constellation every 0.5 s.

Chain: guard-interval correlation (both guards) for timing and fine frequency, 4K FFT, integer carrier offset and
absolute carrier index from the preamble pilots (differential reference sequence), clock offset tracked from the
symbol timing, preamble: L1 part 1 header (Reed-Muller (32,16), FHT decode), L1 part 2 time and frequency
deinterleaving, 16-QAM demap, T2 L1-post style LDPC 16K 1/2 + BCH with shortening and puncturing, CRC-32; data
symbols: scattered / continual pilot channel estimate (time then frequency interpolation), reserved tones and notches
skipped, data slice cells, time deinterleaver, frequency deinterleaver, FEC frame headers (Type 2: robust and
high-efficiency, RM coded), max-log demapper (separable, up to 4096-QAM), bit deinterleaver, LDPC (layered min-sum, a
second try with another scaling) and BCH, BB descrambling, BB frames to TS (tvcore `BbUnpacker`).

Generators: `dvb_c` makes 64-QAM 6.952 Msym/s annex A at 40 dB with the tvcore test multiplex; `dvb_c2` makes GI 1/64,
one Type 1 data slice, one PLP 256-QAM 5/6 64K at 35 dB at 346 MHz. The C2 test modulator (`c2::tx`) also makes
Type 2 slices, several PLPs, notches, time interleaving, 16K frames, every modulation and code rate, carrier / clock
offsets, an echo and noise.

## Tests (`cargo test --release -p rusty-air-sdr-mode-dvbc`: 24 tests, about 22 s on 4 cores)

Every test checks the received TS packets against those sent, bit for bit, with no losses after lock.

* DVB-C: every order at 20 / 23 / 29 / 32 dB (16 / 32 / 128 / 256-QAM), 64-QAM at 35 dB; +120 kHz and +40 ppm;
  -75 kHz, -30 ppm, inverted spectrum, annex C; 5.217 Msym/s 256-QAM with an echo 12 dB down (rate measured, and set);
  block sizes 1 / 37 / 4096 give the same packets; junk (NaN, inf, noise) does not panic.
* DVB-C2: 256-QAM 3/4 at 35 dB; Type 2 robust headers 64-QAM 4/5 TI 4 GI 1/128 at 30 dB; Type 2 high-efficiency
  headers 16-QAM 4/5 16K TI 8 at 22 dB; 1024-QAM 3/4 at 36 dB; 4096-QAM 5/6 TI 16 at 44 dB; a notch and two PLPs,
  +37 kHz, +8 ppm, echo 15 dB down 1 us late at 33 dB; -60 kHz, -6 ppm, 64-QAM 9/10, frequency unknown (full
  carrier-index search) at 30 dB; block sizes 1 / 37 / 4096 agree; junk does not panic.
* Modes: each generator through its receiver ("Signal: ..." once, the "RustyAirSDR One" service, lock), bad parameter
  values and junk input.

SNR sweeps (`--ignored --nocapture`; Es/N0 of the lowest 0.5 dB step with no RS / FEC block error):

| DVB-C | 16-QAM | 32-QAM | 64-QAM | 128-QAM | 256-QAM |
|---|---|---|---|---|---|
| Es/N0, 0.4 s incl. lock | 17.5 dB | 20.0 dB | 23.0 dB | 26.5 dB | 30.0 dB |

| DVB-C2 (64K, GI 1/64) | 16-QAM 4/5 | 64-QAM 2/3 | 256-QAM 3/4 | 256-QAM 5/6 | 1024-QAM 3/4 | 4096-QAM 5/6 | 4096-QAM 9/10 |
|---|---|---|---|---|---|---|---|
| Es/N0, 0.7 s incl. lock | 12.0 dB | 15.0 dB | 21.5 dB | 23.5 dB | 26.5 dB | 34.0 dB | 37.0 dB |

## Bugs of the C++ app fixed here

* DVB-C2 modulator: the BB header CRC-8 state was not carried from one BB frame to the next.
* DVB-C2 receiver: the first data symbols after acquisition missed the common phase step of the absolute carrier
  index (clause 10.1), so the first FEC block failed when the carrier was offset.
* DVB-C: the timing interpolator's advance is clamped, and the resync loop gives up (loss) after repeated bad
  resyncs instead of cycling forever; the "phase buffer empty" check is replaced by an epoch counter so a relock does
  not drop the symbols around it.

## Not ported

* J.83 annex B (US cable / DOCSIS downstream: 64 / 256-QAM with trellis coding and the MPEG framing of annex B).
* DVB-C2 GSE (IP) payloads: GSE BB frames are counted in the status but not decoded.
* DVB-C2 input resampling: the input must be at 64/7 Msps (the clock offset of the transmitter is tracked, not other
  rates); no channel scan over several C2 systems; dependent static data slices and "PLP bundling" are not decoded.
* The C++ channel estimator's delay-adaptive time smoothing cut-off (a fixed interpolation is used), separate decoder
  threads, and some telemetry (equaliser taps, MER history plots).
