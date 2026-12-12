<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->

# rusty-air-sdr-mode-dvbt: DVB-T and DVB-T2

The terrestrial digital TV receivers of OnAir, ported from `core/src/dvbt/` and `core/src/t2/` of the C++ app.
The decoded transport stream goes to the TV front end of `rusty-air-sdr-mode-tvcore` (services, programme guide, player,
recording), which makes the service decodes and tables.

| id | name | what it does |
|---|---|---|
| `dvb` | DVB | DVB-T2 and DVB-T, whichever the channel carries. Both demodulators run until one locks. |
| `tv_auto` | TV (auto) | The same, and it measures the occupied bandwidth (averaged spectrum), picks the channel bandwidth from it (8, 7 or 6 MHz), tries the others, and when neither standard is found reports **one** decode "Not recognised as DVB-T or DVB-T2: occupied bandwidth X MHz". |

Input: 64/7 MHz complex (the native rate of an 8 MHz channel). Parameters: `standard` (auto / DVB-T2 / DVB-T),
`bandwidth` (8 / 7 / 6 MHz; 7 and 6 are resampled inside to 8 and 48/7 Msps), `plp` (DVB-T2 PLP id, -1 the first data PLP),
`low_priority` (DVB-T hierarchical: the LP stream), and the front end's own settings.
Decodes: one "Signal: ..." per new set of signal parameters (standard, FFT, guard, pilot pattern, modulation, code rate, cell id),
then the front end's service decodes. Status: lock, level, SNR (data cells), LDPC / RS counts, front end.

Test signals: `dvb` makes DVB-T2 (8K, GI 1/8, PP2, 64-QAM 2/3 rotated, normal FEC, 3 TI blocks); `tv_auto` makes DVB-T
(2K, GI 1/8, 16-QAM 2/3). Both carry the tvcore test multiplex (two services, PAT/PMT/SDT/EIT).

## What is in it

* DVB-T (EN 300 744): 2K / 4K / 8K, all guards, QPSK / 16 / 64-QAM, hierarchical (HP or LP), all code rates, in-depth
  interleaver. Acquisition from the cyclic prefix over all modes and guards, integer CFO from the continual pilots, TPS
  (BCH checked), common phase from continual pilots, FFT-window steps taken out exactly as a phase slope, scattered-pilot
  channel estimate (time then frequency interpolation, delay centre measured), max-log soft demapper, Viterbi
  (own, vectorisable, chunks in parallel with rayon), outer deinterleaver, RS(204,188), energy dispersal.
* DVB-T2 (EN 302 755): P1 detection (all S1/S2), FFT 1K..32K, all 7 guards, normal and extended carriers, PP1..PP8,
  L1-pre / L1-post (BPSK..64-QAM, CRC-32, LDPC + BCH), type-1 data PLPs (one chosen by `plp`; several PLPs in a multiplex are untested, the generator makes one), QPSK..256-QAM, rotated
  constellations (2-D max-log demapper), cell / time (several TI blocks) / frequency deinterleavers, LDPC 16K / 64K all
  rates (layered normalised min-sum, blocks in parallel with rayon), BCH, BB descrambling, BB frames to TS
  (tvcore `BbUnpacker`: normal and high-efficiency mode). Fine and integer CFO, clock offset from P1 spacing with
  fractional timing taken out as a phase slope, channel time smoothing that widens when the channel is still.
* A DVB-T modulator and a DVB-T2 modulator (single PLP) for the generators and tests.

## Tests (`cargo test --release -p rusty-air-sdr-mode-dvbt`, about 7 s on 4 cores)

Bit-exact TS (every received packet continues the sent stream, none missing in between) for:
DVB-T 8K 64-QAM 2/3 (30 dB), 2K QPSK 1/2 (8 dB), 8K 16-QAM 2/3 with +31 kHz and +4 ppm, 2K 16-QAM 3/4 GI 1/4 with
-12.3 kHz and -5 ppm, 8K hierarchical 64-QAM alpha 2 (HP and LP streams, each bit-exact), 4K in-depth; DVB-T2 8K 64-QAM 2/3 rotated (30 dB; and 22 dB with +40 kHz / +5 ppm, -23.5 kHz / -4 ppm),
32K 256-QAM 3/5 extended GI 19/256 PP4, 16K 16-QAM 3/4 GI 1/4 PP1, 2K QPSK 1/2 16K-FEC (6 dB), 1K and 4K.
Block sizes 1, 37 and 4096 give identical packets (DVB-T and DVB-T2). Receiver level: both generators decode to the
"Signal" decode and both services; a 7 MHz DVB-T channel is found by `tv_auto`; `dvb` with the 6 MHz setting;
2 MHz of noise-like signal gives one "Not recognised" decode with 2.17 MHz; random / NaN / infinite / huge / empty input
and bad settings do not panic.

SNR thresholds (AWGN, SNR over the whole 64/7 MHz band; in-band C/N is about 0.8 dB more), first SNR with every block / packet
correct (`--ignored` sweeps `dvbt_snr_sweep`, `t2_snr_sweep`):

| signal | threshold | theory (C/N) |
|---|---|---|
| DVB-T 8K 64-QAM 2/3 | 16 dB | 16.5 dB |
| DVB-T 8K 16-QAM 2/3 | 11 dB | 11.1 dB |
| DVB-T 2K QPSK 1/2 | 3.5 dB | 3.1 dB |
| DVB-T2 8K PP2 64-QAM 2/3 rotated | 13.5 dB | ~13 dB |
| DVB-T2 8K PP2 16-QAM 2/3 rotated | 9 dB | |
| DVB-T2 8K PP2 QPSK 2/3 rotated | 3.5 dB | |

Speed (release, loaded 4-core machine): DVB-T 8K 64-QAM 1.2x real time on 2 threads (0.7x on one), DVB-T2 8K 64-QAM
1.4x on 2 threads (`--ignored` benches in `tests/bench.rs`).

## Partial band (a radio slower than the channel)

A DVB-T / T2 channel is 5.7 to 7.6 MHz wide; an RTL-SDR gives 2.4 (at most 3.2) Msps. The engine still resamples the
radio's samples up to 64/7 Msps, so the input has signal in the middle and nothing at the edges. `DvbCore` sees that in
the averaged spectrum (more than 12 % of the band over 50 dB down, and the band passed narrower than the channel) and
switches both demodulators to reading the signalling only (`src/receiver/narrow.rs`):

* DVB-T: the integer carrier offset is searched over every shift (the tuned frequency may be anywhere in the
  channel); the 8K / 4K continual pilots repeat every 1704 carriers, so close pilot pairs times their known values
  pick the right copy (`src/dvbt/rx/narrow.rs`). Then TPS as usual (every TPS carrier carries the same bit, BCH
  checked every frame): FFT size, guard, constellation, hierarchy, code rates, cell id. No equalisation, no Viterbi.
* DVB-T2: P1 decoded on the carriers inside the band (carrier offset over the whole band; S1 only when the slice
  reaches a channel edge, else read as SISO), believed after 3 P1s in a row whose frames start with OFDM symbols at
  the FFT size P1 gives (a narrow carrier also correlates at the P1 lags; it is also refused when its energy sits in a
  few bins). The guard interval from the cyclic prefix; L1-pre (and L1-post when it decodes) with the cells outside
  the band as erasures. The data PLP is not decoded. Strong narrow spurs (over 10x the 80th percentile of the visible
  bins) are notched before the P1 is read, the radio's DC spike is removed by a slow running mean, and the guard
  search subtracts the mean, because on a real HackRF capture they made the P1 fail and the guard read 1/8 for 1/128.
  P1 candidates in partial band are limited to 15 decodes a second, so noise does not cost more CPU than a lock.

Decodes: "Signal: ..." with `partial_band`, `seen_mhz`, `channel_offset_hz` (channel centre from the tuned frequency),
`tps_frames_ok` or `p1_count` / `cp_frames` / `frame_ms` / `l1_pre_decoded`. The status line says how much of the
channel the radio passes and that there are no pictures or sound. `tv_auto` tries 8, 7 and 6 MHz for 2 s each and its
"Not recognised" says that the radio passes only part of a channel. Pictures and sound need a radio that covers the
channel (64/7 Msps for 8 MHz: HackRF, SDRplay, Airspy R2, USRP...).

Measured (`tests/narrow.rs`; `examples/dvb_file.rs` on GNU Radio gr-dtv signals cut to 2.4 Msps, SNR over the radio's
band): DVB-T 8K 64-QAM 2/3 TPS and cell id at every offset tried (0, +-1.5, -2.9 MHz) down to 0 dB SNR (-3 dB: 2 of 45
TPS blocks fail); DVB-T2 32K GI 1/128 PP7 extended: P1 and guard down to -3 dB, L1-pre in 14 of 15 frames at 10 dB,
none at 6 dB; L1-post not decoded from a slice. 3.2 Msps works the same; 1.024 Msps finds nothing. None of the off-air
narrowband recordings tried (DMR, P25, MPT 1327, NFM, ham DRM, a DVB-S slice) gives a DVB decode.

Off air (indoor HackRF capture of a DVB-T2 multiplex, about 3.5 dB SNR, cut to 2.4 Msps): the full band reads
"DVB-T2 32K GI 1/128 PP7 ext" from L1-pre (CRC ok) but is too weak for L1-post or data. The 2.4 Msps slice finds the
same 32K GI 1/128 with 40 P1s in a row (frame 216.9 ms) tuned to the centre, 36 at +1.5 MHz and 4 at -2.5 MHz;
L1-pre does not decode at that SNR. CPU: partial-band search on non-DVB input runs at 0.4 to 1.3x real time on one
core, below main's full-band search on the same files; the full band is unchanged (5.28 s against 5.31 s on main for
4 s of signal). Most of the time is the existing P1 lag search, which main runs the same way on a full-band input;
on a slower machine it can fall behind real time (a reviewer measured 1.5 to 2.1x on the P25 and DMR files), as the
full-band DVB modes on main already do. The frame length is shown only when the P1 spacing is a possible T2 frame
(250 ms or less): a longer gap means a P1 was missed. `locked` stays false on a partial band: it means the stream
(pictures and sound) decodes; the "Signal" decode and the status line say what was found.

Not tested yet: DVB-T partial band on an off-air signal (only gr-dtv signals; no DVB-T transmitter is in reach of the
test radio), and a live run through the app on an RTL-SDR (the slices above are digital cuts of HackRF captures, so
the RTL's own DC spike, filter slope and spurs are not covered).

Reproduce the gr-dtv results: `tools/gr-dtv/run.sh` (needs GNU Radio 3.10 with gr-dtv; it writes the signals to
`$OUT`, default /tmp/grdtv, and runs `examples/dvb_file.rs` on them at three tuning offsets).

## Not ported

* DVB-T2: type-2 (sub-sliced) PLPs, common PLPs (not merged with the data PLP), time interleaving over several frames
  (`TIME_IL_TYPE` 1 / frame interval > 1), MISO, T2-Lite and FEF contents (skipped), multiple RF (TFS), in-band
  signalling / L1 in the data, T2-MI output, the L1 belief-propagation fallback (min-sum with three scalings only).
* DVB-T: DVB-H time slicing and MPE-FEC (TPS bits read, not acted on).
* `tv_auto`: only DVB-T and DVB-T2 are detected. DVB-C, DVB-S/S2, ISDB-T, ATSC 1.0 / 3.0, DTMB and analogue TV detection
  and the switch to their receivers (C++ `app/autodet`) are not ported; they are reported as "not recognised" with the
  measured bandwidth.
* The C++ mobile-channel options (Doppler-adaptive Wiener estimate, delay-span narrowing) and the C++ PAPR / tone
  reservation handling (ignored at the receiver).

## C++ behaviour changed

* The C++ DVB-T receiver keeps a running sum of per-symbol phase-slope fits (`accSlope`): its noise random-walks and
  is multiplied by the carrier index, costing 2-3 dB at low SNR in this port's tests. Only the common phase is chained
  here; FFT-window steps are known and taken out exactly. The same in DVB-T2.
* DVB-T2: the window's sub-sample position is taken out as a phase slope, so whole-sample window steps under a clock
  offset no longer jump the channel between symbols (the SNR estimate read 8 dB at a true 22 dB with 5 ppm).
* DVB-T2: the channel is averaged over a longer time window when the pilots show it is still, about 1 dB better.

## Third-party

`src/t2/tables.rs` holds DVB-T2 tables dumped from gr-dvbt2 (GPL-3.0, gr-dvbt2 authors), as in the C++ tables.
