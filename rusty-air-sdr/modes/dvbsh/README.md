<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->

# rusty-air-sdr-mode-dvbsh: DVB-SH

DVB-SH (ETSI EN 302 583 V1.2.1) mobile TV, ported from `core/src/dvbsh/` of the C++ app (receivers, generators,
channel coding) and the signal screen of `app/dvbsh/`. The decoded transport stream goes to the TV front end of
`rusty-air-sdr-mode-tvcore` (services, guide, player, recording), which makes the service decodes and tables.

| C++ row | id | what it does |
|---|---|---|
| DVB-SH | `dvb_sh` | SH-A (OFDM) and SH-B (TDM) receiver, channel width and waveform found automatically |

Input: 64/7 MHz complex (the OFDM rate of an 8 MHz channel; narrower channels are resampled inside to their own OFDM
rate, the TDM front end resamples to two samples per symbol). Default frequency 2177.5 MHz (S band).

## What is in it

* **Channel coding** (`fec.rs`, clauses 5.1 - 5.4): EHEADER with CRC-16, the eight 188-byte packets with their CRC-16
  each, the EScrambler; the 3GPP2 turbo code (both constituent encoders, the turbo interleaver of table 5.5 for 12282
  and 1146 bits, all 12 puncturing patterns of tables 5.2 / 5.3 with their tail patterns) and a log-MAP decoder with the
  linear max* correction, at most 8 iterations, stopping as soon as every CRC of the EFRAME checks; the bit-wise
  interleaver with the 126-of-128 rate adaptation; the 48-branch convolutional time interleaver with every profile of
  the TPS / signalling field (common multiplier, late taps, slices, slice distance, non-late increment).
* **SH-A, OFDM** (`ofdm.rs`, `rx.rs`, `ofdm_gen.rs`): 1K / 2K / 4K / 8K, every guard, QPSK, 16-QAM, hierarchical
  16-QAM (alpha 1 / 2 / 4, HP or LP stream), the symbol interleaver with the 1K permutation, the TPS with the DVB-SH
  bits (code rates, interleaver profile, super-frame number in the SH frame, cell id). Receiver: FFT size, guard and
  timing blindly from the cyclic prefix, fractional and integer carrier offset, TPS frame sync (BCH, up to two bit
  errors corrected), channel estimate from scattered and continual pilots with common phase and timing slope tracking
  (FFT window moved a sample at a time), soft demapping, SH-frame alignment, int8 soft time de-interleaver, turbo
  decoder.
* **SH-B, TDM** (`tdm.rs`, `rusty_air_sdr_dsp::scfront`): QPSK, 8PSK, 16APSK (gamma 3), PL slots with their two pilot fields, the PL
  scrambling (DVB-S2 Gold sequence, any code number), SOF, the signalling field (rate 1/5 turbo code, interleaver of
  table 5.6, both CRCs), frame width from the signalling field, the symbol rates of table 5.13 and the frame widths of
  table 5.12. Receiver: RRC matched filter with Gardner timing (the front end of `modes/dvbs`, copied), slot search on
  the pilot fields, carrier from the pilot phases, slot grid flywheel through blockages (erasures go into the
  de-interleaver), SOF and modulation detection, automatic symbol rate over table 5.13 for the channel width.
* **Mode** (`receiver.rs`): the C++ engine. Automatic channel width (5, 8, 7, 6, 1.7 MHz, 0.3 s each as OFDM) and
  waveform (then each width as TDM, 1.3 s each). Packets whose CRC checked go to the TV front end; a failed packet
  marks a loss.

Settings: `bandwidth` (auto / 5 / 8 / 7 / 6 / 1.7 MHz), `waveform` (auto / OFDM (SH-A) / TDM (SH-B)), `low_priority`
(hierarchical: the LP stream), `tdm_gold_code` (PL scrambling code number), `tdm_symbol_rate` (0 automatic), and the
front end's own settings. `set_tuning` offset: the channel is mixed to the centre.

Outputs: one decode "Signal: ..." per new set of signal parameters (fields: waveform, FFT, guard, modulation,
hierarchy, code rate(s), cell id, interleaver), then the front end's service decodes, tables, audio and text; a table
`dvbsh` (the C++ signal screen: width, offset, SNR, OFDM / TDM parameters, interleaver profile and its length in
seconds, cell id, TPS frames, code words and turbo iterations, packets) once a second. Status: lock, level, SNR (SH-A:
pilot SNR in the occupied band; SH-B: Es/N0 from the pilot fields), code word counts, carrier offset or clock offset.

Test signal (the C++ default): 5 MHz, 2K, GI 1/8, QPSK, rate 1/3, time interleaver {4, 48, 1, 0, 0}, the tvcore test
multiplex, 25 dB. `receiver::GenConfig` gives every option of the C++ synthesizer (width, FFT, modulation, hierarchy,
rates, guard, interleaver, TDM modulation / roll-off, SNR, carrier and clock offset).

## Tests

`cargo test --release -p rusty-air-sdr-mode-dvbsh`: 14 tests, 25 - 35 s on 4 cores. SNR in the stated tests is the ratio of
the signal to the noise in the whole 64/7 MHz input band unless said otherwise (for a 5 MHz OFDM signal the in-band
SNR is about 3 dB higher, as the status line shows).

| test | signal | condition | result |
|---|---|---|---|
| `mode_default_signal` | default (5 MHz 2K QPSK 1/3) | 0 dB, +25 kHz, +30 ppm clock, through the mode | Signal decode + both services, 0 bad code words (fails at -2 dB, so about 1.5 dB margin) |
| `mode_auto_width_8k_16qam` | 8 MHz 8K 16-QAM 1/2 GI 1/4, cell id 0x0A0B | 9 dB, -40 kHz, -20 ppm, everything automatic | width found after the 5 MHz try, services, cell id |
| `mode_tdm_automatic_rate` | TDM QPSK 1/3, 5 MHz, roll-off 0.25 | Es/N0 3 dB, +15 kHz, +40 ppm, rate searched | services |
| `mode_block_sizes_agree` | default, 15 dB | blocks of 4096, 37, 1 | the same decodes |
| `ofdm_2k_qpsk` | 2K QPSK 1/3 | 8 dB in band, +3 kHz | every packet, in order |
| `ofdm_hierarchical_lp_4k` | 4K hierarchical 16-QAM alpha 2, HP 1/3, LP 1/2 | 14 dB, -7 kHz | LP and HP streams, in order |
| `ofdm_1k_narrow_channel` | 1.7 MHz 1K QPSK 2/3 GI 1/32 | 7 dB, +1.2 kHz | in order |
| `tdm_qpsk` | TDM QPSK, fixed rate | Es/N0 8 dB, +5 kHz, +20 ppm | in order |
| `tdm_8psk_and_16apsk` | 6 MHz, roll-off 0.35, 8PSK / 16APSK rate 1/3 | Es/N0 7 / 9 dB, -9 kHz, -30 ppm | in order |
| `junk_input_and_settings` | NaN, infinities, empty, noise, a constant, bad settings | | no panic, no decode |
| unit tests | turbo code round trip through noise (4 rates), tables, time interleaver, TPS round trip with errors, permutations | | |

`cargo test --release -p rusty-air-sdr-modes registry` passes with this crate.

## C++ bugs fixed

* Packets whose CRC-16 failed were passed to the player with the transport_error_indicator set; here only checked
  packets go on and a failure marks a loss.
* After a one-sample move of the FFT window the C++ turned only the pilot-grid carriers (k multiple of 3) of the
  channel estimate; the continual pilots off the grid kept the old phase for the next drift estimate. All carriers
  turn here.
* The TDM symbol buffer had no bound while searching at a wrong symbol rate; it is bounded here.
* The TDM "Signal" line showed the timing loop's measured symbol rate, which changes every slot; here it shows the
  rate of table 5.13 (the measured one is in the table and the status).
* Non-finite input, LLRs and loop states are guarded (the C++ could carry NaN into the loops).

## Not ported

* The low latency extension of SH-B (annex B): LL_par_present is read and shown, LL bursts are not separated (the C++
  does not separate them either).
* IP / MPE: the transport stream goes to the TV front end like DVB-T; IP datagrams in MPE sections (what real DVB-SH
  services carry), MPE-FEC and ESG are not decoded (not in the C++ either).
* The SNR history plot of the C++ screen (the SNR is in the status and the table).
* The time de-interleaver memory is limited to 256 MB (the C++ allowed 768 MB); a longer profile is reported as "more
  memory than allowed".
* Only simulated signals were tested, as in the C++.
