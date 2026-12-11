<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->

# rusty-air-sdr-mode-x40b

Nineteen modes ported from `core/src/x40/` (C++) to Rust. `PORTED.tsv` maps each C++ row name to its Rust id.

The decoder frame in `src/common.rs` is copied from x40a (`X40Rx`: a `Decoder` feeding a `Sink` of rows, good and bad
frames, energy, and telemetry made of a headline and facts):

- Decoder modes turn each row into a `Decode` with the fields kind, id, text, level_db and time_s, plus any extra fields.
- Measurement modes write each row to the text channel "events".
- Every mode publishes `TableOut` "<id>-facts", "<id>-events" and "<id>-plot<n>" every 0.25 s. `Tel` gained `images`,
  published as `ImageOut` "<id>-<key>" (used by the MER meter).

Input is cleaned before use (NaN becomes 0, values clamped to ±1e6, blocks cut to 64 k samples). All buffers are
bounded, nothing blocks, there is no `unsafe`.

## Licence and third-party notices

GPL-3.0-or-later. The Rivet modes (`rivet.rs`, `xpa.rs`, `crowd36.rs`, `f01.rs`, `f06.rs`, `gw.rs`) keep Rivet's tables
and message logic: Rivet Copyright (C) 2011 Ian Wraith, GNU General Public License v3 or later,
https://github.com/priyom/Rivet. This program comes with ABSOLUTELY NO WARRANTY.

## Modes

| id | Kind | Rate | What it does |
|---|---|---|---|
| ook_pulse | decoder | 250 k | OOK / ASK burst analyser: slices the envelope, measures pulse and gap widths, classifies PWM / PPM / Manchester, gives bits, hex, timing and repeat count; a table of the last burst |
| scada | decoder | 96 k | SCADA data radios: Bell 202 / V.23 AFSK 1200 Bd and 2-FSK / 4-FSK at 4800, 9600 and 19200 bit/s, seven chains at once; 8N1 / 8E1 / 8O1 (both polarities) and HDLC (NRZ, NRZI) framers; Modbus RTU and DNP3 (link, transport, application, objects, IIN, class polls, time sync, unsolicited); request/response pairing with response time; devices and their points as facts; unknown bursts kept raw |
| rc_ppm | decoder | 200 k | 72 MHz RC PPM frames: channel count, pulse widths in µs, polarity, frame rate |
| passband | measure | 48 k | Finds every signal in the passband and classifies it (carrier, CW, FSK/RTTY, PSK, FM voice, SSB voice, wide data) with its track history |
| fsk_modem | decoder | 8 k | Bell 103 orig/answer, V.21 ch1/ch2, V.23, Bell 202 or a custom baud/shift; sideband and dial error found per burst; bytes in hex and ASCII |
| xpa | decoder | 8 k | XPA 20-tone MFSK at 10 and 20 Bd: start, message start, five-figure groups, block sync, break, end |
| xpa2 | decoder | 8 k | XPA2 16-tone MFSK at 7.8125 Bd: groups and end |
| crowd36 | decoder | 8 k | CROWD36 34-tone MFSK at 40 Bd: sync tones, then raw characters (letters/figures) |
| fsk200_500 | decoder | 8 k | FSK200/500 (F01): async ITA2 figure groups, both shift senses, framing errors |
| fsk200_1000 | decoder | 8 k | FSK200/1000 (F06, F06a): 288-bit blocks, CRC-16, one-bit correction, headers, figure / ASCII / file traffic |
| gw_fsk | decoder | 8 k | Globe Wireless 100 Bd bursts: channel markers with station, packets, MMSI, traffic, position reports, ACK |
| uvb76 | measure | 24 k | UVB-76 buzzer: buzz rate and length, breaks, voice messages notified |
| vlf_msk | measure | 8 k | VLF MSK stations: bit rate, carrier, on/off and mode changes, station hints |
| mer | measure | 100 k | Blind BPSK/QPSK/8-PSK: symbol rate, MER, EVM, constellation picture |
| freq_acc | measure | 16 k | Carrier frequency error, ppm, drift and Allan deviation |
| ptt_log | measure | 16 k | Carrier on/off log: transmissions, duty cycle, kerchunks, stuck key |
| input_health | measure | 250 k | Level, clipping, DC offset, IQ gain/phase mismatch, image rejection, verdict |
| phase_noise | measure | 250 k | Phase noise in dBc/Hz at standard offsets, spurs, jitter |
| ssb_test | measure | 12 k | SSB transmitter: carrier and opposite sideband suppression, IMD3/5/7, harmonics |

## Tests

`cargo test --release -p rusty-air-sdr-mode-x40b`: 66 tests, about 13 s (all pass); clippy `-D warnings` clean;
`cargo test --release -p rusty-air-sdr-modes registry` passes. Every mode has a test with a generated signal, a noise case from
the deterministic `Rng`, offset / clock cases where the mode allows, random / NaN / empty / huge input
(`robustness`), and blocks of 1, 37 and 4096 samples giving the same results.

Thresholds checked (noise from a seeded PRNG):

- XPA: ≥ 29 / 30 groups at 10 dB SNR in 3 kHz (both speeds, any offset, lower sideband, 300 ppm and drift); ≥ 90 % at
  −10 dB (10 Bd) and −7 dB (20 Bd), the C++ targets. XPA2: ≥ 11 / 12 groups at 6 dB.
- CROWD36: ≥ 39 / 40 groups at 10 dB (offsets, −500 ppm, drift); ≥ 90 % at −2 dB.
- FSK200/500: ≥ 59 / 60 groups at 15 dB (offsets, ±1 % clock, reversed shift, lower sideband); ≥ 90 % at 10 dB.
- FSK200/1000: ≥ 19 / 20 blocks and both header rows at 15 dB; 3 single-bit errors corrected; F06a file and ASCII
  blocks; ≥ 90 % at 8 dB with no wrong block shown as CRC OK.
- GW FSK: all markers, text and MMSI packets at 15 dB in every case (offsets, +1 % clock, reversed shift); position
  report, 5/41 traffic, ACK; ≥ 90 % of packets at 10 dB.
- SCADA: all 13 link types named exactly at 75 dB-Hz; impairments (±1500 Hz, drift 400 Hz/s, ±300 ppm, level ×0.001 /
  ×30, deviation −30 / +30 %, twist ±6 dB, 192 ksps input, continuous carrier); ≥ 9 / 10 frames at 56 (Bell 202,
  2-FSK 4800), 59 (2-FSK 9600), 62 (2-FSK 19200, 4-FSK 4800), 67 (4-FSK 9600), 70 dB-Hz (4-FSK 19200), and no wrong
  frame 9 dB lower; response time within 15 ms; the C++ protocol tests (Modbus and DNP3 trackers) ported.
- FSK modems: Bell 103 at 6 dB and Bell 202 at 14 dB in 3 kHz. RC PPM: 14 dB C/N in 40 kHz. OOK: 15 dB C/N in
  100 kHz. VLF MSK: 3 dB in 2 kHz. Carrier accuracy: within 0.3 Hz at 35 dB-Hz. MER: within 2 dB at Es/N0 10–18 dB.
  SSB test: −50 dB harmonic read at 70 dB. Passband: 18 dB in one bin.
- No rows from noise alone or a steady carrier in every decoder (FSK200/500 text is also tried on F06 and GW).

## C++ bugs fixed

- SDR input health: the DC offset "dB under the RMS level" was printed with the wrong sign.
- Passband: the centre-jitter value of a track was computed but never used, so RTTY could be called a carrier; a carrier
  now also needs a single line in its long-term spectrum.
- FSK200/500: a line made mostly of framing errors (the reversals before the traffic at a 1 % clock error) was kept and
  pushed the first groups over the 80-character line end; such a line is now dropped at its next framing error.
- MER: the Gardner timing step is clamped (0.5–1.5 samples per symbol) so a bad estimate cannot stall or run away.

## Not ported

- C++ UI parts: alerts, the SCADA "Devices" tab and its CSV / JSON exports, the wall-clock time of each SCADA message
  (the stream time is kept), and the shared SCADA store (the tracker lives in the receiver; devices and points are
  reported as facts, at most 16 devices and 24 points each).
- SCADA runs at 96 ksps input (integer multiples are decimated); the C++ front end had an arbitrary-ratio resampler.
- The OOK scatter of pulse widths is a table, not a plot. C++ telemetry structures that only fed the UI (the ppm
  correction hand-off of the carrier accuracy meter, the SSB limit check) are not ported.
- SDR input health measures the input after the engine's resampler, not the raw device stream.
- Rivet's GW ship-name database (the MMSI is shown, as in the C++ port).
- Every mode is tested on simulated signals only.
