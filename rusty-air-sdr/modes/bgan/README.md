<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->

# rusty-air-sdr-mode-bgan

Inmarsat BGAN (ETSI TS 102 744 "Family SL") forward carriers, ported from `core/src/bgan` (and the carrier
detector it uses, `core/src/inmsat/inmsat_detect.cpp`). Receive only: signalling and carrier structure; no
voice, no user data, no subscriber identity (PDUs addressed to one terminal are counted, never parsed).

Based on OnAir by Kristijonas Adomaitis - https://on-air.dev (GPL-3.0-or-later). The forward-bearer tables
(`data/tables.deflate`, index in `src/tables_index.rs`) are the numeric tables of ETSI TS 102 744-2-1 Annexes
C.1 and C.2, taken unchanged from the C++ `bgan_tables_data.inc` (made by `tools/bgan_tables.py`); see
`THIRD_PARTY.md`, "Family SL (BGAN) forward bearer tables".

Like the C++ mode, this has never been checked on a real BGAN recording: only on the test generator.

## Mode

| id | C++ row | What it does |
|---|---|---|
| `inmarsat_bgan` | Inmarsat BGAN | A 2 MS/s capture. A spectrum detector (median floor, regions 3 dB over it, confirmed in two 1 s searches in a row) finds the carriers; each one 6 to 225 kHz wide gets a channel (mixer and power-of-two resampler) and a demodulator at the symbol rate its width suggests (8.4, 33.6, 84 or 168 / 151.2 kBd; a wide one that does not lock in 4 s tries the other rate). The demodulator: RRC matched filter, pilot-comb FFT search for timing and fine frequency, unique-word correlation for frame start, subtype and the frequency alias (a large offset is mixed out and searched again), then per 80 ms frame: pilot frequency tracking, pilot and unique-word channel estimate, max-log soft demapping (QPSK, 16, 32, 64-QAM), the outer interleaver of FR80 bearers, the 16-state turbo decoder (max-log-MAP, up to 8 iterations, stops when the CRC is good) and descrambling. Each FEC block is read as Bearer Control PDUs (CRC-16 X.25): the bulletin board (RNC, frame number, bearer, spot beam), the AVPs (satellite location, beam info, PLMN, primary bearers, GPS time, state vectors, ForwardBearerCodeRate for the next frame's X4/16 blocks), the return schedule, the spot-beam map, bearer tables, GPS ephemeris and the system-information index. A wide carrier that does not lock is checked for the spectrum lines of GMR-2 class (IsatPhone type) OQPSK. |

Outputs:

* Table `carriers`: MHz, bearer and subtype, state (searching / frame sync / decoded), C/N0, spot, beam type,
  satellite, network (MCC-MNC), load (share of FEC blocks that carried something). Rows of carriers that went
  away stay.
* Table `beams`: the primary bearers the network announces (spot, MHz, bearer type).
* Table `signalling`: per decoded carrier: RNC, BCT, frame, return channel and bearer, reserved return slots,
  connections listed, PDU counts (broadcast / connection / addressed / bad), GPS time, system information.
* One decode per broadcast PDU in plain language ("bulletin rnc 3 frame 62 bearer 0 spot 0 satellite 2 at
  24.9 E beam global 0 network 901-11 GPS time ... return schedule ..."), with fields MHz, bearer, RNC, spot,
  beam, network, satellite. A repeat of the same content (the frame number aside) from the same carrier is
  held back for 30 s; parameter `every_pdu` shows all (12.5 per second per carrier).
* Status: "N carriers, M BGAN bearers, satellites, network, FEC blocks good / bad"; locked when a carrier decodes.

Parameters: `max_carriers` (1-16, default 8), `every_pdu`, `decode_all` (off: only the first FEC block of each
frame), `clear` (`yes` forgets the tables and restarts the demodulators).

Generator: five carriers in a 2 MS/s capture at C/N0 70 dB-Hz each, as the C++ synth: F80T0.25Q-1B global beam
at -280 kHz, F80T1Q-4B (subtype L2) at -150 kHz, F80T1X-4B at +25 kHz, F80T4.5X-8B at +180 kHz and FR80T5X16-9B
(subtype H1) at +380 kHz, each with real frames, FEC and a synthetic bulletin board, AVPs, a return schedule and
connection PDUs.

## Tests

`cargo test --release -p rusty-air-sdr-mode-bgan`: 12 tests, about 21 s.

* All 118 published tables load; every frame layout is 80 ms; each table's turbo code decodes clean input in
  2 iterations and, with no bit error, input at Es/N0 = capacity + 3 dB.
* Every bearer type through its real frame (C/N0 = Annex B figure + 6 dB, +150 Hz, 2 ppm): the bulletin board,
  spot beam and PLMN decode; F80T1Q-1B (no published tables) holds frame sync.
* Sensitivity (AWGN, deterministic noise): at the Annex B C/N0 for BLER 1e-3 (48.3 dB-Hz F80T0.25Q, 51.5
  F80T1Q-4B, 61.5 F80T4.5X, 67.5 FR80T5X64) at least 85 % of the frames give their bulletin board, acquisition
  included. The ignored test `sweep_sensitivity` found 90 % of frames from: F80T0.25Q 46.3, F80T1Q-4B 51.5,
  F80T1X-4B 52.0, FR80T2.5X4/16 56.0, F80T4.5X 58.5, FR80T5X16 59.5, FR80T5X64 64.5 dB-Hz.
* Frequency offsets -4000 to +4500 Hz (beyond 3 % of the symbol rate the mixer path is used) at Annex B + 4 dB;
  the measured offset within 50 Hz.
* Clock offsets: 50 ppm (8.4k), -50 (33.6k), 20 (84k), 50 (151.2k), -20 and 50 ppm (168k 64-QAM).
* The whole receiver on the five-carrier signal at 72 dB-Hz, 8 s: all five found, identified (bearer, spot,
  beam type), network 901-11, satellite, the primary bearers table, fewer than 200 decodes (repeats held back).
* Same decodes for blocks of 1, 37 and 4096 samples, for the demodulator and for the whole receiver.
* No panic on empty, Gaussian, NaN, infinite or huge input, bad parameters, random PDU octets.
* Signalling round trip (bulletin board, AVPs, return schedule, a connection PDU counted, a bad CRC, a
  ForwardBearerCodeRate AVP).
* A GMR-2 class OQPSK carrier is told apart.

## Changes from the C++ (bugs fixed)

* Timing: the C++ took one frame's within-frame slope as a clock error (`frames < 20`) and jumped the clock.
  With QPSK at roll-off 0.13 (FR80T2.5X4/16) the data next to the pilots make that slope noisy, so it jumped
  on noise and lost a third of the frames even at 90 dB-Hz; and the rate loop (gain 0.05) was too slow for a
  cheap SDR's clock: the wide bearers lost lock at 50 ppm. Now a clock jump needs two frames that agree and a
  straight line over the three thirds (half the step on the first frame), and the rate loop gain is 0.2.
* The demodulator filtered a whole input block before it searched; a restart after mixing out a large offset
  then threw away a block-size-dependent number of samples, and only 8 steps ran per block. Now samples are
  filtered only as far as the next step needs, so the result does not depend on the block size; likewise the
  receiver plans its channels exactly at the detector's search boundaries.
* Adding one carrier rebuilt the shared channeliser and restarted the acquisition of every carrier; now only
  the new carrier gets a channel.
* The satellite name repeated its longitude ("Alphasat (25 E) (24.9 E)").
* Bounded lists (satellites, PLMNs, primary bearers, archive, lines); NaN and infinite samples are zeroed.

## Not ported

* The Scan button (stepping the radio across 1525-1559 MHz, a few seconds per step, rows kept between
  steps): the receiver cannot retune the radio. The rows of carriers that went away are kept, so a manual
  retune through the band builds the same table.
* The CSV and text export buttons (UI).
* The C++ frequency-domain channeliser (`lora::FdChannelizer`, one shared FFT): replaced by a mixer and an
  `rusty_air_sdr_dsp::Resampler` per carrier (cost about 0.04 s per carrier per second of 2 MS/s signal). The channel
  centre is fixed when the channel opens (the C++ followed the detector slowly, but only applied it at the next
  rebuild); the demodulator absorbs the rest.
* `setForceBearer` exists (`BearerDemod::set_force_bearer`) but is not a parameter (the C++ UI did not offer it
  either).
* What the C++ does not do either: return-link bursts, F80T1Q-1B decoding (its tables are not published:
  frame structure only), PDUs addressed to a terminal, connection PDUs' content, Family SL voice or data.
