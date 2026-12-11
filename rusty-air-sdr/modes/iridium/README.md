<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->

# rusty-air-sdr-mode-iridium

L-band satellite modes: Iridium, Inmarsat Aero, Inmarsat-C, and one wide receiver for all Inmarsat carriers.
A Rust port of the C++ code in `core/src/iridium`, `core/src/aero`, `core/src/inmc` and `core/src/inmsat`.

Based on OnAir by Kristijonas Adomaitis - https://on-air.dev

| Mode id | C++ row | Rate | Default |
|---|---|---|---|
| `iridium` | Iridium | 2.4 MS/s (any rate works) | 1626.25 MHz |
| `inmarsat_aero` | Inmarsat Aero | 1.2 MS/s | 1545.57 MHz |
| `inmarsat_c` | Inmarsat-C | 96 kS/s (source 2.4 MS/s) | 1537.1 MHz |
| `inmarsat_all_carriers` | Inmarsat (all carriers) | 2.4 MS/s | 1545.57 MHz |

## What each mode does

**Iridium** (`src/iridium`)
- Finds bursts across the band with an FFT detector, then DQPSK-demodulates them (simplex and duplex channels) using the UW.
- Frame layer: BCH checks, then frame classification. Types: ring alert (IRA), broadcast/time (IBC), sync, paging and messaging (MSG), data (IDA), voice (VOC) and LCW.
- Ring alerts give a beam position (`Decode::at`).
- Pager messages are assembled from MSG frames.
- IDA packets are assembled into short burst data (SBD).
- ACARS inside SBD is parsed with `rusty_air_sdr_acars`. Positions in the ACARS text become `Decode::at`.
- SafetyCast is decoded from SBD. As in the C++, which SBD carrier holds it is inferred and not verified on air, and the table title says so.
- Tables: satellites, frame types, ring alerts, pager, ACARS, aircraft, SafetyCast.

**Inmarsat Aero** (`src/aero`)
- Covers the P channel at 600, 1200 and 10500 bit/s.
- MSK is treated as OQPSK at 600/1200; 10500 is OQPSK with an RRC filter.
- Acquisition: band search, squaring-FFT, Costas loop, Gardner timing.
- Framing: UW framer with a flywheel, deinterleaver, descrambler, then a K=7 Viterbi decoder.
- Signal units: the CRC16 check, then ISU/SSU reassembly. ACARS blocks are checked with the KERMIT CRC and odd parity, and parsed with `rusty_air_sdr_acars`.
- Also decoded: logons and the system table (GES, satellite id, P/R channel control).
- ARINC 702 position reports become `Decode::at`.
- One wideband front end decodes several carriers at once.
- Tables: messages, aircraft, logons, channels, system, SU types.

**Inmarsat-C** (`src/inmc`)
- Decodes one 1200 sym/s BPSK TDM channel, either the NCS common channel or an LES TDM.
- Physical layer: carrier search within ±20 kHz, Costas loop, RRC filter, Gardner timing.
- Framing: UW fit (which also handles polarity slips), 64×162 deinterleave, descramble, Viterbi, then the per-packet check sums.
- Packets decoded: bulletin board, signalling, EGC 0xB1/0xB2 including multiframe 0xBD/0xBE, and ITA2/IA5 text.
- EGC messages are classified (NAVAREA/METAREA, SAR, forecast, FleetNET). Each broadcast is reported once.
- Tables: messages, channels, packets.

**Inmarsat (all carriers)** (`src/inmsat`)
- Runs the Aero receiver on the whole 2.4 MHz capture, with up to 16 channels.
- A planner looks at each band search. Narrow carriers (0.9–4.5 kHz wide, seen twice) get Inmarsat-C decoders, at most 4.
- Carriers that never decode, or that turn out to be Aero, are dropped and blacklisted for 300 s.
- A synced Inmarsat-C carrier is hidden from the Aero search.
- Table: `inmsat_carriers`.

Every mode has a generator, which makes a realistic test signal for its receiver. The all-carriers generator holds two Aero groups (all three rates), an Inmarsat-C NCS and an LES, under one noise floor.

## Tests

`cargo test --release -p rusty-air-sdr-mode-iridium`: 39 passed and 3 ignored (SNR scans), in about 21 s.

| Mode | Test signal | Threshold |
|---|---|---|
| Iridium | zenith-burst Es/N0, about 290 frames in 3 s | 16 dB: 95 % of frames correct. 12 dB: ≥100 frames. Scan: 10 dB 61, 12 dB 189, 14 dB 259, 16 dB 279, 20 dB 285 |
| Aero | Eb/N0 per channel bit, 30 s | Everything decodes at 3.5 dB on all rates. 10500 alone decodes at 1 dB. Scan: 10500 clean from 1 dB, 1200 from 2 dB, 600 from 3 dB |
| Inmarsat-C | Eb/N0 per info bit, noise over 96 kHz | 4 dB: ≥4 messages in 90 s. Scan: 3 dB 1 message, 4 dB 4, 5 dB all 5 |
| All carriers | 12 dB per carrier, 40 s | Every carrier type decodes |

All modes also pass these tests:
- Offsets. Iridium: ±25–30 kHz and ±40 ppm. Aero: +450 Hz, 2 Hz/s drift, 60 ppm (and the negative case). Inmarsat-C: frequency, drift and clock offsets plus inverted polarity.
- Block sizes 4096, 37 and 1 give identical decodes.
- Bad input: empty, NaN/Inf, 1e30, DC and pure noise give no false decodes and no panic.

Each decode has passed its CRC or FEC check, and duplicates are suppressed.

## C++ bugs fixed and changes

- **Iridium detector floor.** After silence or a strong burst, the noise floor crept up at only 0.2 % per frame, and the C++ saw false bursts everywhere. Now, when most bins are loud, the floor is taken again from the median.
- **Determinism.** The C++ runs its demodulators on worker threads, and channel bookkeeping depends on the caller's block size. Here all work runs in `process`, in sample order, cut at the search, tick and report boundaries. The NCOs are renormalised at fixed sample counts. Decodes therefore do not depend on block size or timing.
- **Aero system table.** The C++ generator cycles only parts 0..3. Here the satellite id and P/R control parts (4 and 5) are sent too, so the receiver's system table fills.
- **Repeats.** Repeated ACARS (within 120 s) and logons (within 30 s) are reported once, including when they arrive on two channels. Inmarsat-C reports each EGC broadcast once, even when it comes from another channel within an hour.
- **All carriers.** The C++ uses ~160 kHz windows, a shared FFT channeliser and a CPU budget. This port uses a mixer per carrier on the 48 kHz CIC front end, which is simpler and deterministic. Inmarsat-C carriers are not excluded from the Aero search until they sync, so Aero carriers are not lost to a wrong guess.
- **Generator noise.** The all-carriers generator uses one noise source rather than one per carrier, so the stated SNR holds.
- **Unbounded state.** Every queue and map is bounded (open ISUs, fragments, multiframe packets, tables).

## Not ported

- Iridium: voice decoding (AMBE, `.bits` writer for external vocoders), satellite identification from Doppler and TLEs, IIQ/IIR frame types.
- Aero: the C channel (voice). ADS-C and CPDLC message decoding (`aero_adsc`, `aero_cpdlc`): these ACARS messages are shown as raw text, and the generator sends text position reports instead of ADS-C. R/T channels (bursts from aircraft).
- Inmarsat-C: the wide search for up to three more TDM channels and the move-to-signal beyond ±20 kHz in the single-channel mode. Use `inmarsat_all_carriers` for that.
- All carriers: satellite identification (`inmsat_satid`), the voice mixer, and the CPU budget windows.
- All modes: automation events, results save/load, the log callbacks, and the fast-acquisition setting.
