<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->

# rusty-air-sdr-mode-chanvoice

This crate holds the channelised voice modes. It covers 14 rows of the C++ mode table:

- the analog services, with their channel plans, squelch, CTCSS / DCS and audio;
- the analog data bursts, MDC-1200 and FleetSync;
- the digital and trunked systems: NXDN, dPMR, EDACS, Motorola Type II, TETRAPOL and P25 Phase 2.

Digital voice is never decoded. The voice frames are counted, and each call is reported as clear, encrypted or unknown. Nothing is decrypted.

It is ported from `core/src/{chanvoice, nxdn, dpmr, edacs, smartnet, tetrapol, p25p2}`. Path dependencies:

- the NXDN channel coding and messages come from `rust/rusty_air_sdr_nxdn`;
- `rust/rusty_air_sdr_p25` supplies Reed-Solomon over GF(64), which the P25 Phase 2 ESS and MAC use.

Based on OnAir by Kristijonas Adomaitis - https://on-air.dev

## Modes

| id | Input | What it does |
|---|---|---|
| `cb_radio` | 400 kHz span | CB channels 1 to 40 (FM / AM / SSB, region plans). Carriers are found and followed, and each call is reported. |
| `frs_gmrs` | 250 kHz span | FRS / GMRS channels and repeaters, with CTCSS / DCS. |
| `pmr446_analog` | 250 kHz span | PMR446 analog channels 1 to 16, with CTCSS / DCS. |
| `mdc_1200` | 250 kHz span | FM channels with MDC-1200 bursts (unit ID, opcode, argument, CRC checked). |
| `kenwood_fleetsync` | 250 kHz span | FM channels with FleetSync I / II bursts (fleet, unit, CRC checked). |
| `ham_fm_repeaters` | 250 kHz span | 2 m / 70 cm FM repeater outputs, with access tones. |
| `hfgcs_hf_voice` | 96 kHz span | HFGCS and HF voice channels (USB). |
| `wireless_mic_finder` | 2 MHz span | Finds wideband FM microphone carriers and reports each one once, with its frequency and level. |
| `nxdn` | 48 kHz | NXDN48 and NXDN96 run side by side. Decodes LICH, CAC, SACCH superframes and FACCH1: calls, unit IDs and talkgroups, status, short data and site. |
| `dpmr_pmr446` | 48 kHz | dPMR (TS 102 490). Decodes headers, CCH and colour code (FS1 to FS4, either polarity): calls, IDs, status, short messages and packet data. |
| `edacs_trunking` | 76.8 kHz | EDACS control channel. Each frame is sent three times and voted, then the BCH is checked. Reads the Standard / Networked or Extended layout and the ESK: calls per LCN, the site, adjacent sites and other commands, plus a talkgroup table. |
| `motorola_type_ii` | 36 kHz | Motorola Type II control channel. The OSW sync is found in either polarity, the parity repairs errors and the CRC is checked. Messages are reassembled (an idle may sit inside a message). Reports the system and control channel, sites and adjacent sites, Type II status, group / private / digital / encrypted grants and updates, patches, affiliations and the other messages. Includes the band plans and a talkgroup table. |
| `tetrapol` | 64 kHz | TETRAPOL GMSK 8 kbit/s (PAS 0001). See below. |
| `p25_phase_2` | 48 kHz | P25 Phase 2 TDMA. See below. |

### `tetrapol`

- **Front end:** a frequency control loop and an early-late symbol loop.
- **Frame sync:** three frame headers in a row, with automatic polarity.
- **Frame coding:** the scrambling constant (all 128) and the UHF / VHF coding are found from the frame CRCs. Frame decoding uses a soft-decision tail-biting Viterbi.
- **Data blocks:** data blocks are rebuilt, and a lost frame is repaired from the parity frame. Then HDLC (FCS checked), then TSDUs / LSDUs.
- **Control channel:** the superframe position is taken from the BCH, which splits off BCH, PCH and RCH. It reports:
  - D_SYSTEM_INFO, once per cell;
  - group activations (clear or encrypted);
  - D_NEIGHBOURING_CELL, paging and RCH acknowledgements;
  - every other message, once by its text.
- **Traffic channel:** a call is reported when it ends, with:
  - the voice frame count;
  - clear / encrypted / unknown, from D_CALL_START, the key reference or an earlier group activation;
  - the talking party from UI_CD.

### `p25_phase_2`

- **Front end:** an RRC matched filter and a symbol-spaced differential detector.
- **Sync:** the 40-bit sync is looked for at all 8 sample phases. Before lock it is also looked for at nine carrier-offset hypotheses (±2.4 kHz), and the offset is then moved into the mixer.
- **Bursts:**
  - I-ISCH, which fixes the slot position;
  - descrambling, with the WACN, system and NAC set as parameters;
  - the DUID;
  - 4V / 2V voice frames, counted;
  - ESS RS(44,16), giving the algorithm and key ID.
- **MAC PDUs:** SACCH / FACCH in RS(63,35) with erasures, then CRC-12. Message types:
  - PTT and END_PTT, IDLE;
  - group and unit-to-unit voice channel user messages;
  - grants (explicit and extended forms);
  - identifier updates (channel to frequency);
  - network, RFSS and adjacent site status.
- **Output:** a decode per call per slot, with source, target, emergency, encryption, voice frames and how it ended. Grants, site and identifiers are reported once each, plus a talkgroup table.

## Tests

The whole crate passes `cargo test --release -p rusty-air-sdr-mode-chanvoice` (41 tests) in about 10 s.

Every mode is tested four ways:

- its generator, a port of the C++ one, decoded at the SNRs below;
- a run with a frequency offset;
- a run with a clock offset, where timing matters;
- random, NaN and empty input, which must not panic.

The digital modes are checked to give the same decodes with blocks of 1, 37 and 4096 samples. The analog span receiver works in fixed internal chunks, so its decodes do not depend on the block size; its tests compare blocks of 37 and 4096 (PMR446) and of 1 and 4096 (MDC-1200), not every analog mode.

The SNR is the carrier-to-noise ratio in 12.5 kHz unless the table says otherwise. Analog modes use 10 kHz (the `set_snr` reference) and dPMR uses 6.25 kHz.

| Mode | Lowest tested | Offsets tested |
|---|---|---|
| CB | 20 dB | +300 Hz |
| FRS / GMRS | 15 dB | +1500 Hz |
| PMR446 analog | 15 dB | — (blocks of 37 vs 4096 compared) |
| Ham FM repeaters | 15 dB | −800 Hz |
| HF voice | 15 dB | — |
| MDC-1200 | 16 dB | +1 kHz and 300 ppm. Blocks of 1 and 4096 are compared at 16 dB. |
| FleetSync | 16 dB | −1 kHz and −300 ppm |
| Mic finder | 20 dB | — |
| NXDN | 14 dB | +600 Hz. Also 16 dB with −400 Hz and 80 ppm. |
| dPMR | 14 dB (6.25 kHz) | +500 Hz. Also 16 dB with −300 Hz and 80 ppm. |
| EDACS | 14 dB | +1200 Hz. Also 16 dB with −800 Hz and 100 ppm. Also the extended layout. |
| Motorola Type II | 12 dB | +1 kHz. Also 14 dB with −700 Hz and 100 ppm. |
| TETRAPOL, UHF coding | 11 dB | +1.5 kHz. Also 12 dB inverted with +3 kHz and 100 ppm. Traffic channel: 14 dB with +600 Hz and 20 ppm. |
| TETRAPOL, VHF coding | 25 dB | −800 Hz and 50 ppm, inverted |
| P25 Phase 2 | 11 dB | +1.2 kHz. Also 12 dB with −2 kHz and 80 ppm. Scrambled at 25 dB. Every voice frame is counted at 30 dB. |

VHF TETRAPOL needs a high SNR. Its frames have no precoding against the transmission differential, so one bit error spoils the rest of the frame. The C++ program behaves the same way.

## Fixes against the C++ behaviour

- **MDC-1200 / FleetSync:** the decoders get the audio whether the squelch is open or not. A burst at the start of a transmission used to be lost before the squelch opened.
- **DCS:** a code and its inverted twin (for example D754I and D116N) are one word on the air, and the tests accept either.
- **TETRAPOL:** on a control channel (superframe position known), a voice frame is a false CRC-3 match. It is now dropped instead of starting a phantom call.

## Not ported

- **Single-tuner work:** the C++ receivers' scan and their retuning are not ported:
  - the analog channel scan and the dPMR PMR446 scan;
  - EDACS and Motorola Type II power scans, and the receivers' own voice-channel following (their grants go to Scan > Trunking follower instead, which follows a call inside the capture);
  - the P25 Phase 2 trunking follower, and the hints a Phase 1 control channel gives it;
  - the TETRAPOL multi-carrier list. Each receiver works on the carrier it is given; the analog modes cover their whole span at once.
- **Voice and recording:** no digital voice decoding (AMBE / AMBE+2 / TETRAPOL codec / ProVoice), no codec plug-ins, no WAV recording of calls. The voice monitor and its listen policy are not ported either.
- **Analog audio:** only the strongest open channel (or the one chosen with `listen`) goes to the audio output. Nothing is recorded.
- **NXDN:** the RAN learner and the C++ call-assignment trunk following.
- **P25 Phase 2:**
  - the C++ program's private MAC layout (RS(46,26) / RS(52,30) with a CCITT CRC), which only its old test signal used;
  - the spectrum-based coarse frequency search (the hypothesis search covers ±2.7 kHz);
  - the LCCH;
  - the hex views of MAC messages beyond opcodes 0x08 / 0x11 / 0x12.
- **TETRAPOL:**
  - the user-replaceable channel filter (`bbf::overrideTaps`);
  - the 10 kHz channel spacing control;
  - reassembly of segmented broadcasts;
  - connection-oriented TPDUs other than DT / DTE.
- **Wireless mic finder:** the VHF narrowband handling goes only as far as the basics.
- **Telemetry:** the C++ telemetry panels (cells, event lists, counters) are not ported. Their content arrives as decodes, tables and `status()` text.
