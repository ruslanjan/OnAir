<!--
SPDX-License-Identifier: GPL-3.0-or-later
Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
-->

# rusty-air-sdr-mode-cell: cellular and railway modes

This crate is a Rust port of the OnAir C++ modes in `core/src/{cell,nr,gsmr,nbiot,ebicab,lbj,umts}`. It handles cell
search and broadcast information only: sync signals, cell ids, and the MIB / SIB / BCCH where the C++ reads them.
Results are shown as tables. Nothing is decrypted, and no user traffic or anything addressed to a phone is decoded.
Every mode is receive only and has a test-signal generator.

Based on OnAir by Kristijonas Adomaitis - https://on-air.dev

## Modes

| Id | C++ row | What it does |
|----|---------|--------------|
| `lte` | Cell towers | LTE cells on the dial: PSS / SSS (PCI, carrier and clock offset); PBCH MIB (bandwidth, ports, PHICH, SFN); PCFICH; PDCCH common search space on SI-RNTI (DCI 1A); PDSCH (turbo, CRC24A); SIB1 (PLMN, operator, TAC, eNB / cell id, band, barring). Also RSRP / RSRQ / SINR. GSM cells are in `gsmr`. |
| `nr` | 5G NR cells | SS/PBCH block at the sync raster points inside the channel (30 and 15 kHz SSBs); while no cell is seen there, a 15 kHz SSB anywhere in the channel (a recording played without its frequency). Reads PSS / SSS (PCI), the PBCH DMRS (SSB index, half frame) and the polar-coded PBCH (CRC24C, list decoder) into the MIB: SFN, k_SSB, CORESET#0, SS#0, barred, SIB1 scheduled. Also beams, band / GSCN and SS-RSRP / RSRQ / SINR. |
| `gsmr` | GSM-R | GSM-R and public GSM base stations. Reads FCCH, then SCH (BSIC, frame number). An MLSE equaliser then recovers the BCCH System Information 1 - 4: cell id, LAC, PLMN, channel lists. Also reads the SI2ter / SI13 headers and counts the CCCH load by message kind. |
| `umts` | UMTS cells | 3G cells in a 5 MHz channel, the carrier up to about 240 kHz beside the dial. Reads P-SCH, S-SCH and CPICH: scrambling code, group, Ec/Io, RSCP, offset. Then the BCH (conv K=9, CRC16) for MIB / SIB1 / SIB3: PLMN, cell identity, CN domains. |
| `nbiot` | NB-IoT cells | One 180 kHz carrier. NPSS / NSSS give the PCI and n_f mod 8. NPBCH gives the MIB-NB: mode (standalone, guard band, in-band same / other PCI), ports, SIB1 scheduling and barring. SIB1-NB on the NPDSCH, its repetitions combined, gives PLMN, TAC, cell id and band. |
| `ebicab` | EBICab / Eurobalise (needs a user test) | Eurobalise FSK up-link: SUBSET-036 long / short telegrams with header and packets. EBICab 700 / 900 bursts are listed by length and first bits. |
| `lbj` | LBJ | Chinese railway train warnings on 821.2375 MHz: 1200 bit/s POCSAG pages (BCH-corrected) parsed into train number, speed, km post, locomotive, route and position (GBK text). |

The shared code is in `fec.rs`, `dsp.rs` and `util.rs`:

- `fec.rs`: CRCs, the Gold sequence, the tail-biting convolutional code with Viterbi decoding, and the turbo code with max-log-MAP decoding.
- `dsp.rs`: the resampler, mixer, Welch spectrum and FFT helpers.
- `util.rs`: the test helpers.

## Tests

`cargo test --release -p rusty-air-sdr-mode-cell` runs 50 tests in about 14 s. Each mode's test runs its generator plus white
noise through the receiver at the stated SNR, as below. For every mode, these checks also pass:

- random, NaN, huge and empty input does not panic;
- blocks of 1, 37 and 4096 samples give the same decodes as large blocks.

| Mode | SNR | Carrier offset | Clock offset | Other conditions |
|------|-----|----------------|--------------|------------------|
| `lte` | clean, 3 dB | 0 | 0 | 10 MHz, 2 ports |
| `lte` | 3 dB | 0 | 0 | 1.4 MHz, 1 port |
| `lte` | 6 dB | ±9 kHz | ±10 ppm | 5 MHz, 4 ports |
| `lte` | 15 dB | 2 kHz | 0 | two cells on one carrier, the second 6 dB weaker and 2.3 ms later |
| `nr` | 15 dB | 0 | 0 | |
| `nr` | -5 dB | 4 kHz | 0 | |
| `nr` | 3 dB | +23 kHz | 10 ppm | two cells on one raster point (n78, GSCN 7875) |
| `nr` | 3 dB | -9 kHz | -5 ppm | 15 kHz SSB, Lmax 4, 5 ms period |
| `nr` | 6 dB | -3 kHz | 0 | 15 kHz SSB 450 kHz below the centre, no frequency known; again with a dial whose raster points miss it |
| `gsmr` | 99 dB, 12 dB | 0 | 0 | |
| `gsmr` | 15 dB | 3 kHz | 2 ppm | |
| `gsmr` | clean | 10 kHz | 0 | FCCH search only: a frequency burst beside a long stretch of the bit pattern 0011 |
| `umts` | 99 dB, 0 dB | 0 | 0 | |
| `umts` | 3 dB | +4 kHz / -5 kHz | +20 ppm / -15 ppm | |
| `umts` | 3 dB | +100 kHz / -180 kHz | 0 / +5 ppm | the dial beside the carrier |
| `nbiot` | clean, 0 dB | raster offset | 0 | all four scenes |
| `nbiot` | 3 dB | ±5 kHz on top of the +2.5 kHz raster offset | ±20 ppm | |
| `ebicab` | clean, 14 dB | 0 | 0 | |
| `ebicab` | 16 dB | ±30 - 40 kHz | ±2000 - 3000 ppm | inverted polarity |
| `lbj` | 99 dB, 12 dB | 0 | 0 | |
| `lbj` | 15 dB | ±1.5 - 2 kHz | ±200 ppm | inverted polarity |

Where each SNR is measured:

- `lte`: inside the carrier.
- `nr`: inside the SSB band.
- `gsmr`: in 200 kHz.
- `umts`: over the 7.68 MHz band.
- `nbiot`: per resource element.
- `ebicab`: Eb/N0.
- `lbj`: in 25 kHz.

The NB-IoT scenes are:

- standalone, 1 port;
- guard band, 2 ports, with the Rel-14 NPBCH rotation;
- in-band, same PCI;
- in-band, other PCI, with 4 CRS ports.

## Not ported

The C++ has these features, but this port leaves them out:

- **Every mode**:
  - the analysis thread: receivers process synchronously, and skip input between searches;
  - saving and loading results, the event logs, and the user's Clear button (the engine owns the table).
- **LTE**:
  - OpenCellID position lookup (`cell_ocid`; it needs the network);
  - public warning messages (SIB10 / 11 / 12, `cell_pws`);
  - SIB2 - SIB16 parsing;
  - DCI format 1C;
  - TDD and the extended cyclic prefix;
  - 5G Broadcast (MIB-MBMS) and LTE-M (SIB1-BR);
  - the spectrum scan for several carriers in one wide block (only the dial carrier is searched);
  - the multi-pass search that cancels decoded cells to find weaker ones at the same timing;
  - SIB1 soft combining across repetitions;
  - the band / EARFCN tables (the band comes from SIB1);
  - the result filters (`cell_filter.h`).
- **NR**:
  - the sync raster points outside the channel: the C++ uses 20 Msps;
  - SIB1, which the C++ does not decode either.
- **NB-IoT**:
  - the quick NPSS-only probe over several offsets (`probe`).
- **GSM-R / UMTS**:
  - band scans across several channels (one channel per receiver).

## Bugs fixed against the C++

- **LBJ**: the soft BCH correction (`correct_soft`) indexed the reliability array the wrong way round (`rel[31 - bit]`).
- **GSM-R**:
  - the FCCH frequency estimate had a bias from correlation with noise (about -640 Hz at 12 dB). A tone-fit refinement (`refine_tone`) removes it.
  - the test signal's SI2ter filler parsed as phantom neighbour cells. It now sends an empty list.
  - a strong base station's fill bursts hold stretches that look like a tone at the carrier, a quarter of the symbol rate below the FCCH tone. The FCCH search took them for frequency bursts and put the carrier tens of kHz off, so a strong, clean carrier never synchronised. They are now told apart by purity and by frequency (found on an off-air recording).
  - an image of a very strong carrier elsewhere in the capture was listed as a second cell. A carrier with the same BSIC and frame number as one 35 dB stronger is now left out.
- **UMTS**:
  - the test signal applied the carrier offset per repeated loop, so its phase jumped at the loop boundary. The noise was also baked into the loop. Both are now applied live.
  - the CRC parity of the broadcast channel was attached highest order first, in the receiver and in the test signal alike; TS 25.212 4.2.1.2 sends it lowest order first. No block of a real cell passed the CRC (found on an off-air recording; a test now builds the channel bits from the standard step by step).
  - the system information of a cell is collected over all searched blocks, not block by block: a message sent in segments seldom fits one 80 ms block.
- **NR**: the PSS fold counted one sample per FFT block twice. The overlap is now exact.
- **NB-IoT**: the C++ never applies the Rel-14 NPBCH symbol rotation (36.211 10.2.4.4), so a cell that sends it would never give a MIB. The receiver now tries both with and without it, and the test signal sends it in two scenes.

## Changes wanted outside the crate

None.
