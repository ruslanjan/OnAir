<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->

# rusty-air-sdr-mode-dmr

This crate holds the two-way radio modes: DMR, P25 phase 1, TETRA, and Digital voice (auto).

- The signalling is decoded: calls, talkgroups, radio IDs, colour codes, encryption state, data messages and positions.
- Voice frames are counted. The voice itself is not decoded.
- The protocol layers come from `rust/rusty_air_sdr_dmr`, `rust/rusty_air_sdr_p25` and `rust/rusty_air_sdr_tetra`. This crate does the physical layer, the receivers and the test signals.

Based on OnAir by Kristijonas Adomaitis - https://on-air.dev

## Modes

| id | Input | What it does |
|---|---|---|
| `dmr` | 48 kHz | DMR (ETSI TS 102 361) on a base-station channel (both slots, CACH) or in direct mode. See below. |
| `p25` | 48 kHz | P25 phase 1 (C4FM). See below. |
| `tetra` | 72 kHz | TETRA downlink network information. See below. |
| `digital_voice_auto` | 72 kHz | Works out which system is on the air from its frame syncs. See below. |

### `dmr`

- **Front end and sync:** 4FSK front end (NCO, channel filter, FM discriminator, RRC symbol filter). The search correlates against all nine sync patterns on every sample and least-squares fits the levels.
- **Voice:** voice superframes are tracked burst by burst, checking the EMB.
- **Call information:**
  - calls, with source, talkgroup or unit, emergency and encryption, taken from the voice LC header, the embedded LC (late entry) and the terminator;
  - talker alias;
  - GPS embedded LC;
  - call end, with duration and voice-frame count.
- **Control and data:**
  - CSBKs. A manufacturer's CSBK (Capacity Plus, Connect Plus) is named and shown with its octets, without addresses: its layout is not the standard's. The Capacity Plus channel status says the rest channel;
  - a block that is read without a bit error but has another CRC than the standard's (a network with restricted access marks the bursts of its radios) is counted as "another checksum", not as a failed burst, and is not read;
  - data headers;
  - rate 1/2, 3/4 and 1 data blocks, reassembled. The message CRC-32 is checked, then the message is decoded as a short text message or an LRRP position (shown with `Decode::at`);
  - CACH short LC;
  - colour code.

### `p25`

- **NID:** NAC and DUID, decoded and checked by `rusty_air_sdr_p25::nid`.
- **HDU, LDU1/2, TDULC:**
  - Golay and RS checks;
  - calls with group or unit, emergency, and the encryption algorithm and key;
  - voice-frame counts.
- **TSBK, with trellis decoding and CRC:**
  - NET_STS_BCST, RFSS_STS_BCST and ADJ_STS_BCST;
  - IDEN_UP;
  - group and unit voice grants, with the frequency taken from IDEN_UP;
  - other opcodes as the opcode and the raw hex.
- **PDU header:** LLID, SAP and number of blocks.

### `tetra`

- **Physical layer:** a port of `decodeCarrier` from the C++ code.
  - The mean of each block is removed. This removes the radio's DC spike when the carrier is at the centre of the capture (the C++ engine does this before the mode; the Rust engine does not).
  - RRC matched filter.
  - Two-pass frequency estimate from the fourth power of the symbol differential.
  - The slot grid is found by folding the training-sequence scores, then each slot is tracked to ±3 samples.
  - Differential soft bits.
  - Viterbi decoding of the RCPC 2/3 code, deinterleaving, descrambling and the CRC-16. The AACH is decoded with Reed-Muller (30,14).
- **Channels:**
  - BSCH SYNC: MCC, MNC, colour code and frame numbers. These give the scrambling code.
  - BNCH SYSINFO: location area, carrier, downlink and uplink frequencies, services, security class, air-interface encryption.
  - D-NWRK-BROADCAST: neighbour cells and network time.
  - AACH: usage of each slot, and traffic counts.
  - Counts of encrypted PDUs and of PDUs per protocol discriminator.
  - Call set-up: call id and encryption flag only. The group and subscriber addresses are never shown.
- **Block size:** input is processed in fixed 48-slot blocks, so the output does not depend on the caller's block size.

### `digital_voice_auto`

- **Detection:** a port of `autodet_voice.cpp`.
  - Soft levels per symbol rate (2400, 4800 and 18000 Bd, plus 4800 Bd two-level).
  - Sync search by symbol-error count, in both polarities.
  - Systems told apart: DMR, P25 phase 1, NXDN 9600 and 4800, dPMR, Yaesu System Fusion, D-STAR and TETRA. Each finding is reported as sure, likely or unsure.
- **Timing:** every second, the last 2 s are classified.
  - A decode is emitted when the detected system changes.
  - A table shows the current verdict and the reason.
- **Decoding:** the DMR and P25 receivers (on a 72 to 48 kHz resampler) and the TETRA receiver run all the time. Their decodes are passed on with a "DMR: " / "P25: " / "TETRA: " prefix.
- **Block size:** input is processed in fixed 0.25 s chunks.

## Tests

`cargo test --release -p rusty-air-sdr-mode-dmr`: 28 tests in about 13 s.

- **Noise:** each test runs generator, then noise, then receiver. The noise comes from a deterministic xorshift generator.
  - SNR is measured in 12.5 kHz for DMR, P25 and auto, and in 25 kHz for TETRA.
  - Each case expects exact decode texts, and any other decode fails the test.
- **Frequency and clock offset:**
  - DMR: +1200 Hz with +80 ppm, and -900 Hz with -80 ppm.
  - P25: +1500 Hz with +100 ppm, and -1000 Hz with -100 ppm.
  - TETRA: +1200 Hz with +50 ppm, and -800 Hz with -50 ppm.
  - Auto: ±150 ppm with ±1.2 kHz.
- **Robustness:** every mode is fed empty, random, NaN, infinite and huge input. Each is also fed in blocks of 1, 37 and 4096 samples, and all three give the same decodes.

| Mode | Full decode at | Notes |
|---|---|---|
| DMR | 7 dB | At 5 dB with the carrier 1 kHz off the calls, the message and the CSBK decode. No wrong decodes at 3 dB. Direct mode is tested too. |
| P25 | 10 dB | No wrong decodes at 3 dB. |
| TETRA | 6 dB (passes at 5) | The clean case has 0 bad blocks. No wrong decodes at 2 dB. |
| auto, synthetic NXDN 96/48, dPMR, Fusion, D-STAR | 8 dB (passes at 6) | |
| auto, own generator (DMR, then P25, then TETRA) | 15 dB | Each system is detected once, in order, and decoded. |
| auto, inverted NXDN | 15 dB | |
| auto, noise only | | No decodes. |

## Not ported

- **Voice audio:** AMBE+2 (DMR), IMBE (P25) and ACELP (TETRA). Voice frames are only counted.
- **DMR:**
  - trunking: Capacity Plus, Connect Plus, XPT, Tier III;
  - MBC (multi-block CSBK);
  - confirmed-data ARQ and the response PDUs, other than displaying the header;
  - the coarse AFC spectrum search and the capture replay;
  - the inverted-spectrum retry;
  - the CACH-based slot-timing transmitter.
- **P25:**
  - PDU data blocks and MBT (only the header is shown);
  - decryption;
  - phase 2 (TDMA).
- **TETRA:**
  - wideband multi-carrier capture, which decodes every carrier of a span;
  - TEDS;
  - SDS and status content, which `rusty_air_sdr_tetra` deliberately does not read;
  - the coherent turbo detector (differential detection is used instead);
  - uplink.
- **Auto:**
  - M17 and P25 phase 2 syncs;
  - the analogue FM verdict;
  - finding several signals in a wide span. The signal must be near 0 Hz in the 72 kHz input.
  - NXDN, dPMR, D-STAR and Fusion are detected but not decoded.
- **App features:** the voice monitor, the map view, and the talkgroup directory.

## C++ bugs fixed

- **DMR embedded / burst LC** (`lc_burst_decode`): the C++ code used the LC even when the Reed-Solomon check failed. Here the LC is dropped.
- **DMR voice call with no IDs:** random 4FSK from another system can match a voice sync and an EMB now and then. A call with no IDs is now reported only after a whole superframe of good embedded signalling, with LCSS 1, 3, 3, 2.

## Changes wanted outside this crate

- `rusty-air-sdr/Cargo.lock` gains the three path dependencies (`rusty_air_sdr_dmr`, `rusty_air_sdr_p25`, `rusty_air_sdr_tetra`). It is not committed here.
- `rust/rusty_air_sdr_tetra/src/sysinfo.rs`: the comment on `DUPLEX_KHZ` says rows are bands, but `duplex_spacing_hz` indexes it as `[duplex][band]`. The uplink frequency shown depends on this table and should be checked against TS 100 392-15.
