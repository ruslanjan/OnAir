<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->

# rusty-air-sdr-mode-ism: Smart Devices & RFID

The six OnAir modes of the "Smart Devices & RFID" group, ported from `core/src/ism`, `core/src/sensors`, `core/src/zwave`,
`core/src/wmbus`, `core/src/ant` and `core/src/nfc`. Every mode only receives. Every mode has a generator, and its receiver
decodes the generator's signal.

Many device formats come from rtl_433 (GPL-2.0-or-later). The KeeLoq layout comes from rtl_433's hcs200.c
(Copyright (C) 2019 667bdrm). Other sources:

- DASH7: Sub-IoT (Apache-2.0)
- HomeMatic: culfw / FHEM (GPL-2.0-or-later)
- Davis: DavisRFM69
- io-homecontrol: iown-homecontrol (CC0-1.0) and home_io_control (MIT)
- Somfy RTS: rtl_433 (Matthias Schulz)
- Security+ 2.0: rtl_433 (Peter Shipley) and secplus (Clayton Smith)

Each decoder names its source. See the repository's `THIRD_PARTY.md`.

Based on OnAir by Kristijonas Adomaitis - https://on-air.dev

## SNR convention

Unless a line says otherwise, every SNR below is carrier power over noise power in 100 kHz. All noise is white, from a
deterministic SplitMix64 / Box-Muller generator.

The C++ counted noise differently:

| Mode | C++ noise bandwidth | Conversion to this README |
|---|---|---|
| ANT+ | 1 MHz | add 10 dB |
| Wireless M-Bus | 250 kHz | add 4 dB |
| NFC | the whole band | about 16 dB more at 4 Msps |

## Modes

### `ism_sensors`: ISM sensors (2 Msps, 433.92 MHz)

**Front end.** An FFT channel finder (rustfft) looks for bursts anywhere in the 2 MHz. For each burst it:

1. mixes the burst down;
2. runs an OOK envelope and FSK discriminator;
3. slices the pulses (PPM, PWM, Manchester, NRZ, differential Manchester and more);
4. retries weak bursts with narrower filters.

**Decoders.** There are 65 device decoders, each checked by its own CRC, checksum or parity:

- **Weather (29):** Nexus; Rubicson; generic temperature sensor; LaCrosse TX141, TX29 and TX35; Acurite 592TXR, 606TX and 609TXC;
  Fine Offset WH1080, WH2, WH24 / WH65 and WH31; Ambient F007TH; Oregon Scientific v2.1 / v3; Prologue; Kedsum; GT-WT-02;
  Bresser 3CH, 5-in-1, 6-in-1 and 7-in-1; ThermoPro TP11 and TP12; FT-004-B; Solight TE44; Springfield; inFactory;
  Davis Vantage Pro2.
- **TPMS (11):** Schrader; Schrader EG53MA4; Toyota PMV-C210; Toyota PMV-107J; Citroen; Renault; Ford; Hyundai / Kia VDO; Abarth;
  GM aftermarket; Nissan.
- **Remotes (6):** EV1527 / PT2262; X10; KeeLoq (the fixed part only; no key work); io-homecontrol; Somfy RTS; Security+ 2.0.
- **Energy (4):** Efergy e2; Efergy Optical; CurrentCost; ESIC EMT7110.
- **Meters (4):** Itron ERT SCM, IDM and SCM+; the wM-Bus T / C header.
- **Sensors and IoT (8):** Honeywell 345; Kerui; KNX RF; DASH7 (two rates); EnOcean ERP1; HomeMatic; Insteon.
- **Z-Wave:** R1, R2 and R3 headers.

**Output.**

- A `Decode` for each new reading, with the fields model, type, id, channel, battery, integrity, every value, modulation,
  frequency, SNR and time.
- A 2 s dedup of the repeats a device sends.
- `TableOut` "devices" (the devices seen) and "unknown" (bursts that no decoder took).

### `sub_ghz_sensors`: Sub-GHz sensors (250 kHz channel, 1 Msps source)

This mode runs the same slicer and decoders as `ism_sensors` on one 250 kHz channel. That is the C++ row's RTL-SDR use case.

### `z_wave`: Z-Wave (2 Msps, 869.13 MHz)

- **Channels:** the channel plans of 10 regions. The region is "auto" or set by a parameter.
- **Rates:** R1 (9.6 kbit/s Manchester), R2 (40 kbit/s) and R3 (100 kbit/s GFSK).
- **Chip decisions:** by tone energy or by the discriminator.
- **Checks:** the checksum (R1 / R2) or CRC-16 (R3).
- **Frames:** singlecast, multicast, ack and routed frames, with command class and command names. S0 / S2 payloads are named and
  never decrypted.
- **Output:** a `Decode` for each frame, and the tables "networks" and "nodes".

### `wireless_m_bus_meters`: Wireless M-Bus (2 Msps, 868.625 MHz; tune to 169.4375 MHz for the N plan)

**Channels.** The receiver covers these channels:

| Channel | Mode |
|---|---|
| 868.3 MHz | S1 |
| 868.95 MHz | T1 and C1 (format A and B) |
| 868.03 / 868.09 / 868.15 MHz | R2 |
| 169.40625 MHz + 12.5 kHz steps | N1 and N 2.4k (with Wize) |

**Receiver chain.**

1. A FIR decimator to 400 kHz or 47.6 kHz.
2. Two biquads, then the discriminator.
3. A chip clock for each mode.
4. The sync word.
5. Manchester, 3-of-6 or NRZ decoding.
6. The L field.
7. The block CRCs, which are checked before any output.
8. The records: DIF/DIFE/VIF/VIFE, BCD, integers, floats, dates and text.

Encrypted payloads (AES modes, the ELL session number, Wize key selector not 0) are named and never decrypted.

**Output.** A `Decode` for each frame, with:

- manufacturer, id, type, version, C, CI, access, status;
- each record;
- frequency, RSSI, SNR, CFO and hex.

Two tables: "meters" and "channels".

### `ant_sensors`: ANT+ sensors (4 Msps, 2457 MHz)

- **Demodulation:** a 650 kHz FIR and an FM discriminator.
- **Sync:** soft correlation with the preamble and the ANT+ marker. With "any_network", an alternating run that finds other
  ANT networks.
- **Bits:** the widest eye over the known bits, then the 17 bytes, then CRC-16/CCITT.
- **Profiles:**
  - heart rate (pages 0-7, R-R interval);
  - bike power (0x10, torque, calibration, 80/81/82);
  - speed and cadence (counter deltas, so a wheel parameter is needed);
  - speed only and cadence only;
  - stride / footpod;
  - environment.
- **Output:** a `Decode` for each frame, and the table "sensors".

### `nfc_rfid_13_56_mhz`: NFC / RFID 13.56 MHz (4 Msps; 2 Msps works)

**Reader frames.** The receiver tracks the field envelope:

- Type A: 100 % ASK pauses on the half-etu modified-Miller grid. The frame is checked by its parity and CRC_A.
- ISO 15693: 1-of-4 pulse position.

**Tag answers.** The 847.5 kHz or 423.75 kHz subcarrier is mixed down and Manchester-decoded.

**Protocol layer.**

- Type A: REQA / WUPA, ATQA, anticollision, SELECT, SAK, RATS / ATS, HLTA, READ.
- MIFARE Classic AUTH: the traffic after it is named encrypted.
- REQB / ATQB: checked by CRC_B.
- ISO 15693: inventory and system info.
- NDEF text / URI from Type 2 READ answers.

**Output.**

- A `Decode` for each frame, emitted only when its parity, BCC and CRC are good.
- The table "tags": UID, type, ATQA, SAK, ATS and NDEF.

## Tests

`cargo test --release -p rusty-air-sdr-mode-ism` runs 32 tests in about 10 s, plus 4 ignored SNR sweeps.

Every mode has these tests:

- the generator's signal through the receiver, in white noise at a stated SNR;
- a frequency offset;
- a clock offset (for NFC this is the sample clock, because the clocks derive from the carrier);
- random, NaN, infinite, empty and 7-sample input, reset, and bad parameters;
- blocks of 1, 37 and 4096 samples, which give the same decodes and times.

### ISM sensors

- **Unit test:** every one of the 36 transmitter models encodes and decodes.
- **RF at 20 dB:** each device is decoded. Davis needs 30 dB.
- **Offsets:** a frequency offset of ±40 kHz and a clock offset of 0.98 and 1.02.
- **Scenes:** the 6 C++ scenes at 25 dB, with at most one decode per transmission.
- **Sub-GHz:** the scene at 20 dB.
- **Sweep:** the devices that are not decoded at each SNR:

  | SNR | Devices not decoded |
  |---|---|
  | 10 dB | 13 devices |
  | 12 dB | Efergy, Z-Wave R1, Z-Wave R3, EnOcean, SCM+, Davis |
  | 14 dB | Z-Wave R3, EnOcean, Davis |
  | 16 dB | EnOcean, Davis |
  | 18 dB | Davis |
  | 25 dB | none |

### Z-Wave

- **Schedule:** the C++ test schedule (17 frames) at 15 dB.
- **Offsets:** ±15 kHz and ±300 ppm at 20 dB.
- **Sweep:**

  | SNR | Frames decoded, of 17 |
  |---|---|
  | 6 dB | 12 |
  | 10 dB | 16 |
  | 12 dB | 17 |

### Wireless M-Bus

- **At 18 dB:** all 5 PHYs and 6 meters. The record values and the encrypted meter are checked.
- **Offsets:** a frequency offset of -15 / +12 kHz and a clock offset of ±300 ppm at 25 dB.
- **169 MHz plan:** N1, N 2.4k and Wize at 25 dB.
- **Protocol vectors:** the CRC check value, 3-of-6, the records, the DIFE chains, the ELL, and damaged frames.
- **Sweep:** at what SNR each mode decodes nearly every frame:

  | Mode | SNR |
  |---|---|
  | R2 | 8 dB |
  | S1 | 10 dB |
  | T1 | 12 dB |
  | C1 | 18 dB (about half at 14 dB) |

  No frame was ever wrong: every decode is matched against the frames that were sent.

### ANT+

- **Three sensors at 35 dB:** the strap, a power meter 3 dB lower and a speed / cadence sensor 6 dB lower. The values, the speed
  from the counters and the CFO are checked.
- **Pages:** the background pages (manufacturer, serial, battery).
- **Damaged frames:** every 4th CRC is bad, and those frames are rejected.
- **Other networks:** a foreign network marker is decoded, but not when only ANT+ is wanted.
- **Offsets:** ±60 kHz with ±30 ppm, and 100 ppm, at 30 dB.
- **Sweep, for the strap alone:**

  | SNR | Frames decoded |
  |---|---|
  | 28 dB | all |
  | 24 dB | about half |

  These match the C++ thresholds of 15 to 18 dB in 1 MHz.

### NFC

- **One pass of all three exchanges at 42 dB** (26 dB over the 4 MHz band): 12 frames, compared by hex. The UID, SAK, the NDEF URI
  "http://nfc.example", the 15693 UID and manufacturer, and the ATQB PUPI are checked.
- **Offsets:** ±12 kHz at 45 dB.
- **2 Msps:** checked at 55 dB. At 2 Msps the lower tag sideband aliases to 305 kHz, which costs about 10 dB.
- **Clock:** a sample clock 100 ppm off.
- **Noise:** a bare carrier in noise gives nothing.
- **Sweep:**

  | SNR | Frames decoded |
  |---|---|
  | 42 dB | 60 of 60 |
  | 38 dB | 53 of 60 |
  | 34 dB | 17 of 60 |

## C++ bugs fixed or behaviour changed

- **wM-Bus decimator.** The C++ integrate-and-dump decimator lets the R2 channels (60 kHz apart) alias onto each other at 48 kHz.
  A clean R2 frame was then decoded on the wrong channel and lost on its own. The port uses a FIR decimator.
- **wM-Bus R2 tuning.** The R2 channel filter is 20 kHz (the C++ used 14 kHz), and DC tracking before sync is twice as fast. With
  these changes R2 decodes with a ±15 kHz carrier error at 25 dB.
- **NFC ISO 15693 reader frames.** The C++ took the first pause as the first data symbol, which shifted every 2-bit slot. It also
  ended the burst after the first pause, so these frames never decoded. The port has a start pause, waits 18 etu after a single
  pause or when pauses are sparse, and now decodes the Inventory request.
- **NFC REQB / ATQB.** These are named Type B when CRC_B passes. The C++ showed them as Type A APDUs with a bad CRC_A.
- **ISM frequency bins.** ISM burst detection excludes only FFT bin 0. The C++ also excluded bins 1 and N-1, and that cut the tails
  of carriers near DC.

## Not ported

- **Sigfox:** the uplink receiver in `ism_sigfox.cpp`.
- **Sub-GHz sensors:** the ~350 vendored rtl_433 C decoders (`third_party/rtl_433`). The Sub-GHz row reuses the 65 Rust decoders
  above instead. Also not ported:
  - the sensors archive, history graphs and CSV / JSON / MQTT export;
  - the unknown-signal analyser and flex decoders;
  - the PWS (weather service) upload.
- **Decryption:** none, by design and because the key store is not in Rust. This covers:
  - wM-Bus AES-128 (mode 5 / ELL);
  - Wize L7;
  - Z-Wave S0 / S2;
  - MIFARE Crypto1.
- **Z-Wave:** the topology map and the wire tap.
- **wM-Bus:** the frame log and chip trace views, and the manufacturer / PHY filters (a client can filter the decodes).
- **ANT+:** the saved and loaded sessions, the per-sensor history plots, and input rates that are not a multiple of 4 Msps (the
  C++ interpolated).
- **NFC:**
  - The transmitter (`nfc_tx.cpp`).
  - The Type B physical layer (10 % ASK / BPSK subcarrier). The C++ does not demodulate it either. REQB / ATQB are only read
    when they come through the Type A physical layer, as in the C++ test signal.
  - ISO 15693 1-of-256 and the low data rate.
  - Type A bit rates above 106 kbit/s.
