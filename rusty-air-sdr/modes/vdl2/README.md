<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->
# rusty-air-sdr-mode-vdl2: aircraft datalinks

Port of the C++ rows VDL2, Mode A/C, ADS-L, ASTERIX, VDL4 and VDL3 (group "Aircraft Datalinks"). No `unsafe`; memory
bounded (rings, history and table caps); NaN / Inf input is zeroed; every receiver's output is independent of the block
size (work is done per sample or at fixed sample counts). Shared pieces: `d8psk` (the VDL 2/3 modulation), `rs`
(Reed-Solomon over GF(2^8), any polynomial and first root), `common` (channelizer, noise, test helpers).

| id | rate | what it does |
|---|---|---|
| `vdl2` | 525 kHz | VDL Mode 2, every 25 kHz channel of a list at once: training detector, D8PSK with phase and Gardner loops, header, RS, HDLC, FCS; AVLC, X.25 / CLNP, XID (ground station positions), ACARS (via `rusty_air_sdr_acars`), ADS-C positions on the map. Aircraft and station tables. |
| `mode_a_c` | 4 MHz | Mode A/C replies on 1090 MHz: F1/F2 framing pulses, squawk (Gillham), altitude, SPI / ident, emergency codes. Mode S squitters in the same capture are found (preamble, PPM, CRC via `rusty_air_sdr_adsb`), masked out, and used to label Mode A/C codes by squawk or altitude. Code and aircraft tables. |
| `ads_l` | 2 MHz | ADS-L (EASA SRD-860): the M-band (868.2 / 868.4 MHz, GFSK, Manchester) and the O-band (869.525 MHz, LDR and HDR), sync search at every phase, CRC-24 repair, XXTEA, RS uplink packets; traffic and status on the map and in a table. |
| `asterix` | (no radio) | ASTERIX CAT 021 / 048 / 062 from UDP (unicast or multicast, non-blocking), a file (raw blocks or pcap) or demo traffic; tracks and sources tables, positions on the map. |
| `vdl4` | 614.4 kHz | VDL Mode 4, the six European channels (or any list) at once: GFSK channel filter, differential detector, sync hunt, NRZI / HDLC / FCS, sync bursts (CPR positions, global and local decoding, altitude) and DLS text. Station and channel tables. |
| `vdl3` | 168 kHz | VDL Mode 3 on one 25 kHz channel: S1 / S2 differential correlators (S1* / S2* by the sign), D8PSK with a decision-directed loop, S2* burst length from the power, descrambling, Golay (24,12), RS (72,62) for V/D data; management bursts, data (text when printable) and voice bursts (not decoded). Burst and kind tables. |

## Tests (`cargo test --release -p rusty-air-sdr-mode-vdl2`: 59 tests, about 25 s; two exploratory sweeps ignored)

Deterministic noise. Every mode: generator through the receiver; a frequency offset and a clock offset case; random,
NaN, Inf, huge and empty input; blocks of 1, 37 and 4096 samples give the same decodes.

* vdl2 (Es/N0 of the strongest burst; aircraft up to 6 dB weaker): every frame clean on 8 channels; 21 dB >= 90 %,
  18 dB >= 60 %; all at equal levels 18 dB >= 95 %, 15 dB >= 45 %; 1500 Hz and 50 ppm at 25 dB >= 95 %; an implausible
  position is dropped.
* mode_a_c (pulse power over the noise in the whole 4 MHz band): clean 283 / 283; 20 dB >= 97 %, 15 dB >= 95 %, 13 dB >= 70 %
  (measured 99 / 122; 11 dB gives 20 / 122); 150 kHz and 200 ppm at 22 dB >= 95 %; noise alone gives nothing.
* ads_l (SNR in 200 kHz): every packet of every band clean; 8 dB >= 95 % and every RS uplink, 5 dB >= 80 %; 3 kHz and
  40 ppm at 20 dB; an off-centre capture hears only the M-band. Packet vectors match bytes printed by the compiled C++.
* asterix: demo traffic on the sample clock, files of blocks and pcap, UDP on localhost, bad datagrams.
* vdl4 (SNR in 25 kHz): clean 56 / 56 with 0.003 deg position error; 22 dB >= 95 %, 20 dB >= 90 %, 18 dB >= 40 % (measured
  19 / 36; the C++ limit was 18 .. 20 dB); 2.5 kHz and 50 ppm at 24 dB >= 90 %.
* vdl3 (Es/N0 of the ground station; aircraft 6 .. 12 dB weaker): clean 62 / 62; 21 dB >= 95 % with at most 1 wrong;
  18 dB >= 90 % (measured 43 / 44), 15 dB >= 40 % (measured 24 / 44; the C++ only printed these two);
  +-1500 Hz at 25 dB >= 95 %; 800 Hz, 150 Hz/s drift and 60 ppm at 25 dB >= 97 %; an adjacent station 25 kHz above at the
  same level, overlapping in time, >= 95 % and nothing wrong; noise alone decodes nothing. Golay weight distribution,
  3-error correction, 4-error detection, RS 5-error correction and the S / S* 180 degree relation are checked.

## C++ bugs fixed

* vdl2: false bursts early in a burst (the energy balance test was 0.3 and the peak window ended too soon); the test
  signal's 20x speed-up tripped the 1500 kt plausibility check; XID ground station positions were coarse.
* vdl4: the global CPR zone index had its factors swapped (now `floor(14 le - 15 lo + 0.5)`); the altitude field was
  written and read with different bits; local CPR was decoded against (0, 0) or (51, 0) instead of a reference.
* mode_a_c and vdl4: results depended on the block size and on when the noise estimate was taken.
* vdl3: the channel filter is 10 kHz instead of 13.5 kHz (Es/N0 15 dB: 24 instead of 9 of 44 bursts), and the SNR uses
  the filter's computed noise bandwidth instead of a fixed 27 kHz.

## Not ported

* vdl2: CPDLC ASN.1 body decoding (shown as hex), ADS-C uplink contract requests, the `acarsInterpret` fallbacks,
  learning ground station positions, the airport database.
* All modes: feeds, automations, save / load of results, log callbacks (Mode A/C).
* ads_l: FLARM co-reception and save / load.
* asterix: the wire hub and the recent-lines list.
* vdl4: the real ETSI sync burst layout is not verified (the C++ layout is kept).
* vdl3: the vocoder (no codec); the system data and header bits are shown raw (ICAO Doc 9805 is not public); the C++
  integrate-and-dump front end for any input rate (the engine resamples to 168 kHz).
