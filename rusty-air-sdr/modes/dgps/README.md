<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->

# rusty-air-sdr-mode-dgps

DGPS beacons, SBAS and NavIC, ported from `core/src/dgps`, `core/src/sbas`, `core/src/navic` and the SBAS parts of
`core/src/gnss` (gnss_msg.cpp, the SBAS layer of gnss_track.cpp, the SBAS message schedule of gnss_sim.cpp).

Based on OnAir by Kristijonas Adomaitis - https://on-air.dev (GPL-3.0-or-later). The RTCM type 5 and type 7 bit
positions were compared by the C++ author with gpsd's `driver_rtcm2.c` (BSD-2-Clause, see `THIRD_PARTY.md`); no
gpsd code is copied.

## Modes

| id | C++ row | What it does |
|---|---|---|
| `dgps_beacon` | DGPS beacon | 283.5 - 325 kHz MSK beacons, input 4800 S/s. Three demodulators (200, 100, 50 bit/s, or one by the `bit_rate` setting) run on one-second blocks: a low-pass of 0.75 x bit rate + 80 Hz, the instantaneous frequency integrated over each bit, the carrier from a k-means of the two tones, the bit clock by energy and followed by +-4 sample shifts. RTCM SC-104 v2 words (GPS parity with D29*/D30*), header search in both polarities, messages 1, 9 (corrections), 3 (station position, decoded to WGS-84 and given as `Decode::at`), 5 (health), 6 (null), 7 (beacon almanac), 16 (text). One decode per message with all words good. Tables `dgps_messages`, `dgps_corrections`, `dgps_almanac`. |
| `sbas` | SBAS | L1 C/A at 2.048 MS/s. FFT search over the SBAS PRNs 120 - 158 (10 ms non-coherent, +-10 kHz in 500 Hz bins, a `doppler_range` setting), up to 8 channels (FLL pull-in, Costas PLL, DLL, C/N0). Symbol edges from pair power, Viterbi over 1200 symbols every 500, both pairings and polarities, preamble and CRC-24Q. The DO-229 content (PRN mask, fast corrections and UDRE, integrity, degradation, GEO navigation, time offset, GEO almanac, IGP masks and delays, long-term corrections). One decode per message; type 9 carries the GEO's sub-satellite point. Tables `sbas_sats`, `sbas_geo`, `sbas_fast`, `sbas_iono`. |
| `navic` | NavIC | L5 SPS at 2.048 MS/s, PRNs 1 - 14 (ICD Table 7 codes, checked against the ICD's first-10-chips column). The same search and tracking; bit sync from a transition histogram (20 ms), EB90 sync word (15 of 16), 73 x 8 deinterleaver, K = 7 Viterbi with tail, CRC-24Q; TOWC, subframe ID, alert, autonav, week number (subframe 1), message and PRN IDs (subframes 3, 4). One decode per subframe, table `navic_sats`. |

The search and tracking (`dsss.rs`, `front.rs`) run at fixed sample counts, never per call, so any block size gives
the same decodes. The GNSS mode's acquirer is fixed to the GPS PRNs and its tracker to LNAV, so this crate has its
own (same FFT bin-shift design); `rusty-air-sdr-mode-gnss` is only a dev-dependency (its C/A codes check the G2-delay codes).

Generators: `DgpsGen` (a rotation of types 3, 9, 1, 5, 7, 16, 6 from station 425, offset / clock / polarity / rate
options), `SbasGen` (PRNs 123, 127, 128 at 45, 43, 41 dB-Hz with Doppler, the C++ message schedule and content),
`NavicGen` (PRNs 2, 5, 9 ... with random subframe contents and the time fields, the signal starts 1.6 s before a
subframe boundary).

## Tests (`cargo test --release -p rusty-air-sdr-mode-dgps`, 26 tests, about 30 s)

* DGPS: the decoded examples of the RTCM paper (type 1 station 815, three type 3 stations with their geodetic
  positions, type 7 beacons including south / west), types 16, 5, 6; word parity round trip for all previous bits.
  Generator at 0 dB SNR (carrier over noise in 4800 Hz) for 30 s: 11+ messages, every type, the station position.
  -3 dB SNR still gives 9+ of 13 (threshold about -4 dB, Eb/N0 about 10 dB at 200 bit/s). 40 Hz carrier offset,
  200 ppm bit clock error and an inverted channel at 200, 100 and 50 bit/s at +3 dB. Noise only: no decode.
  Blocks of 1, 37 and 4096 give the same decodes. NaN / huge / random input.
* SBAS: message content of three services built by the C++ test schedule; three GEOs at 45 / 43 / 41 dB-Hz with
  -2300 .. +1800 Hz Doppler and a 2 ppm sample clock error: 5+ messages each in 9 s, C/N0 within 3 dB, no phantom
  satellite, GEO position. One GEO at 37 dB-Hz decodes (34 dB-Hz was seen to work). Noise only: nothing. Block sizes.
* NavIC: FEC round trip in noise, field layout, two satellites at 41 dB-Hz with 2800 / -1400 Hz Doppler and a
  1.5 ppm clock error: subframe 1 with TOWC and week of each (36 dB-Hz was seen to work). Block sizes, bad input.

## Bugs of the C++ fixed

* DGPS: a non-finite input sample poisoned the carrier estimate for good; it is zeroed now. A header with a short
  body (null frame, 0 or 1 data words) found out of sync is believed only when the next header follows, so noise
  does not make false null frames. The demodulator had no filter before the discriminator (the threshold was about 10 dB higher).
* SBAS: the test content of message type 0 would have been written at slot -26 (`synthData` used block `type - 2`);
  type 0 has no generated content here (the schedule never sends it, as in the C++).
* NavIC: the generator wrote week 1234 into the 10-bit week field (sent as 210); it now sends 362. The C++ ran the
  search a fixed number of steps per `feed()` call, so results depended on the block size.

## Not ported

* DGPS: 25 bit/s, the RTCM types without a body decoder (2, 4, 8, 10-15, 17+ are shown as type and length only).
* SBAS: the corrections are shown, not applied (as in the C++); type 10 is kept as raw fields only; types 27 and
  28 are named, not decoded. Search only over the PRNs with C/A codes in DO-229 (120-158); no GPS-aided search.
* NavIC: only the time fields (the C++ decodes no more): no ephemeris, almanac or position fix, no S band.
  Only simulated signals were tested, as in the C++.
* The C++ screens' C/N0 history plots per satellite.
