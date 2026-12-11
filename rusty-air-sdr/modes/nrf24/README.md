<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->
# rusty-air-sdr-mode-nrf24

Two rows of the group "Radio Control & Drones": the nRF24L01 sniffer and the TBS Crossfire identifier. Receive only.

| id | C++ row | what it does |
|----|---------|--------------|
| `nrf24` | nRF24L01 (needs a user test) | nRF24L01(+) Enhanced ShockBurst sniffer on one 2.4 GHz channel (port of `core/src/nrf24`). Input 8 Msps with the channel at 0 Hz. Three demodulators at once (250 kbit/s, 1 and 2 Mbit/s: box filter, FM discriminator, slicer with a clock loop over the stored burst, both spectrum polarities); a power burst detector with pre-roll; the address sniffer tries every start and address length 3..5 and accepts a frame on a right CRC-16, or a CRC-8 frame on its third sight (or a known address); the burst length must fit the frame at that rate. One `Decode` per frame (address, rate, CRC size, PID, NO_ACK, payload hex and text, SNR, carrier offset); the same content within 2 s is a repeat, counted in the table. Tables `nrf24-frames` (newest 50) and `nrf24-devices` (addresses). Status: frame counts per CRC size and rate, bursts, unexplained bursts, carrier offset. |

| `tbs_crossfire` | TBS Crossfire | Identification and measurement only (the radio protocol is not published; no packet is decoded), port of `core/src/rclink/rc_crossfire.cpp` and the Crossfire part of `rc_rx.cpp`. Input 8 Msps around the tuned frequency. Bursts from the burst finder of `rusty-air-sdr-mode-halow` (`rclink::fsk`); each 60 - 400 kHz wide, 0.6 - 6 ms long FSK burst is discriminated for its carrier and shift (32 - 54 kHz); the tracker names Crossfire only when, over 0.8 s, the bursts sit on a 6.67 ms timing lattice (refined period within 2.5 %, some bursts exactly one period apart), on a 260 kHz or 112 kHz (CE) frequency lattice over at least 4 channels, and make up most of what was heard. One `Decode` per link (again only after 10 s without it): packet rate, channels, span, grid, shift, burst length, uplink + downlink, band (868 / 915 when the tuning is known). Table `crossfire` (updated at most every 2 s); status line. |

nRF24: the generator is the C++ test transmitter (GFSK BT 0.5, 160 kHz deviation, 320 kHz at 2 Mbit/s, one-bit power ramps,
2 ms gaps): the seven C++ test frames (4 CRC-16 devices with 5-, 4- and 3-byte addresses, 3 CRC-8 frames) at 1 Mbit/s,
2 Mbit/s and 250 kbit/s in turn, Eb/N0 20 dB, carrier +50 kHz.

Crossfire: the generator is the C++ test signal (`tests/rclink/xf_test_gen.h`), built only from the public facts in
`docs/crossfire.md`: 2-FSK 85.1 kBd, 42.48 kHz, an uplink burst (2.7 ms) every 6.667 ms on a random channel of the
260 kHz grid and the downlink (1.8 ms) 1 ms after it, random filler after an assumed 0xAA preamble. It is not a
recording and not the real frame. Default: the 915 MHz paired plan heard at 915 MHz, 30 dB in the burst width.

## Tests (`cargo test --release -p rusty-air-sdr-mode-nrf24`, about 25 s on a loaded machine)

Deterministic noise. nRF24: SNR is Eb/N0.

* Clean, each rate: all four CRC-16 test frames, four addresses, the rate reported.
* CRC-8 frames: all three accepted after three sights; a CRC-8 frame heard once is held back.
* Eb/N0 **18 dB** (250 kbit/s: **15 dB**), carrier **+-100 kHz**, **40 ppm** clock: every frame, carrier offset
  measured within 30 kHz.
* Mixed rates at 16 dB, and the same with the spectrum mirrored (conjugated): every frame, all three rates seen.
* Matrix: every address length (3..5), CRC-8 and CRC-16, payloads of 0, 1 and 32 bytes, each rate, 22 dB, +-100 kHz.
* Yield over 0.2 s at 18 dB, +40 kHz, 20 ppm: 250 kbit/s 75 of 75 frames, 1 Mbit/s 85 of 92, 2 Mbit/s 90 of 95.
  Measured: 250 kbit/s 26 / 75 at 12 dB and all from 16 dB; 1 Mbit/s 66 at 16 dB, 91 at 20 dB; 2 Mbit/s 70 at
  16 dB, 94 at 20 dB.
* Random-bit bursts (Eb/N0 12 dB): > 80 bursts, no frame. Noise only: no burst.
* Blocks of 1, 37 and 4096 samples give the same decodes; random, NaN, infinite, huge, empty input and a 25 ms burst
  (longer than the 5 ms store) do not panic.

Crossfire (SNR = burst power over the noise in 170 kHz, 0.7 s of signal each):

* The tracker on an exact burst list (100 ppm slow): 150 Hz and the channels found; a 500 kHz wide burst refused.
* Plans: 915 paired, 915 race (100 shared), 868 paired, 868 CE (112 kHz grid), 915 AU: each identified once, right
  band, grid, rate (within 0.5 Hz) and shift (within 8 kHz); uplink + downlink reported for the paired plans.
* Carrier +-15 / 30 kHz, the capture up to 2.5 MHz off the band middle, **+-100 ppm** clock, 20 - 30 dB; an unknown
  centre (identified, band left open).
* Threshold: 3/3 seeds from **12 dB**, 1/3 at 10 dB, 0/3 at 8 dB (test: 12 dB yes, 3 dB no).
* Never named: a fixed channel at 150 Hz, grid hoppers at 9 ms and 20 ms (50 Hz), a 150 Hz hopper off the grid,
  random-time hoppers on the grid (also 5 times stronger, 10 dB), a 250 kBd / 125 kHz FSK on the same pattern, noise.
* Blocks of 1, 37 and 4096 samples give the same decode; random, NaN, infinite, huge and empty input do not panic.

## Bugs of the C++ fixed here

* The slicer took its two FSK levels from the 4 % and 96 % points of every discriminator sample of the burst window,
  which runs past the end of the signal (the detector lags). On a short frame (a 3-byte address, no payload, CRC-8:
  49 bits) those few noise samples moved the levels so far that no frame of that kind was decoded at 22 dB Eb/N0
  (0 of 6). The levels now come only from samples where the signal power is at least a quarter of the burst's.
* The test generator set the noise for each frame's data rate, so a mixed-rate test signal had noise steps of up to
  9 dB between frames, which the burst detector took for long bursts and so lost the frames around them. The noise
  is now set once (`rate_kbps`); the Eb/N0 of a mixed signal is that of `rate_kbps`.

* Crossfire: the tracker counted every pair of bursts for every one of the 900 trial periods (O(n^2) each, up to 40
  times a second); the phases are now sorted and counted by binary search, same result. (Not a wrong result in the
  C++, a cost.)

## Not ported

* The engine side: the radio 1.5 MHz above the channel and the mixer (here the engine delivers the channel at 0 Hz),
  the sample-rate check (any rate >= 4 Msps works; 8 Msps is asked for), the log lines, the wall-clock (UTC) columns
  (stream seconds instead), the burst log list (only counted).
* Untested on air, as the C++: no real nRF24 recording was available.
* Crossfire: the 50 Hz and 4 Hz LoRa modes and the binding / update mode (parameters not public, as in the C++); any
  frame content (not public). The C++ negative test against the other RC link generators (FrSky, FlySky, S-FHSS
  traffic) and a LoRa hopper was not repeated here (the C++ "off the grid" case was in fact a fixed channel; here it
  is a real off-grid hopper). Not checked against real Crossfire hardware (neither was the C++).
