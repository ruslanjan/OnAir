<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->
# onair-mode-nrf24

Group "Radio Control & Drones". Receive only.

| id | C++ row | what it does |
|----|---------|--------------|
| `nrf24` | nRF24L01 (needs a user test) | nRF24L01(+) Enhanced ShockBurst sniffer on one 2.4 GHz channel (port of `core/src/nrf24`). Input 8 Msps with the channel at 0 Hz. Three demodulators at once (250 kbit/s, 1 and 2 Mbit/s: box filter, FM discriminator, slicer with a clock loop over the stored burst, both spectrum polarities); a power burst detector with pre-roll; the address sniffer tries every start and address length 3..5 and accepts a frame on a right CRC-16, or a CRC-8 frame on its third sight (or a known address); the burst length must fit the frame at that rate. One `Decode` per frame (address, rate, CRC size, PID, NO_ACK, payload hex and text, SNR, carrier offset); the same content within 2 s is a repeat, counted in the table. Tables `nrf24-frames` (newest 50) and `nrf24-devices` (addresses). Status: frame counts per CRC size and rate, bursts, unexplained bursts, carrier offset. |

The generator is the C++ test transmitter (GFSK BT 0.5, 160 kHz deviation, 320 kHz at 2 Mbit/s, one-bit power ramps,
2 ms gaps): the seven C++ test frames (4 CRC-16 devices with 5-, 4- and 3-byte addresses, 3 CRC-8 frames) at 1 Mbit/s,
2 Mbit/s and 250 kbit/s in turn, Eb/N0 20 dB, carrier +50 kHz.

## Tests (`cargo test --release -p onair-mode-nrf24`, about 2 s)

Deterministic noise; SNR is Eb/N0.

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

## Bugs of the C++ fixed here

* The slicer took its two FSK levels from the 4 % and 96 % points of every discriminator sample of the burst window,
  which runs past the end of the signal (the detector lags). On a short frame (a 3-byte address, no payload, CRC-8:
  49 bits) those few noise samples moved the levels so far that no frame of that kind was decoded at 22 dB Eb/N0
  (0 of 6). The levels now come only from samples where the signal power is at least a quarter of the burst's.
* The test generator set the noise for each frame's data rate, so a mixed-rate test signal had noise steps of up to
  9 dB between frames, which the burst detector took for long bursts and so lost the frames around them. The noise
  is now set once (`rate_kbps`); the Eb/N0 of a mixed signal is that of `rate_kbps`.

## Not ported

* The engine side: the radio 1.5 MHz above the channel and the mixer (here the engine delivers the channel at 0 Hz),
  the sample-rate check (any rate >= 4 Msps works; 8 Msps is asked for), the log lines, the wall-clock (UTC) columns
  (stream seconds instead), the burst log list (only counted).
* Untested on air, as the C++: no real nRF24 recording was available.
