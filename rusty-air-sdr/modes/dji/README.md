<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->

# rusty-air-sdr-mode-dji

Drones and light aviation: the C++ folders `core/src/p3i`, `core/src/flarm`, `core/src/rid` and `core/src/dji`. Receive only.
Every mode reports one `Decode` per message, with the position on `Decode::at` (the map), and a table that is replaced
about once a second. The receiver's own position (setting `position`, "lat, lon") adds distance and bearing where the C++ did.

## PilotAware P3i — `pilotaware_p3i`

Port of `p3i_proto.cpp`, `p3i_rx.cpp`, `p3i_gen.cpp`. Input 307.2 ksps (8 samples per bit) at 869.525 MHz: low-pass, FM
discriminator, bit integration at every phase, the 32-bit "AA AA B4 2B" sync hunted with up to 2 errors in both polarities,
net ID / length / seed / CRC-8 / payload XOR and range checks, de-whitening. Output: ICAO address, position, GNSS altitude,
speed, track, the raw aircraft type byte; aircraft table (expiry setting).

Tests: the four-aircraft test signal decodes every packet clean; at 12 dB (in 50 kHz) with +-6 kHz carrier and +-300 ppm
clock offsets at least 90 % of the packets and nothing else; bad CRC and noise give nothing; blocks of 1, 37 and 4096 agree;
the public example payload of the SoftRF source.

## FLARM — `flarm`

Port of `flarm_proto.cpp`, `flarm_rx.cpp`, `flarm_gen.cpp`. Input 800 ksps at 868.3 MHz; both channels (868.2 / 868.4 MHz)
are mixed down and low-passed; the chip value is the tone-energy difference (+50 kHz against -50 kHz, the C++ default
detector), sync hunted at every phase and chip parity, CRC-16 with Chase decoding of the 6 weakest bits, XXTEA V6 decryption
with the key of the packet time (the neighbouring 64 s step near a boundary), parity check. Privacy as in the C++: an aircraft
counts only when a second packet of the same address agrees with the first; no-track, stealth and anonymous aircraft are only
counted through a salted in-memory hash and never shown. The newer protocol is counted. Positions need the receiver position
(the 19 / 20 bit position is relative to it; farther than 600 km is an alias and dropped). The key time is the computer's
clock at the first sample plus the sample time, or the `unix_start` setting for recordings.

Tests: clean signal (three open aircraft four times each, two private and one new-protocol aircraft not shown, all counted);
14 dB (in 200 kHz) with +-10 kHz and +-50 ppm: at least 80 % of the packets and nothing else; no position without the
receiver position; a receiver clock 10 minutes off gives (almost) nothing; noise gives nothing; block sizes agree; XXTEA,
CRC and sync known answers.

## Drone Remote ID — `drone_remote_id`

Port of `rid_proto.cpp`, `rid_rx.cpp`, `rid_gen.cpp`, with the BLE and 802.11b demodulators written here (the C++ used its
BLE and Wi-Fi modes). Input 20 Msps at 2432 MHz: BLE advertising channel 38 at -6 MHz and Wi-Fi channel 6 at +5 MHz (the
C++ plan, also for other centres). BLE: mix, decimate to 4 Msps, discriminator, 40-bit preamble + access address sync,
de-whitening, CRC-24 with Chase decoding of the 8 weakest bits. Wi-Fi: Barker correlation at 20 samples per symbol, DBPSK /
DQPSK (1 and 2 Mbit/s, long preamble), early-late timing, descrambler, SFD, header CRC-16, FCS. All ASTM F3411 message types
and message packs are decoded; Location gives the drone's position, System the operator's.

Tests: both carriers with full content (serial, session ID, position, height, operator position and ID, Self-ID, CAA
registration, track); BLE only at 12 dB (in 1 MHz) with +20 / -40 kHz and +-20 ppm: at least 90 %; Wi-Fi only at 0 dB (in
20 MHz) with -30 / +50 kHz and +-25 ppm: at least 90 %; noise gives nothing; block sizes agree; DSSS loopback at both rates.

## DJI drones — `dji_drones`

Port of `dji_proto.cpp`, `dji_rx.cpp`, `dji_gen.cpp`, `dji_dsp.h`. Input 20 Msps (any rate of 16 Msps or more through
`DjiReceiver::with_rate`). Burst detection on a 10 us power envelope, burst spectrum against the idle noise spectrum, up to
three signals per burst, resampling to 15.36 / 30.72 Msps, on-time, cyclic-prefix OFDM-likeness, tracks by frequency and
width, the C++ classification (OcuSync-like, Lightbridge-like, unknown wideband OFDM, other) with its confidence and note.
DroneID: cyclic-prefix timing, the Zadoff-Chu symbols (roots 600 / 147) for the timing ambiguity and the whole-carrier
frequency offset, channel from both ZC symbols, QPSK soft bits, Gold descrambling (both seed conventions, four rotations),
LTE turbo decoding (rate matching, QPP, max-log-MAP, 8 iterations), CRC-24A, DUML CRC-16 reported. Decodes: serial,
position (on the map), altitude, height, velocities, home point and pilot position. Tables: signals and drones.

Tests: DroneID clean (every burst), at 12 dB (whole 20 MHz capture) with -52 kHz offset (at least 4 of 5), without the first
symbol at 18 dB with +31 kHz, at 25 Msps with +9 kHz; colliding wideband bursts never invent a drone; OcuSync-like 10 and
20 MHz and Lightbridge-like trains classified with their period, width and burst length; Wi-Fi-like bursts and noise give no
DJI class; block sizes agree; turbo code, CRC and burst loopback.

All tests: `cargo test --release -p rusty-air-sdr-mode-dji`, about 7 s.

## Changes against the C++

- Every receiver gives the same output whatever the input cut (the DJI detector analyses pending bursts at each envelope
  step, so the noise spectrum no longer depends on the block size; RID works in fixed 8192-sample blocks).
- P3i: the whitening table was declared with 58 entries but holds 56 (only 24 are used); the running discriminator sums are
  re-summed now and then (float drift).
- FLARM: the key time follows the sample clock from the first sample, so a recording played faster than real time still
  decodes; memory for pending and private hashes is bounded.
- RID: the test signal's Wi-Fi beacons pass a transmit spectral mask (without it their sidelobes covered the BLE channel).

## Not ported

- FLARM extras: alert zones (`flarm_zone.cpp`), thermals map, out-landing alerts; the newer-protocol device count is kept,
  the protocol itself is not decoded (as in the C++).
- RID: the burst gate (a CPU saving only), 802.11 OFDM (6 / 12 Mbit/s) beacons, 802.11b short preamble and CCK rates, BLE
  extended advertising and the coded PHY, the message log list and RSSI history, automation events.
- DJI: the burst log list, level history plot, track trails and RSSI history; the wall-clock fields.
- All: saving / loading results files, track trails on the map (the map gets each position as a decode).

Based on OnAir by Kristijonas Adomaitis - https://on-air.dev
